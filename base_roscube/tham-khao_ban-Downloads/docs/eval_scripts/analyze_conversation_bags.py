#!/usr/bin/env python3
# ============================================================
# analyze_conversation_bags.py — Scenario 8: Conversation pipeline
#
# Measures (offline, from one rosbag) the STT -> LLM -> TTS chat
# pipeline on two axes: ACCURACY and RESPONSE SPEED.
#
# Every conversation message carries a `stamp`, and SttFinal also
# records `duration_s` (the STT inference time), so the whole
# latency chain is reconstructable without any live instrumentation.
#
# Per LLM turn the user-perceived latency to FIRST AUDIO is split
# into additive stages:
#   A_stt   = end-of-speech            -> stt/final         (capture+inference)
#   B_ttft  = stt/final                -> first llm token   (LLM time-to-first-token)
#   C_synth = first llm token          -> first tts speaking(partial gen + 1st TTS)
#   E2E     = end-of-speech            -> first tts speaking = A+B+C
# Side metrics: llm_gen = first->last llm token; stt_compute = duration_s.
#
# Accuracy: STT WER/CER vs the read-aloud reference script
# (eval_scripts/stt_reference_script.md), aligned at sentence level
# (Needleman-Wunsch) so a missed/extra utterance is detected as a
# gap rather than corrupting every downstream pair. LLM answers get
# an automatic CONSTRAINT check (<=2 sentences, no fabricated
# turn-by-turn directions); relevance is left for manual scoring.
#
# Nav-intent (C3) needs a second bag with /conversation/guide/state
# (see eval_plan_conversation). Skipped automatically if absent.
# ============================================================

import os
import re
import sys
import unicodedata

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

# Figure titles disabled on request — plots are embedded with external captions.
# Drops the top image title (suptitle, or set_title on single-axes figures) while
# keeping per-panel subplot titles, axis labels and legends untouched.
from matplotlib.axes import Axes as _Axes
from matplotlib.figure import Figure as _Figure
_orig_set_title = _Axes.set_title
_Axes.set_title = (lambda self, *a, **k:
                   self if len(self.figure.axes) <= 1
                   else _orig_set_title(self, *a, **k))
_Figure.suptitle = lambda self, *a, **k: None

from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from conversation_msgs.msg import (SttFinal, SttPartial, LlmToken, LlmFinal,
                                   TtsStatus)

WS = '/home/ngonanhduy/Documents/ivastbot_ws'
BAGS = os.path.join(WS, 'bags')
PLOTS = os.path.join(WS, 'src/docs/eval_plots')
REF_FILE = next(p for p in (
    os.path.join(WS, 'src/docs/stt_reference_script.md'),
    os.path.join(WS, 'src/docs/eval_scripts/stt_reference_script.md'),
) if os.path.exists(p))
BAG = sys.argv[1] if len(sys.argv) > 1 else 'bag8_conv_script_v1'

# Words that would mean the bot fabricated turn-by-turn directions —
# the system prompt forbids these (it must defer to the guide function).
_FORBIDDEN_DIR = ('rẽ trái', 'rẽ phải', 'quẹo', 'đi thẳng', 'bước chân',
                  'bên trái', 'bên phải')

plt.rcParams.update({'figure.dpi': 120, 'font.size': 9,
                    'axes.grid': True, 'grid.alpha': 0.3})


# ── Text normalisation + edit distance ───────────────────────────────────────

def norm(text):
    """NFC, lowercase, strip punctuation (keep Vietnamese letters/digits)."""
    t = unicodedata.normalize('NFC', text).lower().strip()
    t = re.sub(r'[^\w\sà-ỹ]', ' ', t, flags=re.UNICODE)
    return re.sub(r'\s+', ' ', t).strip()


def lev(a, b):
    """Levenshtein distance between sequences a, b (lists or strings)."""
    n, m = len(a), len(b)
    if n == 0:
        return m
    if m == 0:
        return n
    prev = list(range(m + 1))
    for i in range(1, n + 1):
        cur = [i] + [0] * m
        for j in range(1, m + 1):
            cost = 0 if a[i - 1] == b[j - 1] else 1
            cur[j] = min(prev[j] + 1, cur[j - 1] + 1, prev[j - 1] + cost)
        prev = cur
    return prev[m]


def wer_cer(ref, hyp):
    rw, hw = norm(ref).split(), norm(hyp).split()
    rc, hc = norm(ref).replace(' ', ''), norm(hyp).replace(' ', '')
    w = lev(rw, hw) / max(1, len(rw))
    c = lev(rc, hc) / max(1, len(rc))
    return w, c, len(rw), lev(rw, hw)


def align_sentences(refs, hyps):
    """Needleman-Wunsch over sentences. Match score = 1 - word_WER (clipped).
    Returns list of (ref_idx|None, hyp_idx|None)."""
    n, m = len(refs), len(hyps)
    GAP = -0.5
    sim = np.zeros((n, m))
    for i in range(n):
        for j in range(m):
            w, _, _, _ = wer_cer(refs[i], hyps[j])
            sim[i, j] = max(0.0, 1.0 - w)
    dp = np.zeros((n + 1, m + 1))
    for i in range(1, n + 1):
        dp[i][0] = i * GAP
    for j in range(1, m + 1):
        dp[0][j] = j * GAP
    for i in range(1, n + 1):
        for j in range(1, m + 1):
            dp[i][j] = max(dp[i - 1][j - 1] + sim[i - 1][j - 1],
                           dp[i - 1][j] + GAP, dp[i][j - 1] + GAP)
    i, j, out = n, m, []
    while i > 0 or j > 0:
        if i > 0 and j > 0 and dp[i][j] == dp[i - 1][j - 1] + sim[i - 1][j - 1]:
            out.append((i - 1, j - 1)); i -= 1; j -= 1
        elif i > 0 and dp[i][j] == dp[i - 1][j] + GAP:
            out.append((i - 1, None)); i -= 1
        else:
            out.append((None, j - 1)); j -= 1
    return out[::-1]


def load_reference():
    """Parse the one-sentence-per-line fenced block from the reference md."""
    lines, infence = [], False
    for ln in open(REF_FILE, encoding='utf-8'):
        if ln.strip().startswith('```'):
            infence = not infence
            continue
        if infence and ln.strip():
            lines.append(ln.strip())
    return lines


# ── Bag reading ──────────────────────────────────────────────────────────────

def stamp_s(msg):
    return msg.stamp.sec + msg.stamp.nanosec * 1e-9


def read_bag(name):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=os.path.join(BAGS, name), storage_id='sqlite3'),
                ConverterOptions('', ''))
    TYPES = {'/conversation/stt/final': SttFinal,
             '/conversation/stt/partial': SttPartial,
             '/conversation/stt/filtered_final': SttFinal,
             '/conversation/llm/tokens': LlmToken,
             '/conversation/llm/final': LlmFinal,
             '/conversation/tts/status': TtsStatus}
    out = {k: [] for k in TYPES}
    has_guide = False
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        if topic == '/conversation/guide/state':
            has_guide = True
        if topic in TYPES:
            out[topic].append(deserialize_message(data, TYPES[topic]))
    return out, has_guide


# ── End-of-speech markers (VAD True->False transition via stt/partial) ────────

def eos_markers(partials):
    p = sorted(partials, key=stamp_s)
    eos = []
    for k in range(1, len(p)):
        if p[k - 1].speaking and not p[k].speaking:
            eos.append(stamp_s(p[k]))
    return eos


def last_before(times, t):
    cand = [x for x in times if x <= t + 1e-3]
    return max(cand) if cand else None


# ── Group llm tokens into bursts (one response each) ──────────────────────────

def token_bursts(tokens):
    toks = sorted(tokens, key=stamp_s)
    bursts, cur = [], None
    for tk in toks:
        if tk.is_first:
            cur = {'t0': stamp_s(tk), 'tN': stamp_s(tk),
                   'n': 0, 'shortcut': tk.is_last}
        if cur is None:
            continue
        cur['tN'] = stamp_s(tk)
        if tk.delta:
            cur['n'] += 1
        if tk.is_last:
            bursts.append(cur); cur = None
    return bursts


def main():
    data, has_guide = read_bag(BAG)
    sttf = sorted(data['/conversation/stt/final'], key=stamp_s)
    llmf = sorted(data['/conversation/llm/final'], key=stamp_s)
    bursts = token_bursts(data['/conversation/llm/tokens'])
    speaks = sorted([t for t in data['/conversation/tts/status']
                     if t.state == 'speaking'], key=stamp_s)
    eos = eos_markers(data['/conversation/stt/partial'])
    refs = load_reference()

    print(f'\n=== Bag: {BAG} | stt/final={len(sttf)} ref={len(refs)} '
          f'llm/final={len(llmf)} bursts={len(bursts)} '
          f'tts_speaking={len(speaks)} ===')

    # ---------- C2: STT WER/CER via sentence alignment ----------
    hyps = [m.text for m in sttf]
    pairs = align_sentences(refs, hyps)
    print('\n--- C2: STT accuracy (sentence-aligned) ---')
    print(f'{"ref#":>4} {"WER":>6} {"CER":>6}  reference  ->  hypothesis')
    tot_rw = tot_ew = 0
    per_utt = []          # (ref_idx, hyp_idx, wer, cer)
    missed, extra = [], []
    for ri, hj in pairs:
        if ri is None:
            extra.append(hj)
            print(f'  -- EXTRA hyp (no ref): {hyps[hj]!r}')
            continue
        if hj is None:
            missed.append(ri)
            print(f'{ri+1:>4} {"MISS":>6} {"":>6}  {refs[ri]!r}  -> (not captured)')
            continue
        w, c, rw, ew = wer_cer(refs[ri], hyps[hj])
        tot_rw += rw; tot_ew += ew
        per_utt.append((ri, hj, w, c))
        flag = '' if w == 0 else '  <-- err'
        print(f'{ri+1:>4} {w*100:5.1f}% {c*100:5.1f}%  {hyps[hj]!r}{flag}')

    overall_wer = tot_ew / max(1, tot_rw)
    mean_cer = float(np.mean([c for *_, c in per_utt]))
    print(f'\nMatched utterances: {len(per_utt)} | missed: {len(missed)} | '
          f'extra: {len(extra)}')
    print(f'Overall WER (micro, matched only) = {overall_wer*100:.2f}%  '
          f'({tot_ew}/{tot_rw} words)')
    print(f'Mean per-utterance CER = {mean_cer*100:.2f}%')

    # ---------- C1: latency per response ----------
    # Assign each burst to the stt/final immediately preceding it.
    sf_t = [stamp_s(m) for m in sttf]
    print('\n--- C1: latency (s) per turn ---')
    print(f'{"turn":>4} {"kind":>9} {"A_stt":>6} {"B_ttft":>7} {"C_syn":>6} '
          f'{"E2E":>6} {"llm_gen":>7} {"stt_cmp":>7}')
    rows = []
    for b in bursts:
        # owning utterance = last stt/final before this burst starts
        owners = [k for k, t in enumerate(sf_t) if t <= b['t0'] + 1e-3]
        if not owners:
            continue
        k = owners[-1]
        sf = sttf[k]
        t_sf = stamp_s(sf)
        t_eos = last_before(eos, t_sf)
        # first tts speaking after burst start, before next burst (or +30s)
        nxt = min([bb['t0'] for bb in bursts if bb['t0'] > b['t0']] + [b['t0'] + 30])
        sp = [stamp_s(s) for s in speaks if b['t0'] - 0.2 <= stamp_s(s) < nxt]
        t_tts = min(sp) if sp else None
        kind = 'shortcut' if b['shortcut'] else 'llm'
        A = (t_sf - t_eos) if t_eos else float('nan')
        B = b['t0'] - t_sf
        C = (t_tts - b['t0']) if t_tts else float('nan')
        E = (t_tts - t_eos) if (t_tts and t_eos) else float('nan')
        gen = b['tN'] - b['t0']
        rows.append(dict(turn=k, kind=kind, A=A, B=B, C=C, E=E,
                         gen=gen, cmp=sf.duration_s, text=sf.text))
        print(f'{k:>4} {kind:>9} {A:6.2f} {B:7.2f} {C:6.2f} {E:6.2f} '
              f'{gen:7.2f} {sf.duration_s:7.2f}')

    llm_rows = [r for r in rows if r['kind'] == 'llm']

    def stat(key, rs):
        v = np.array([r[key] for r in rs if not np.isnan(r[key])])
        return v, (np.median(v), np.percentile(v, 95), v.min(), v.max())

    print('\n--- C1: summary (LLM turns, seconds) ---')
    for key, lab in [('A', 'STT (eos->final)'), ('B', 'LLM TTFT'),
                     ('C', 'LLM->first audio'), ('E', 'END-TO-END'),
                     ('gen', 'LLM full gen'), ('cmp', 'STT compute')]:
        _, (md, p95, lo, hi) = stat(key, llm_rows)
        print(f'  {lab:18} median={md:5.2f}  p95={p95:5.2f}  '
              f'min={lo:5.2f}  max={hi:5.2f}')

    # ---------- C4: LLM constraint compliance (automatic) ----------
    print('\n--- C4: LLM answer constraint check (auto) ---')
    n_long, n_dir = 0, 0
    for m in llmf:
        nsent = len([s for s in re.split(r'[.!?]', m.bot_text) if s.strip()])
        bad_dir = [w for w in _FORBIDDEN_DIR if w in m.bot_text.lower()]
        if nsent > 2:
            n_long += 1
        if bad_dir:
            n_dir += 1
            print(f'  turn fabricated directions {bad_dir}: {m.bot_text[:60]!r}')
    print(f'  answers: {len(llmf)} | >2 sentences: {n_long} | '
          f'fabricated directions: {n_dir}')

    if not has_guide:
        print('\n[C3 Nav-intent skipped: no /conversation/guide/state in this bag]')

    make_plots(per_utt, refs, hyps, missed, overall_wer, mean_cer, llm_rows)
    print(f'\nPlots written to {PLOTS}')


# ── Plots ────────────────────────────────────────────────────────────────────

def make_plots(per_utt, refs, hyps, missed, overall_wer, mean_cer, llm_rows):
    os.makedirs(PLOTS, exist_ok=True)

    # 1) STT accuracy per utterance
    fig, ax = plt.subplots(figsize=(11, 4))
    idx = [ri + 1 for ri, *_ in per_utt]
    wv = [w * 100 for *_, w, _ in per_utt]
    cv = [c * 100 for *_, _, c in per_utt]
    x = np.arange(len(idx))
    ax.bar(x - 0.2, wv, 0.4, label='WER %', color='#d62728')
    ax.bar(x + 0.2, cv, 0.4, label='CER %', color='#1f77b4')
    ax.axhline(overall_wer * 100, ls='--', color='#d62728', alpha=0.6,
               label=f'overall WER {overall_wer*100:.1f}%')
    ax.axhline(mean_cer * 100, ls='--', color='#1f77b4', alpha=0.6,
               label=f'mean CER {mean_cer*100:.1f}%')
    ax.set_xticks(x); ax.set_xticklabels(idx)
    ax.set_xlabel('Reference sentence #')
    ax.set_ylabel('Error rate (%)')
    ax.set_title(f'STT accuracy per utterance (PhoWhisper) — '
                 f'{len(per_utt)} matched, {len(missed)} not captured')
    ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(PLOTS, 'conversation_stt_accuracy.png'))
    plt.close(fig)

    # 2) Latency stacked per LLM turn (to first audio)
    fig, ax = plt.subplots(figsize=(11, 4))
    turns = [r['turn'] for r in llm_rows]
    x = np.arange(len(turns))
    A = np.array([r['A'] for r in llm_rows])
    B = np.array([r['B'] for r in llm_rows])
    C = np.array([r['C'] for r in llm_rows])
    ax.bar(x, A, label='A: STT (eos→final)', color='#2ca02c')
    ax.bar(x, B, bottom=A, label='B: LLM time-to-first-token', color='#ff7f0e')
    ax.bar(x, C, bottom=A + B, label='C: LLM→first audio', color='#9467bd')
    ax.set_xticks(x); ax.set_xticklabels(turns)
    ax.set_xlabel('Turn (stt/final index)')
    ax.set_ylabel('Latency to first audio (s)')
    ax.set_title('Per-turn response latency breakdown (end-of-speech → robot speaks)')
    ax.legend(fontsize=8)
    fig.tight_layout(); fig.savefig(os.path.join(PLOTS, 'conversation_latency_per_turn.png'))
    plt.close(fig)

    # 3) Latency distribution (box) of each stage + E2E
    fig, ax = plt.subplots(figsize=(8, 4.5))
    keys = [('A', 'STT'), ('B', 'LLM TTFT'), ('C', 'LLM→audio'),
            ('E', 'END-TO-END'), ('gen', 'LLM full gen')]
    box = [[r[k] for r in llm_rows if not np.isnan(r[k])] for k, _ in keys]
    bp = ax.boxplot(box, labels=[lab for _, lab in keys], showmeans=True)
    ax.set_ylabel('Seconds')
    ax.set_title('Conversation latency by stage (LLM turns) — '
                 f'median E2E = {np.median(box[3]):.2f}s')
    fig.tight_layout(); fig.savefig(os.path.join(PLOTS, 'conversation_latency_breakdown.png'))
    plt.close(fig)


if __name__ == '__main__':
    main()
