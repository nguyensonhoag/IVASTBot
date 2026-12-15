#!/usr/bin/env python3
"""
Đo tốc độ LLM: gõ prompt -> tra cứu kho kiến thức (RAG, ~/ai/knowledge) -> stream text -> in số liệu.
Prompt gửi đi giống hệt robot thật: quy tắc + knowledge.md (cốt lõi) + các đoạn RAG liên quan. (Không qua bộ lọc harness.)

  aibench "Viện mở cửa mấy giờ?"            # 1 câu
  aibench -v "Giám đốc TT Vật lý tính toán?" # in cả các đoạn RAG đã lấy (nguồn, điểm)
  aibench                                    # chế độ chat, gõ nhiều câu, Ctrl+C thoát
  aibench -m qwen3:14b -n 3 "xin chào"       # đổi model, lặp 3 lần lấy trung bình
  aibench --no-rag "..."                     # chỉ knowledge.md, không tra kho
  aibench --raw "..."                        # không system prompt gì cả (đo model thô)

Số liệu:
  RAG    = thời gian tra cứu kho kiến thức (embedding câu hỏi + so khớp), số đoạn lấy
  TTFT   = thời gian tới token đầu tiên (độ trễ người dùng cảm nhận)
  gen    = tốc độ sinh token (tok/s)
  prompt = tốc độ đọc prompt (tok/s)
  total  = tổng thời gian tới khi có đủ câu trả lời
"""
import argparse, json, os, sys, time, requests

import yaml
from models import M
from prompt import system_prompt, user_message
OLLAMA = M["ollama"]["url"]
KB = None; STATIC = None
KBC = (yaml.safe_load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "guard.yaml"), encoding="utf-8")) or {}).get("knowledge_base", {})

def build_system(prompt, history, use_rag, verbose):
    """Giống robot thật: system = phần tĩnh (quy tắc + knowledge.md + kho kiến thức, cache KV);
    RAG chỉ cho phần kho không vừa prefix, đưa vào lượt khách. -> (system, user, rag_ms, n_hits)"""
    global STATIC
    ref, ms, hits = "", 0, []
    if STATIC is None:
        vault = ""
        if use_rag and KB is not None and KBC.get("prefix_budget_chars", 0) > 0:
            vault, used, left = KB.prefix(KBC["prefix_budget_chars"], KBC.get("prefix_files") or ())
            if verbose: print(f"  📦 prefix: {used} ({len(vault)} ký tự); RAG cho: {left or 'không có'}")
        STATIC = system_prompt(vault=vault)
    if use_rag and KB is not None:
        prev = [m["content"] for m in history if m["role"] == "user"]
        ref, hits, ms = KB.reference(prompt, prev[-1] if prev else None, k=KBC.get("top_k", 2), max_chars=KBC.get("max_chars", 900))
        if verbose:
            for h in hits:
                print(f"  📚 {h['score']:.2f}  {h['source']} – {h['section']}  ({len(h['text'])} ký tự)")
    return STATIC, user_message(prompt, reference=ref), ms, len(hits)

def run(model, prompt, history, system, num_predict, quiet=False, rag_ms=0, rag_hits=0, user=None):
    msgs = ([{"role": "system", "content": system}] if system else []) + history + [{"role": "user", "content": user or prompt}]
    t0 = time.perf_counter(); ttft = None; text = ""; stats = {}
    with requests.post(f"{OLLAMA}/api/chat", stream=True, timeout=300, json={
            "model": model, "stream": True, "think": False, "messages": msgs,
            "options": {"temperature": M["chat"]["temperature"], "num_predict": num_predict}}) as r:
        r.raise_for_status()
        for line in r.iter_lines():
            if not line: continue
            j = json.loads(line)
            tok = j.get("message", {}).get("content", "")
            if tok:
                if ttft is None: ttft = time.perf_counter() - t0
                text += tok
                if not quiet: sys.stdout.write(tok); sys.stdout.flush()
            if j.get("done"): stats = j
    total = time.perf_counter() - t0
    if not quiet: print()
    ec, ed = stats.get("eval_count", 0), stats.get("eval_duration", 1) / 1e9
    pc, pd = stats.get("prompt_eval_count", 0), stats.get("prompt_eval_duration", 1) / 1e9
    m = {"ttft": ttft or total, "gen_tps": ec / ed if ed else 0, "prompt_tps": pc / pd if pd else 0,
         "out_tok": ec, "in_tok": pc, "total": total, "rag_ms": rag_ms, "rag_hits": rag_hits}
    return text, m

def show(m):
    print(f"  ⏱ RAG {m['rag_ms']:.0f} ms ({m['rag_hits']:.0f} đoạn) | TTFT {m['ttft']*1000:.0f} ms | gen {m['gen_tps']:.1f} tok/s ({m['out_tok']:.0f} tok) | "
          f"prompt {m['prompt_tps']:.0f} tok/s ({m['in_tok']:.0f} tok) | total {m['total']*1000:.0f} ms")

def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("prompt", nargs="?"); ap.add_argument("-m", "--model", default=M["chat"]["model"], help="mặc định: models.yaml")
    ap.add_argument("-n", "--repeat", type=int, default=1); ap.add_argument("--raw", action="store_true", help="không dùng system prompt")
    ap.add_argument("--no-rag", action="store_true", help="không tra kho ~/ai/knowledge (chỉ knowledge.md)")
    ap.add_argument("-v", action="store_true", help="in các đoạn RAG đã lấy")
    ap.add_argument("--max", type=int, default=M["chat"]["max_tokens"], help="giới hạn token đầu ra (mặc định models.yaml chat.max_tokens, 0 = không giới hạn)")
    a = ap.parse_args()
    global KB
    use_rag = not a.raw and not a.no_rag
    if use_rag:
        from rag import KnowledgeBase
        KB = KnowledgeBase()
    npred = a.max if a.max > 0 else -1
    def prep(q, hist):
        if a.raw: return None, None, 0, 0
        return build_system(q, hist, use_rag, a.v)
    print(f"[model {a.model} | system prompt: {'no' if a.raw else 'lễ tân Viện Vật lý'} | kho: {f'{len(KB.chunks)} đoạn từ {len(KB._files())} file' if use_rag else 'tắt'} | max_tokens {a.max or '∞'}]")
    if a.prompt:
        ms = []
        for i in range(a.repeat):
            if a.repeat > 1: print(f"--- lần {i+1}")
            system, user, rms, nh = prep(a.prompt, [])
            _, m = run(a.model, a.prompt, [], system, npred, rag_ms=rms, rag_hits=nh, user=user); show(m); ms.append(m)
        if a.repeat > 1:
            avg = {k: sum(x[k] for x in ms) / len(ms) for k in ms[0]}
            print("=== trung bình"); show(avg)
        return
    print("Chế độ chat. Gõ câu hỏi, Enter. Ctrl+C để thoát.\n")
    history = []
    try:
        while True:
            q = input("👤 ").strip()
            if not q: continue
            system, user, rms, nh = prep(q, history[-10:])
            print("🤖 ", end="", flush=True)
            text, m = run(a.model, q, history[-10:], system, npred, rag_ms=rms, rag_hits=nh, user=user); show(m)
            history += [{"role": "user", "content": q}, {"role": "assistant", "content": text}]
    except (KeyboardInterrupt, EOFError):
        print("\nbye")

if __name__ == "__main__":
    main()
