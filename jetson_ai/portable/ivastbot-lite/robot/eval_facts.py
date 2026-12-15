#!/usr/bin/env python3
"""
Đo ĐỘ CHÍNH XÁC trên bộ đề eval_facts.yaml (~95 câu lấy từ chính kho kiến thức).
  aieval                    chạy hết, in câu sai, lưu ~/ai/logs/eval-<giờ>.json
  aieval --kind refuse      chỉ một loại (fact / refuse / en)
  aieval --compare a.json b.json   so hai lần chạy
  aieval --llm qwen3:8b     thử model khác (tạm đổi models.yaml, xong trả lại)
Mỗi câu một phiên mới (không dính lịch sử câu trước). Câu tiếng Anh còn bị chấm thêm: phải trả lời bằng tiếng Anh.
"""
import argparse, json, os, re, sys, time, uuid
import requests, yaml

HERE = os.path.dirname(os.path.abspath(__file__))
AI = os.environ.get("AI_URL", "http://127.0.0.1:8000")
LOG_DIR = os.path.expanduser(os.environ.get("AI_LOG_DIR") or "~/ai/logs")


EN_FUNC = set("the a an is are was of to in at on for and or by with from this that it its who what where when how "
              "you your we our can will be has have does do located director institute".split())
VI_FUNC = set("là của và các có được tại ạ anh chị tôi cho này với để những một người không".split())


def is_english(text):
    """Trả lời bằng tiếng Anh = có từ chức năng tiếng Anh, gần như không có từ chức năng tiếng Việt
    (tên riêng / địa chỉ tiếng Việt trong câu tiếng Anh vẫn tính là tiếng Anh)."""
    w = [x.lower() for x in re.findall(r"[^\W\d_]+", text)]
    return sum(x in EN_FUNC for x in w) >= 2 and sum(x in VI_FUNC for x in w) <= 1


def run(items):
    out = []
    for i, it in enumerate(items, 1):
        t = time.perf_counter()
        try:
            r = requests.post(f"{AI}/chat", json={"text": it["q"], "session": f"eval-{uuid.uuid4().hex[:8]}"}, timeout=120).json()
        except Exception as e:
            r = {"reply": f"<lỗi {e}>", "category": "error", "timings": {}}
        ms = round((time.perf_counter() - t) * 1000)
        reply = r.get("reply", "")
        ok = bool(re.search(it["expect"], reply, re.I))
        bad = bool(it.get("forbid") and re.search(it["forbid"], reply, re.I))
        lang = is_english(reply) if it["kind"] == "en" else True
        passed = ok and not bad and lang
        why = "" if passed else (it.get("forbid_why", "BỊA") if bad else ("SAI TIẾNG" if ok and not lang else "THIẾU"))
        out.append({**it, "reply": reply, "category": r.get("category"), "ms": ms, "pass": passed, "why": why,
                    "gen_tok": r.get("timings", {}).get("gen_tok"), "ttft_ms": r.get("timings", {}).get("ttft_ms")})
        print(f"\r  {i}/{len(items)}", end="", flush=True)
    print()
    return out


def summary(res):
    s = {}
    for k in ("fact", "refuse", "en", "all"):
        rows = [r for r in res if k == "all" or r["kind"] == k]
        if rows: s[k] = {"n": len(rows), "pass": sum(r["pass"] for r in rows),
                         "pct": round(100 * sum(r["pass"] for r in rows) / len(rows), 1)}
    s["hallucinated"] = sum(1 for r in res if r["why"] == "BỊA")
    ms = sorted(r["ms"] for r in res); s["ms_mean"] = round(sum(ms) / len(ms)); s["ms_p95"] = ms[int(len(ms) * .95) - 1]
    tok = [r["gen_tok"] for r in res if r.get("gen_tok")]; s["tok_mean"] = round(sum(tok) / len(tok)) if tok else None
    return s


def show(s, res=None):
    for k, name in (("fact", "Sự thật"), ("refuse", "Không bịa khi kho không có"), ("en", "Tiếng Anh"), ("all", "TỔNG")):
        if k in s: print(f"  {name:28} {s[k]['pass']:3}/{s[k]['n']:<3} = {s[k]['pct']:5.1f} %")
    print(f"  bịa: {s['hallucinated']} | trễ TB {s['ms_mean']} ms, p95 {s['ms_p95']} ms | {s['tok_mean']} token/câu")
    if res:
        fails = [r for r in res if not r["pass"]]
        if fails: print("\n  --- câu sai ---")
        for r in fails:
            print(f"  [{r['why']:9}] {r['q']}\n              -> {r['reply'][:150]}   (cần: {r['expect']})")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kind"); ap.add_argument("--compare", nargs=2); ap.add_argument("--llm")
    ap.add_argument("--file", default=os.path.join(HERE, "eval_facts.yaml")); ap.add_argument("-q", "--quiet", action="store_true")
    a = ap.parse_args()
    if a.compare:
        A, B = (json.load(open(f)) for f in a.compare)
        print(f"{'':30}{'A':>10}{'B':>10}")
        for k in ("fact", "refuse", "en", "all"):
            if k in A["summary"]: print(f"  {k:28}{A['summary'][k]['pct']:9.1f}%{B['summary'][k]['pct']:9.1f}%")
        for k in ("hallucinated", "ms_mean", "ms_p95", "tok_mean"): print(f"  {k:28}{A['summary'][k]!s:>10}{B['summary'][k]!s:>10}")
        a_ok = {r["q"]: r["pass"] for r in A["results"]}
        for r in B["results"]:
            if a_ok.get(r["q"]) is not None and a_ok[r["q"]] != r["pass"]:
                print(f"  {'+ ĐÚNG' if r['pass'] else '- SAI '}  {r['q']}")
        return
    items = yaml.safe_load(open(a.file, encoding="utf-8"))
    if a.kind: items = [i for i in items if i["kind"] == a.kind]
    restore = None
    if a.llm:                                                   # tạm đổi model chính rồi trả lại
        mp = os.path.join(HERE, "models.yaml"); restore = open(mp, encoding="utf-8").read()
        new = re.sub(r"(?m)^(llm:\n  model: )\S+", r"\g<1>" + a.llm, restore)
        open(mp, "w", encoding="utf-8").write(new); requests.post(f"{AI}/reload", timeout=600)
        print(f"[llm] tạm dùng {a.llm}, chờ làm nóng..."); time.sleep(3)
        while not requests.get(f"{AI}/health", timeout=10).json().get("warm"): time.sleep(3)
    try:
        model = requests.get(f"{AI}/health", timeout=10).json().get("llm")
        print(f"[eval] {len(items)} câu, model {model}")
        res = run(items); s = summary(res)
    finally:
        if restore is not None:
            open(os.path.join(HERE, "models.yaml"), "w", encoding="utf-8").write(restore)
            requests.post(f"{AI}/reload", timeout=600); print("[llm] đã trả lại models.yaml")
    show(s, None if a.quiet else res)
    os.makedirs(LOG_DIR, exist_ok=True)
    f = os.path.join(LOG_DIR, time.strftime("eval-%Y%m%d-%H%M%S.json"))
    json.dump({"model": model, "summary": s, "results": res}, open(f, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    print(f"[lưu] {f}")


if __name__ == "__main__":
    main()
