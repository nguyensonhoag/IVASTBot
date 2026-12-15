#!/usr/bin/env python3
"""
Bộ nhớ dài hạn (RAG) cho robot lễ tân – dùng như một "vault" Obsidian.
  Tài liệu: ~/ai/knowledge/**/*.md (thư mục con tuỳ ý; bỏ qua .obsidian, thư mục/file bắt đầu bằng "_" hoặc ".").
            Hỗ trợ frontmatter YAML (bỏ), [[wikilink]] / [[link|alias]] (giữ chữ), ghi chú HTML (bỏ).
            Chia đoạn theo tiêu đề ##/###, mỗi đoạn <= ~700 ký tự, mang theo tên file + tiêu đề để giữ ngữ cảnh.
  Embedding: Ollama (model trong models.yaml, mặc định bge-m3) -> cache ~/ai/knowledge/.index.json (theo hash nội dung + tên model)
  Truy hồi: cosine + điểm trùng từ khoá; trả top-k đoạn kèm nguồn.

  aikb reindex            # đánh chỉ mục lại (tự làm khi file đổi)
  aikb search "câu hỏi"   # xem robot sẽ lấy đoạn nào
"""
import glob, hashlib, json, os, re, sys, time, unicodedata
import numpy as np, requests
import models

KB_DIR = os.path.expanduser(os.environ.get("KB_DIR") or "~/ai/knowledge")
if not os.path.isdir(KB_DIR):                       # bộ kit mang đi máy khác: kho nằm cạnh thư mục robot/
    _alt = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "knowledge"))
    if os.path.isdir(_alt): KB_DIR = _alt
INDEX = os.path.join(KB_DIR, ".index.json")
MAX_CHUNK = 700


def _norm_words(text):
    t = unicodedata.normalize("NFC", text.lower())
    return set(re.findall(r"[0-9a-zà-ỹđ]{2,}", t))


def clean_note(text):
    """Bỏ frontmatter YAML, ghi chú HTML; [[link|alias]] -> alias, [[link]] -> link; bỏ ![[embed]]."""
    text = re.sub(r"\A---\n.*?\n---\n", "", text, flags=re.S)
    text = re.sub(r"<!--.*?-->", "", text, flags=re.S)
    text = re.sub(r"!\[\[[^\]]*\]\]", "", text)
    text = re.sub(r"\[\[([^\]|#]+)(?:#[^\]|]*)?(?:\|([^\]]+))?\]\]", lambda m: m.group(2) or m.group(1), text)
    return text


def chunk_markdown(path):
    """Chia theo ## / ###; đoạn dài chia tiếp theo dòng, mỗi chunk mang theo tiêu đề để giữ ngữ cảnh."""
    text = clean_note(open(path, encoding="utf-8").read())
    title = os.path.basename(path).replace(".md", "")
    m = re.match(r"\s*#\s+(.+)", text)
    if m: title = m.group(1).strip()
    chunks, head, buf = [], "", []
    def flush():
        body = "\n".join(l for l in buf if l.strip()).strip()
        if not body: return
        pieces, cur = [], ""
        for line in body.splitlines():
            if len(cur) + len(line) + 1 > MAX_CHUNK and cur:
                pieces.append(cur); cur = line
            else:
                cur = (cur + "\n" + line) if cur else line
        if cur: pieces.append(cur)
        for pc in pieces:
            chunks.append({"source": title, "section": head, "text": f"[{title} – {head}]\n{pc}" if head else f"[{title}]\n{pc}"})
    for line in text.splitlines():
        if re.match(r"\s*#{2,3}\s+", line):
            flush(); buf = []; head = re.sub(r"^\s*#+\s+", "", line).strip()
        elif re.match(r"\s*#\s+", line):
            continue
        else:
            buf.append(line)
    flush()
    return chunks


def embed(texts, ollama=None, model=None, timeout=None):
    m = models.M
    r = requests.post(f"{ollama or m['ollama']['url']}/api/embed",
                      json={"model": model or m["embedding"]["model"], "input": texts}, timeout=timeout or m["embedding"]["timeout_sec"])
    r.raise_for_status()
    v = np.asarray(r.json()["embeddings"], dtype=np.float32)
    return v / (np.linalg.norm(v, axis=1, keepdims=True) + 1e-9)


class KnowledgeBase:
    def __init__(self, kb_dir=KB_DIR, ollama=None, model=None, timeout=None):
        self.kb_dir = kb_dir
        self.ollama, self.model, self.timeout = ollama, model, timeout
        self.chunks, self.vecs, self.words = [], None, []
        self.covered = set()            # chỉ số các đoạn đã nằm sẵn trong prefix tĩnh -> không cần truy hồi
        self.load()

    def prefix(self, budget_chars=45000, priority=()):
        """Ghép nguyên văn các ghi chú vào PHẦN TĨNH của system prompt (được Ollama cache KV -> hỏi gì cũng không phải
        đọc lại). Lấy trọn từng file theo thứ tự ưu tiên rồi a-b-c cho tới khi hết ngân sách ký tự; file không vừa thì
        để lại cho RAG. -> (văn bản, danh sách file đã đưa vào, danh sách file còn lại)."""
        files = self._files()
        order = [f for name in priority for f in files if os.path.relpath(f, self.kb_dir) == name or os.path.basename(f) == name]
        order += [f for f in files if f not in order]
        parts, used, left, n = [], [], [], 0
        for f in order:
            txt = clean_note(open(f, encoding="utf-8").read()).strip()
            if txt and n + len(txt) <= budget_chars:
                parts.append(txt); used.append(os.path.relpath(f, self.kb_dir)); n += len(txt)
            elif txt:
                left.append(os.path.relpath(f, self.kb_dir))
        titles = set()
        for f in used:
            t = clean_note(open(os.path.join(self.kb_dir, f), encoding="utf-8").read())
            m = re.match(r"\s*#\s+(.+)", t); titles.add(m.group(1).strip() if m else f.replace(".md", ""))
        self.covered = {i for i, c in enumerate(self.chunks) if c["source"] in titles}
        return "\n\n".join(parts), used, left

    @property
    def has_overflow(self):
        """Còn đoạn nào chưa nằm trong prefix tĩnh (cần RAG) không."""
        return len(self.covered) < len(self.chunks)

    def _embed(self, texts):
        return embed(texts, self.ollama, self.model, self.timeout)

    def _files(self):
        out = []
        for f in glob.glob(os.path.join(self.kb_dir, "**", "*.md"), recursive=True):
            rel = os.path.relpath(f, self.kb_dir)
            if any(part.startswith((".", "_")) for part in rel.split(os.sep)): continue
            out.append(f)
        return sorted(out)

    def mtime(self):
        """Mốc thay đổi mới nhất của các file .md (rẻ, dùng để tự nạp lại)."""
        return max([os.path.getmtime(f) for f in self._files()] + [0])

    def _fingerprint(self):
        h = hashlib.sha1((self.model or models.M["embedding"]["model"]).encode())
        for f in self._files():
            h.update(f.encode()); h.update(open(f, "rb").read())
        return h.hexdigest()

    def load(self, force=False, ollama=None, model=None):
        if ollama: self.ollama = ollama
        if model: self.model = model
        fp = self._fingerprint()
        if not force and os.path.exists(INDEX):
            try:
                j = json.load(open(INDEX, encoding="utf-8"))
                if j.get("fingerprint") == fp:
                    self.chunks = j["chunks"]; self.vecs = np.asarray(j["vecs"], dtype=np.float32)
                    self.words = [_norm_words(c["text"]) for c in self.chunks]
                    return False
            except Exception:
                pass
        self.reindex(fp)
        return True

    def reindex(self, fp=None):
        t = time.time()
        self.chunks = [c for f in self._files() for c in chunk_markdown(f)]
        self.vecs = self._embed([c["text"] for c in self.chunks]) if self.chunks else np.zeros((0, 1), np.float32)
        self.words = [_norm_words(c["text"]) for c in self.chunks]
        json.dump({"fingerprint": fp or self._fingerprint(), "model": self.model or models.M["embedding"]["model"], "chunks": self.chunks,
                   "vecs": self.vecs.tolist()}, open(INDEX, "w", encoding="utf-8"), ensure_ascii=False)
        print(f"[rag] indexed {len(self.chunks)} chunks from {len(self._files())} files in {time.time()-t:.1f}s", file=sys.stderr)

    def search(self, query, k=4, min_score=0.45, skip_covered=True):
        if not self.chunks: return []
        q = self._embed([query])[0]
        cos = self.vecs @ q
        qw = _norm_words(query)
        lex = np.array([len(qw & w) / (len(qw) + 1e-9) for w in self.words], dtype=np.float32)
        score = 0.8 * cos + 0.2 * lex
        if skip_covered and self.covered:
            score = score.copy(); score[list(self.covered)] = -1
        idx = np.argsort(-score)[:k]
        return [{"score": float(score[i]), "cos": float(cos[i]), **self.chunks[i]} for i in idx if score[i] >= min_score]

    def context(self, query, k=4, max_chars=2200, min_score=0.45):
        hits = self.search(query, k=k, min_score=min_score); out, n = [], 0
        for h in hits:
            if n + len(h["text"]) > max_chars: continue      # bỏ qua đoạn quá dài, vẫn xét đoạn sau
            out.append(h["text"]); n += len(h["text"])
        return "\n\n".join(out), hits

    @staticmethod
    def expand_query(text, prev_user=None):
        """Câu hỏi -> câu truy vấn: ghép câu trước nếu là câu tỉnh lược ("còn ai nữa?"),
        thêm "(Viện Vật lý)" vì robot đứng ở Viện Vật lý (tránh lẫn với Viện Hàn lâm / viện khác)."""
        q = text
        if prev_user and len(text) < 30 and re.search(r"\b(còn|nữa|đó|ấy|này|họ|thế|vậy|kia|con|nua|nx)\b", text, re.I):
            q = prev_user + " " + text
        if not re.search(r"hàn lâm|vast|viện toán|viện hoá|viện hóa|học viện|gust|usth", q, re.I):
            q += " (Viện Vật lý)"
        return q

    def reference(self, text, prev_user=None, k=4, max_chars=2200, min_score=0.45):
        """Một lần gọi: mở rộng truy vấn -> tìm (chỉ trong phần chưa nằm ở prefix) -> (đoạn tham khảo, hit, ms)."""
        if not self.has_overflow: return "", [], 0
        t = time.time()
        ctx, hits = self.context(self.expand_query(text, prev_user), k=k, max_chars=max_chars, min_score=min_score)
        return ctx, hits, round((time.time() - t) * 1000)

    def all_text(self):
        return "\n".join(c["text"] for c in self.chunks)


if __name__ == "__main__":
    kb = KnowledgeBase()
    if len(sys.argv) > 1 and sys.argv[1] == "reindex":
        kb.reindex(); print("ok")
    elif len(sys.argv) > 2 and sys.argv[1] == "search":
        t = time.time(); hits = kb.search(" ".join(sys.argv[2:]), k=5, min_score=0, skip_covered=False)
        print(f"({(time.time()-t)*1000:.0f} ms)")
        for h in hits: print(f"{h['score']:.3f} (cos {h['cos']:.3f}) {h['source']} – {h['section']}\n    {h['text'][:160].replace(chr(10),' ')!r}")
    else:
        print(__doc__)
