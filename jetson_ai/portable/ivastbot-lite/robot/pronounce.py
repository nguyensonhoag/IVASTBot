#!/usr/bin/env python3
"""
Cách đọc: đổi văn bản TRƯỚC KHI đưa vào Piper để câu tiếng Việt lẫn từ tiếng Anh nghe mượt
("robot" -> "rô bốt", "IVASTBOT" -> "i vát bốt", "8h30" -> "8 giờ 30", số điện thoại đọc rời từng số).
Từ điển: pronounce.yaml (sửa xong: POST /reload). Thử: aisay "câu cần nghe".
Chữ hiển thị / lưu lịch sử KHÔNG đổi, chỉ phần đưa cho máy đọc.
"""
import os, re

VI_RX = re.compile(r"[ăâđêôơưàáạảãèéẹẻẽìíịỉĩòóọỏõùúụủũỳýỵỷỹâấầậẩẫêếềệểễôốồộổỗơớờợởỡưứừựửữăắằặẳẵ]", re.I)
PRON_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pronounce.yaml")
_pron = {"rules": {}, "letters": {}, "mtime": 0}
_has_en = [True]          # có nạp được giọng Anh không (ai_server đặt lúc khởi động)


def set_has_en(v): _has_en[0] = bool(v)


def load_pron():
    """Từ điển cách đọc (pronounce.yaml): 'robot' -> 'rô bốt' để giọng Việt đọc từ tiếng Anh cho mượt."""
    import yaml
    try:
        with open(PRON_FILE, encoding="utf-8") as f: d = yaml.safe_load(f) or {}
    except FileNotFoundError:
        d = {}
    rules = {}
    for lang in ("vi", "en"):
        sec = d.get(lang) or {}
        words = {k: str(v) for k, v in (sec.get("words") or {}).items()}
        # MỘT lượt thay cho tất cả các từ (thay lần lượt sẽ đọc lại kết quả vừa thay: "IVASTBOT"->"ai vát bốt"->"ây ai vát bốt")
        rx = None
        if words:
            keys = sorted(words, key=len, reverse=True)
            rx = re.compile(r"(?<![\w-])(" + "|".join(re.escape(k) for k in keys) + r")(?![\w-])", re.I)
        low = {k.lower(): v for k, v in words.items()}
        rules[lang] = {"rx": rx, "map": low, "re": [(re.compile(pat), rep) for pat, rep in (sec.get("regex") or [])]}
    _pron.update(rules=rules, letters={k.upper(): str(v) for k, v in (d.get("letters") or {}).items()},
                 mtime=os.path.getmtime(PRON_FILE) if os.path.exists(PRON_FILE) else 0)
    return {"words": sum(len(r["map"]) for r in rules.values()), "letters": len(_pron["letters"])}


load_pron()


def say_text(text, lang="vi", engine="piper"):
    """Chuẩn hoá TRƯỚC KHI đọc (không đổi văn bản hiển thị / lưu lịch sử).
    engine="vieneu": chỉ chuẩn hoá ngày giờ/số điện thoại — model tự đọc được từ tiếng Anh và viết tắt,
    phiên âm sang chữ Việt ("i meo") sẽ làm nó đọc SAI."""
    r = _pron["rules"].get(lang) or {}
    if r.get("rx") is not None and engine != "vieneu":
        text = r["rx"].sub(lambda m: r["map"].get(m.group(1).lower(), m.group(1)), text)
    for rx, rep in r.get("re", []):
        text = rx.sub(rep, text)
    if lang == "vi":                                       # số điện thoại (9-11 chữ số, bắt đầu bằng 0): đọc rời từng số
        def digits(m):
            d = [c for c in m.group(0) if c.isdigit()]
            return " ".join(d) if 9 <= len(d) <= 11 else m.group(0)
        text = re.sub(r"(?<!\d)0[\d]{1,4}(?:[ .]?[\d]{2,4}){1,3}(?!\d)", digits, text)
    if lang == "vi" and engine != "vieneu" and _pron["letters"]:   # viết tắt lạ còn sót -> đánh vần từng chữ cái
        text = re.sub(r"(?<![\w-])[A-Z]{2,5}(?![\w-])",
                      lambda m: " ".join(_pron["letters"].get(c, c) for c in m.group(0)), text)
    return re.sub(r"\s{2,}", " ", text).strip()


def lang_of(text):
    """Chọn giọng cho CẢ câu (không đổi giọng giữa câu). Câu tiếng Anh có lẫn tên riêng tiếng Việt
    ("… at Số 10 Đào Tấn") vẫn đọc bằng giọng Anh cho liền mạch."""
    if not _has_en[0] or not text: return "vi"
    words = re.findall(r"[^\W\d_]+", text, re.UNICODE)
    if not words: return "vi"
    vi_w = sum(1 for w in words if VI_RX.search(w))
    en_marker = re.search(r"\b(the|is|are|you|your|what|where|when|how|can|could|please|thank|thanks|hello|hi|and|of|for|do|does|we|our|i|to|at|in|on|it|there)\b",
                          text, re.I)
    if en_marker and vi_w / len(words) < 0.35: return "en"
    return "vi"
