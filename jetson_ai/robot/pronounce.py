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


DIGITS = {"vi": "không một hai ba bốn năm sáu bảy tám chín".split(),
          "en": "zero one two three four five six seven eight nine".split()}
# (+84 24) 38347953 · +84 24 3834 7953 · 024.3791.9977 · 0243 766 1194 · 0912345678 · 38347953 (đứng riêng, 7-8 số)
PHONE_RX = re.compile(r"(?<![\w.])(?:\(?\+84\)?[\s.-]*\(?(?P<area>\d{1,3})\)?[\s.-]*(?P<num>\d[\d\s.-]{5,11}\d)"
                      r"|(?P<dom>\(?0\d{1,3}\)?(?:[\s.-]?\d{2,4}){2,3})"
                      r"|(?P<loc>\d{7,8}))(?![\w])")


def _phone_groups(d):
    """Chia nhóm cho dễ nghe: 024 3834 7953 (cố định Hà Nội), 0912 345 678 (di động), còn lại 3-3-..."""
    if d.startswith("02") and len(d) == 11: g = [3, 4, 4]
    elif d.startswith("0") and len(d) == 10: g = [4, 3, 3]
    elif len(d) == 8: g = [4, 4]
    else: g = [3] * (len(d) // 3); g[-1] += len(d) % 3
    out, i = [], 0
    for n in g: out.append(d[i:i + n]); i += n
    return out


def say_phones(text, lang="vi"):
    """Số điện thoại đọc TỪNG CHỮ SỐ bằng chữ, có ngắt nhóm ("không hai bốn, ba tám ba bốn, bảy chín năm ba").
    Để nguyên chữ số thì giọng đọc coi là số lớn: "ba mươi tám triệu ba trăm..." hoặc "cộng tám mươi tư"."""
    words = DIGITS.get(lang, DIGITS["vi"])
    def rep(m):
        if m.group("num"):                                  # +84 24 ... -> 024 ...
            d = "0" + m.group("area") + re.sub(r"\D", "", m.group("num"))
        else:
            d = re.sub(r"\D", "", m.group(0))
        if not 7 <= len(d) <= 11: return m.group(0)
        return ", ".join(" ".join(words[int(c)] for c in grp) for grp in _phone_groups(d))
    return PHONE_RX.sub(rep, text)


EMAIL_RX = re.compile(r"\b([\w.+-]+)@([\w-]+(?:\.[\w-]+)+)\b")
# phần hay gặp trong email/tên miền của Viện; phần khác <= 3 chữ thì đánh vần, dài hơn để nguyên
EMAIL_WORDS = {"vi": {"iop": "i ô pê", "vast": "vát", "vn": "vê en", "gov": "gốp", "edu": "e đu", "gust": "gớt",
                      "office": "ốp phít", "vanthu": "văn thư", "vp": "vê pê", "com": "com", "gmail": "gờ meo"},
               "en": {"iop": "I O P", "vn": "V N", "vanthu": "van thu", "vp": "V P"}}
ONSETS = {"ngh", "ng", "nh", "ch", "gh", "gi", "kh", "ph", "qu", "th", "tr"}
AT_DOT = {"vi": (" a còng ", " chấm "), "en": (" at ", " dot ")}


def say_emails(text, lang="vi"):
    words, (at, dot) = EMAIL_WORDS.get(lang, {}), AT_DOT.get(lang, AT_DOT["vi"])
    letters = _pron["letters"] if lang == "vi" else {}
    spell = (lambda t: " ".join(letters.get(c.upper(), c) for c in t)) if letters else (lambda t: " ".join(t.upper()))
    def part(p):
        if "-" in p: return (" gạch ngang " if lang == "vi" else " dash ").join(part(x) for x in p.split("-"))
        if p.lower() in words: return words[p.lower()]
        if not p.isalpha(): return p
        if len(p) <= 3: return spell(p)
        # "nmtien" = n + m + tien (chữ cái đầu họ, tên đệm + tên): đánh vần phần phụ âm đứng trước âm đầu hợp lệ
        v = next((i for i, c in enumerate(p.lower()) if c in "aeiouy"), None)
        if v:
            pre = p[:v].lower()
            onset = next((pre[-k:] for k in (3, 2, 1) if len(pre) >= k and (pre[-k:] in ONSETS or k == 1)), "")
            if len(pre) > len(onset): return spell(p[:v - len(onset)]) + " " + p[v - len(onset):]
        return p
    def rep(m):
        local = dot.join(part(x) for x in re.split(r"[.]", m.group(1)))
        dom = dot.join(part(x) for x in m.group(2).split("."))
        return f"{local}{at}{dom}"
    return EMAIL_RX.sub(rep, text)


def say_text(text, lang="vi", engine="piper"):
    """Chuẩn hoá TRƯỚC KHI đọc (không đổi văn bản hiển thị / lưu lịch sử).
    engine="vieneu": chỉ chuẩn hoá ngày giờ/số điện thoại — model tự đọc được từ tiếng Anh và viết tắt,
    phiên âm sang chữ Việt ("i meo") sẽ làm nó đọc SAI."""
    text = say_phones(text, lang)                          # TRƯỚC các quy tắc khác ("024.3836" không thành "024 chấm 3836")
    text = say_emails(text, lang)                          # office@iop.vast.vn -> "office a còng i ô pê chấm vát chấm vê en"
    r = _pron["rules"].get(lang) or {}
    if r.get("rx") is not None and engine != "vieneu":
        text = r["rx"].sub(lambda m: r["map"].get(m.group(1).lower(), m.group(1)), text)
    for rx, rep in r.get("re", []):
        text = rx.sub(rep, text)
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
