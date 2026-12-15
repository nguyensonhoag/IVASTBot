"""python3 -m pytest -q test/test_motion_cmd.py  (hoặc chạy thẳng: python3 test/test_motion_cmd.py)"""
import math, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from jetson_ai_bridge.motion_cmd import parse, parse_all, words_to_number, MAX_BACK, MAX_FWD

D = math.radians
CASES = [
    ('tiến lên 20 cm', ('move', 0.20)), ('tiến 10 cm', ('move', 0.10)), ('Tiến lên 10cm.', ('move', 0.10)),
    ('tiến hai mươi phân', ('move', 0.20)), ('tiến 2 tấc', ('move', 0.20)), ('tiến 0.3 mét', ('move', 0.30)),
    ('đi thẳng 15 xăng-ti-mét', ('move', 0.15)), ('tiến một bước', ('move', 0.10)), ('tiến 2 bước', ('move', 0.20)),
    ('tiến lên một chút', ('move', 0.10)), ('tiến 20', ('move', 0.20)), ('tiến 3 mét', ('move', MAX_FWD)),
    ('lùi 5 cm', ('move', -0.05)), ('lùi lại 10 phân', ('move', -0.10)), ('lùi một chút', ('move', -0.05)),
    ('lùi mười lăm phân', ('move', -0.15)), ('lùi 1 mét', ('move', -MAX_BACK)), ('lùi một bước', ('move', -0.10)),
    ('quay trái 45 độ', ('turn', D(45))), ('xoay phải 30 độ', ('turn', -D(30))), ('quay sang trái', ('turn', D(90))),
    ('rẽ phải chín mươi độ', ('turn', -D(90))), ('quay đầu', ('turn', math.pi)), ('quay trái một chút', ('turn', D(15))),
    ('xoay trái 720 độ', ('turn', math.pi)), ('quay phải nửa vòng', ('turn', -math.pi)), ('tiến sĩ Tiến ở phòng 3', None), ('cho tôi gặp tiến sĩ 5 phút', None),
    ('dừng lại', ('stop', 0)), ('Dừng!', ('stop', 0)), ('đứng yên', ('stop', 0)),
    ('phòng PLC ở đâu', None), ('dẫn tôi lên tầng 3', None), ('quay lại', None), ('tiến sĩ Tiến ở phòng nào', None),
    ('bạn tên là gì', None), ('năm nay là năm bao nhiêu', None), ('lên tầng ba thế nào', None),
]


def test_cases():
    bad = []
    for text, want in CASES:
        got = parse(text)
        g = None if got is None else (got.kind, got.value)
        ok = (g is None and want is None) or (g is not None and want is not None and g[0] == want[0]
                                               and abs(g[1] - want[1]) < 1e-6)
        if not ok: bad.append(f'{text!r}: got {g} want {want}')
    assert not bad, '\n'.join(bad)


MARKS = [
    ('lưu vị trí là cửa', ('save', 'cửa')), ('lưu điểm A', ('save', 'a')), ('lưu vị trí này tên là bàn thầy', ('save', 'bàn thầy')),
    ('đánh dấu điểm một', ('save', '1')), ('lưu vị trí', ('save', '')), ('nhớ vị trí này là góc phòng nhé', ('save', 'góc phòng')),
    ('Lưu điểm "Cửa ra vào".', ('save', 'cửa ra vào')), ('bạn nhớ tên tôi không', None),
    ('về cửa', ('goto', 'cửa')), ('quay về điểm A', ('goto', 'a')), ('quay lại điểm một nhé', ('goto', '1')),
    ('đi về bàn thầy giúp mình', ('goto', 'bàn thầy')), ('trở về góc phòng', ('goto', 'góc phòng')), ('về điểm 2', ('goto', '2')),
    ('các điểm đã lưu', ('list', '')), ('đã lưu những điểm nào', ('list', '')),
    ('xóa điểm A', ('delete', 'a')), ('xóa hết điểm', ('delete', '')), ('xoá tất cả các điểm đã lưu', ('delete', '')),
    ('quay lại', None), ('quay trái 30 độ', ('turn', None)), ('tiến 10 cm', ('move', None)),
]


def test_marks():
    bad = []
    for text, want in MARKS:
        got = parse(text)
        g = None if got is None else (got.kind, got.name if got.kind in ('save', 'goto', 'list', 'delete') else None)
        if g != want: bad.append(f'{text!r}: got {g} want {want}')
    assert not bad, '\n'.join(bad)


SEQ = [
    ('lên 10 cm, xoay trái 15 độ và tiến tiếp 20cm', [('move', .10), ('turn', D(15)), ('move', .20)]),
    ('tiến 30 cm rồi lưu điểm A', [('move', .30), ('save', 'a')]),
    ('quay phải 90 độ, lùi 5 cm sau đó về cửa', [('turn', -D(90)), ('move', -.05), ('goto', 'cửa')]),
    ('tiến 10 cm', [('move', .10)]),
    ('quay phải 5 độ rồi tiếp 10cm', [('turn', -D(5)), ('move', .10)]),
    ('lùi 5 cm rồi tiếp 5 cm', [('move', -.05), ('move', -.05)]),
    ('quay trái 20 độ, tiếp 10 độ', [('turn', D(20)), ('turn', D(10))]),
    ('tiến 10 cm và kể chuyện cười', None),
    ('lên tầng 3 rồi rẽ trái', None),
    ('bạn tên gì và ở đâu', None),
]


def _key(c): return (c.kind, round(c.value, 4) if c.kind in ('move', 'turn') else c.name)


def test_seq():
    bad = []
    for text, want in SEQ:
        got = parse_all(text)
        g = None if got is None else [_key(c) for c in got]
        w = None if want is None else [(k, round(v, 4) if isinstance(v, float) else v) for k, v in want]
        if g != w: bad.append(f'{text!r}: got {g} want {w}')
    assert not bad, '\n'.join(bad)


def test_words():
    assert words_to_number('hai mươi lăm'.split()) == 25
    assert words_to_number('một trăm'.split()) == 100
    assert words_to_number('mười'.split()) == 10
    assert words_to_number('ba rưỡi'.split()) == 3.5
    assert words_to_number(['phòng']) is None


if __name__ == '__main__':
    n = 0
    for text, want in CASES:
        got = parse(text); g = None if got is None else (got.kind, round(got.value, 4))
        w = None if want is None else (want[0], round(want[1], 4)); n += g != w
        print(('  ok  ' if g == w else '  FAIL') + f'  {text!r:40} -> {g}' + ('' if g == w else f'   (cần {w})'))
    for text, want in MARKS:
        got = parse(text); g = None if got is None else (got.kind, got.name if got.kind in ('save', 'goto', 'list', 'delete') else None)
        n += g != want; print(('  ok  ' if g == want else '  FAIL') + f'  {text!r:40} -> {g}' + ('' if g == want else f'   (cần {want})'))
    try: test_seq(); print('  ok    chuỗi lệnh', len(SEQ))
    except AssertionError as e: n += 1; print('  FAIL  chuỗi lệnh:\n' + str(e))
    test_words(); tot = len(CASES) + len(MARKS) + 1; print(f'{tot - n}/{tot}'); sys.exit(1 if n else 0)
