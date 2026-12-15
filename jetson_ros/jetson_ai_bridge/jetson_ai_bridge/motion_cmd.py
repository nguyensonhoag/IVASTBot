"""
Lệnh chuyển động ngắn bằng lời (chỉ dùng ở mode debug `motion` của ivastbot.sh).

  parse("tiến lên 20 cm")        -> Cmd('move', 0.20)
  parse("lùi hai mươi phân")     -> Cmd('move', -0.20)
  parse("quay trái 45 độ")       -> Cmd('turn', +45°)   (trái = dương, theo ROS)
  parse("quay đầu")              -> Cmd('turn', 180°)
  parse("dừng lại")              -> Cmd('stop', 0)
  parse("phòng PLC ở đâu")       -> None
  parse("lưu vị trí là cửa")     -> Cmd('save', name='cửa')      (tối đa MAX_MARKS điểm, theo odom)
  parse("về cửa")                -> Cmd('goto', name='cửa')      (node kiểm tra tên đã lưu chưa)
  parse("các điểm đã lưu")       -> Cmd('list')      parse("xóa điểm cửa") -> Cmd('delete', name='cửa')

Mover: /cmd_vel + odom vòng kín (giống nudge.py đã test 3/11: +10,2 / -5,3 cm), có chặn thời gian,
chặn quãng tối đa và kiểm tra vật cản bằng /scan theo hướng đi.
"""
import math, re, threading, time
from dataclasses import dataclass

# ---------- giới hạn an toàn (môi trường hẹp: lùi ít hơn tiến) ----------
MAX_FWD, MAX_BACK, MAX_TURN_DEG = 0.50, 0.20, 180.0
MAX_MARKS, MAX_GOTO = 5, 6.0                      # số điểm lưu tạm, quãng về tối đa (m)
GOTO_SPEED, GOTO_SLOW = 0.12, 0.04                # m/s: đi về, chậm lại trong 15 cm cuối
GOTO_TURN = 0.45                                  # rad/s: quay tại chỗ khi về điểm
LIN_SPEED, ANG_SPEED = 0.08, 0.30                 # m/s, rad/s
STEP_M = 0.10                                     # "một bước"
CLEARANCE = 0.25                                  # chừa thêm trước vật cản (m)
SECTOR_DEG = 25.0                                 # cung kiểm tra quanh hướng đi

_DIGITS = {'không': 0, 'một': 1, 'mốt': 1, 'hai': 2, 'ba': 3, 'bốn': 4, 'tư': 4, 'năm': 5, 'lăm': 5,
           'sáu': 6, 'bảy': 7, 'bẩy': 7, 'tám': 8, 'chín': 9, 'mười': 10, 'rưỡi': 0.5}


@dataclass
class Cmd:
    kind: str          # move | turn | stop | save | goto | list | delete
    value: float = 0.0 # m (move, âm = lùi) | rad (turn, dương = trái)
    capped: bool = False
    name: str = ''     # tên điểm (save/goto/delete); delete với name '' = xóa hết

    def speak(self):
        if self.kind == 'stop': return 'Mình dừng lại rồi.'
        if self.kind == 'move':
            cm = round(abs(self.value) * 100)
            return f'Mình {"tiến" if self.value > 0 else "lùi"} {cm} xăng ti mét.'
        deg = round(abs(math.degrees(self.value)))
        return f'Mình quay {"trái" if self.value > 0 else "phải"} {deg} độ.'

    def label(self):
        if self.kind == 'goto': return f'📍 về {self.name}'
        if self.kind == 'move': return f'{"↑ tiến" if self.value > 0 else "↓ lùi"} {round(abs(self.value) * 100)} cm'
        if self.kind == 'turn':
            return f'{"↺ trái" if self.value > 0 else "↻ phải"} {round(abs(math.degrees(self.value)))}°'
        return '■ dừng'


def words_to_number(ws):
    """['hai','mươi','lăm'] -> 25, ['một','trăm'] -> 100, ['ba','rưỡi'] -> 3.5. None nếu không phải số."""
    total, cur, seen = 0.0, 0.0, False
    for w in ws:
        if w in ('mươi', 'chục'):
            cur = (cur or 1) * 10; seen = True
        elif w == 'trăm':
            total += (cur or 1) * 100; cur = 0; seen = True
        elif w == 'linh' or w == 'lẻ':
            seen = True
        elif w in _DIGITS:
            cur += _DIGITS[w]; seen = True
        else:
            return None
    return total + cur if seen else None


_NUM = r'(\d+(?:[.,]\d+)?|(?:(?:không|một|mốt|hai|ba|bốn|tư|năm|lăm|sáu|bảy|bẩy|tám|chín|mười|mươi|chục|trăm|linh|lẻ|rưỡi)\s*)+)'
_UNIT = r'(cm|vòng|centimet|xen ti mét|xăng ti mét|xăng-ti-mét|xentimet|phân|tấc|mm|mi li mét|m\b|mét|bước|độ|°)?'
_STOP = re.compile(r'^\s*(dừng|dừng lại|đứng lại|đứng yên|thôi|stop|phanh)\b', re.I)
_MOVE = re.compile(r'\b(tiến(?! sĩ| bộ| độ| hành| triển)|đi thẳng|lùi|đi lùi|lùi lại|forward|back|'
                   r'(?:đi )?lên(?=\s+(?:\d|một|hai|ba|bốn|năm|sáu|bảy|tám|chín|mười|chút|tí)))(?=\s|$|\d)', re.I)
_TURN = re.compile(r'\b(quay|xoay|rẽ|turn)\b', re.I)
_LITTLE = re.compile(r'\b(một chút|chút|một tí|tí|xíu|nhẹ)\b')
_QUESTION = re.compile(r'\b(phòng|ở đâu|đâu|ai|gì|nào|bao nhiêu|sao|thế nào|như thế nào|là)\b')
_QTY = re.compile(_NUM + r'\s*' + _UNIT, re.I)


def _qty(text):
    """Số + đơn vị đầu tiên trong câu -> (số, đơn vị) hoặc (None, None)."""
    for m in _QTY.finditer(text):
        raw, unit = m.group(1).strip(), (m.group(2) or '').lower()
        n = float(raw.replace(',', '.')) if raw[0].isdigit() else words_to_number(raw.split())
        if n is not None: return n, unit
    return None, None


_NUMNAME = {'một': '1', 'hai': '2', 'ba': '3', 'bốn': '4', 'tư': '4', 'năm': '5', 'sáu': '6', 'bảy': '7', 'tám': '8',
            'chín': '9', 'mười': '10'}
_FILLER = r'(nhé|nha|nhá|đi|giúp mình|giúp tôi|giúp em|giùm|với|nào|ngay|luôn|lại)'


def norm_name(s):
    """'Điểm Một nhé' -> '1', '"Cửa ra vào"' -> 'cửa ra vào'. Dùng làm khóa điểm lưu."""
    s = re.sub(r'["“”\'‘’.,!?:;]', ' ', (s or '').lower())
    s = ' '.join(s.split())
    s = re.sub(r'^(cái |tên |là |tên là )*(điểm|vị trí|chỗ|nơi)( số)?\s*', '', s)
    while True:
        n = re.sub(r'\s+' + _FILLER + r'$', '', s)
        if n == s: break
        s = n
    if s in _NUMNAME: s = _NUMNAME[s]
    w = words_to_number(s.split()) if s and not s[0].isdigit() else None
    if w is not None and w == int(w) and len(s.split()) <= 3: s = str(int(w))
    return s.strip()


def strip_accents(s):
    import unicodedata
    return ''.join(c for c in unicodedata.normalize('NFD', s) if unicodedata.category(c) != 'Mn').replace('đ', 'd')


_SAVE = re.compile(r'^(hãy |bạn )?(lưu|ghi nhớ|nhớ|đánh dấu)( lại)?( tạm)?( giúp mình| giúp tôi)?'
                   r'( vị trí| điểm| chỗ)?( hiện tại| này| đây)?( (là|tên là|tên|với tên|thành|làm))?(\s+(?P<name>.+))?$')
_GOTO = re.compile(r'^(hãy |bạn )?(quay về|quay lại|trở về|trở lại|đi về|chạy về|về lại|về|đi tới|đi đến|tới|đến)'
                   r'( lại)?( điểm| vị trí| chỗ)?\s+(?P<name>.+)$')
_LIST = re.compile(r'(danh sách|các|những) (điểm|vị trí)( đã)? lưu|đã lưu (những |các )?(điểm|vị trí|gì)|'
                   r'lưu (những|các) (điểm|vị trí) nào|có (những )?điểm nào')
_DEL = re.compile(r'^(hãy )?(xóa|xoá|bỏ|quên)( hết| tất cả)?( các| những)?( điểm| vị trí)( đã lưu)?\s*(?P<name>.*)$')


def parse_mark(t):
    """Lệnh điểm lưu tạm (đã lower). Kiểm tra TRƯỚC lệnh chuyển động: "lưu vị trí là X" có chữ 'là'."""
    m = _DEL.match(t)
    if m:
        name = norm_name(m.group('name'))
        return Cmd('delete', name='' if (m.group(3) or name in ('', 'hết', 'tất cả')) else name)
    if _LIST.search(t): return Cmd('list')
    m = _SAVE.match(t)
    if m and m.group(2) in ('nhớ', 'ghi nhớ') and not m.group(6): m = None    # "bạn nhớ tên tôi không" không phải lệnh lưu
    if m and len(t.split()) <= 10:
        return Cmd('save', name=norm_name(m.group('name') or ''))
    m = _GOTO.match(t)
    if m and len(t.split()) <= 8:
        name = norm_name(m.group('name'))
        if name: return Cmd('goto', name=name)
    return None


def parse(text):
    t = ' '.join((text or '').lower().replace('-', ' ').split()).rstrip('.!?, ')
    if not t: return None
    t = re.sub(r'(\d)\s*(cm|mm|m)\b', r'\1 \2', t)
    mk = parse_mark(t)
    if mk is not None: return mk
    if _STOP.search(t) and len(t.split()) <= 4: return Cmd('stop', 0.0)
    if _QUESTION.search(t) or len(t.split()) > 10: return None   # câu hỏi / câu dài -> để LLM trả lời
    if re.search(r'\bquay (đầu|lại phía sau|ngược lại)\b|\bquay một vòng nửa\b', t):
        return Cmd('turn', math.pi)
    turn, move = _TURN.search(t), _MOVE.search(t)
    if turn and (move is None or turn.start() < move.start()):
        if len(t[:turn.start()].split()) > 3: return None
        right = re.search(r'\b(phải|right|cùng chiều kim)\b', t)
        left = re.search(r'\b(trái|left|ngược chiều kim)\b', t)
        if not (left or right): return None                    # "quay lại" mơ hồ -> không đoán
        n, unit = _qty(t)
        if re.search(r'\bnửa vòng\b', t): n, unit = 0.5, 'vòng'
        if _LITTLE.search(t) and not unit: n = None; deg = 15.0
        else: deg = 90.0 if n is None else n * (360 if unit == 'vòng' else 1)
        if unit not in (None, '', 'độ', '°', 'vòng'): return None         # "quay trái 2 mét" -> lạ, bỏ
        capped = deg > MAX_TURN_DEG
        deg = min(deg, MAX_TURN_DEG)
        if deg <= 0: return None
        sign = -1 if (right and not left) else 1
        return Cmd('turn', sign * math.radians(deg), capped)
    if move:
        back = move.group(1) in ('lùi', 'đi lùi', 'lùi lại', 'back')
        if len(t[:move.start()].split()) > 3: return None      # lệnh luôn ngắn, động từ ở đầu câu
        n, unit = _qty(t[move.start():])
        if n is not None and not unit and _LITTLE.search(t): n = None     # "tiến một chút" ≠ 1 m
        if n is None:
            if not (_LITTLE.search(t) or re.search(r'\bbước\b', t)): return None
            dist = STEP_M if not back else STEP_M / 2
        else:
            mult = {'cm': .01, 'centimet': .01, 'xen ti mét': .01, 'xăng ti mét': .01, 'xentimet': .01, 'phân': .01,
                    'tấc': .1, 'mm': .001, 'mi li mét': .001, 'm': 1, 'mét': 1, 'bước': STEP_M}.get(unit)
            if mult is None:
                if unit in ('độ', '°'): return None
                mult = 1 if n < 1 else .01                      # không đơn vị: "tiến 20" = 20 cm, "tiến 0.3" = 0.3 m
            dist = n * mult
        lim = MAX_BACK if back else MAX_FWD
        capped = dist > lim
        dist = min(dist, lim)
        if dist <= 0.005: return None
        return Cmd('move', -dist if back else dist, capped)
    return None


MAX_STEPS = 6
_SPLIT = re.compile(r'\s*(?:,|;|\bvà sau đó\b|\bsau đó\b|\bvà\b|\brồi\b|\bxong\b|\btiếp theo\b|\bthen\b)\s*')


def parse_all(text):
    """Câu có thể chứa nhiều lệnh: "lên 10 cm, xoay trái 15 độ và tiến tiếp 20cm" -> [move, turn, move].
    Mọi đoạn phải là lệnh thì mới nhận (không thì None -> để LLM trả lời). Một lệnh -> list 1 phần tử."""
    one = parse(text)
    parts = [p for p in _SPLIT.split(' '.join((text or '').lower().split()).rstrip('.!?, ')) if p and p.strip()]
    if len(parts) <= 1: return [one] if one else None
    cmds = []
    for p in parts:
        c = parse(p)
        if c is None and cmds and re.match(r'^(thêm |tiếp |tiếp tục |làm tiếp |đi tiếp )', p):
            c = _continue(p, cmds[-1])                   # "…rồi tiếp 10cm": STT hay nuốt chữ "tiến"
        cmds.append(c)
    if all(cmds) and len(cmds) <= MAX_STEPS and not any(c.kind in ('list', 'delete') for c in cmds):
        return cmds
    if one and one.kind == 'save': return [one]          # "lưu điểm cửa và bàn" = lưu 1 điểm tên "cửa và bàn"
    return None                                           # "tiến 10 cm và kể chuyện cười": nửa lệnh nửa hỏi -> để LLM


def _continue(seg, prev):
    """'tiếp 10cm' sau một lệnh: quãng -> đi tiếp (cùng chiều nếu trước là đi, không thì tiến), độ -> quay tiếp cùng chiều."""
    n, unit = _qty(seg)
    if n is None: return None
    if unit in ('độ', '°'):
        sign = 1 if prev.kind != 'turn' or prev.value > 0 else -1
        return parse(('quay trái ' if sign > 0 else 'quay phải ') + f'{n:g} độ')
    sign = -1 if prev.kind == 'move' and prev.value < 0 else 1
    return parse(('lùi ' if sign < 0 else 'tiến ') + seg.split(None, 1)[1])


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Mover:
    """Chạy Cmd trên robot. Gọi từ thread riêng; stop() từ bất kỳ thread nào."""

    def __init__(self, node, cb_group=None, cmd_topic='/cmd_vel', odom_topic='/drivetrain_controller/odom',
                 scan_topic='/scan'):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from rclpy.qos import qos_profile_sensor_data
        self.node, self.Twist = node, Twist
        self.pub = node.create_publisher(Twist, cmd_topic, 10)
        self.pose = None          # (x, y, yaw, t)
        self.scan = None
        node.create_subscription(Odometry, odom_topic, self._odom, 20, callback_group=cb_group)
        node.create_subscription(LaserScan, scan_topic, lambda m: setattr(self, 'scan', (m, time.time())),
                                 qos_profile_sensor_data, callback_group=cb_group)
        self.lock = threading.Lock()
        self.abort = threading.Event()

    def _odom(self, m):
        p = m.pose.pose
        self.pose = (p.position.x, p.position.y, _yaw(p.orientation), time.time())

    def ready(self):
        return self.pose is not None and time.time() - self.pose[3] < 1.0 and self.pub.get_subscription_count() > 0

    def free_space(self, forward=True):
        """Khoảng trống nhỏ nhất (m) trong cung ±SECTOR_DEG quanh hướng đi; None nếu lidar không thấy hướng đó."""
        if self.scan is None or time.time() - self.scan[1] > 1.0: return None
        m = self.scan[0]
        centre = 0.0 if forward else math.pi
        best, seen = math.inf, False
        for i, r in enumerate(m.ranges):
            a = _wrap(m.angle_min + i * m.angle_increment - centre)
            if abs(a) > math.radians(SECTOR_DEG): continue
            seen = True
            if m.range_min < r < m.range_max and r < best: best = r
        return best if seen else None

    def stop(self):
        self.abort.set()
        for _ in range(5): self.pub.publish(self.Twist()); time.sleep(0.02)

    def run(self, cmd, on_progress=None):
        """-> (ok, lời nhắn, quãng đã đi [m hoặc rad])."""
        if cmd.kind == 'stop':
            self.stop(); return True, 'stopped', 0.0
        if not self.ready():
            return False, 'no_base', 0.0
        if not self.lock.acquire(blocking=False):
            return False, 'busy', 0.0
        self.abort.clear()
        try:
            return self._run(cmd, on_progress)
        finally:
            for _ in range(10): self.pub.publish(self.Twist()); time.sleep(0.02)
            self.lock.release()

    def here(self):
        """(x, y, yaw) hiện tại trong khung odom, None nếu chưa có odom tươi."""
        if self.pose is None or time.time() - self.pose[3] > 1.0: return None
        return self.pose[:3]

    def goto(self, x, y, yaw):
        """Về điểm (x, y, yaw) khung odom: quay hướng -> đi thẳng có bám hướng -> quay đúng yaw lúc lưu.
        -> (ok, lý do, quãng còn lại m)."""
        if not self.ready(): return False, 'no_base', 0.0
        if not self.lock.acquire(blocking=False): return False, 'busy', 0.0
        self.abort.clear()
        try:
            x0, y0, _ = self.here()
            dist = math.hypot(x - x0, y - y0)
            if dist > MAX_GOTO: return False, 'too_far', dist
            if dist > 0.03:
                ok, why = self._turn_to(math.atan2(y - y0, x - x0))
                if not ok: return False, why, dist
                ok, why, left = self._drive_to(x, y)
                if not ok: return False, why, left
            ok, why = self._turn_to(yaw)
            x1, y1, _ = self.here()
            return ok, why, math.hypot(x - x1, y - y1)
        finally:
            for _ in range(10): self.pub.publish(self.Twist()); time.sleep(0.02)
            self.lock.release()

    def _turn_to(self, target):
        tw = self.Twist()
        err0 = abs(_wrap(target - self.pose[2]))
        deadline = time.time() + err0 / GOTO_TURN * 2 + 4
        while time.time() < deadline:
            if self.abort.is_set(): return False, 'aborted'
            if time.time() - self.pose[3] > 0.5: return False, 'odom_lost'
            err = _wrap(target - self.pose[2])
            if abs(err) < math.radians(1.0): return True, 'ok'
            w = max(0.08, min(GOTO_TURN, abs(err) * 1.2))                   # chậm dần khi gần đúng hướng
            tw.angular.z = math.copysign(w, err); tw.linear.x = 0.0
            self.pub.publish(tw); time.sleep(0.05)
        return False, 'timeout'

    def _drive_to(self, x, y):
        tw = self.Twist()
        d0 = math.hypot(x - self.pose[0], y - self.pose[1])
        deadline = time.time() + d0 / GOTO_SLOW * 0.6 + d0 / GOTO_SPEED + 5
        while time.time() < deadline:
            if self.abort.is_set(): return False, 'aborted', d0
            px, py, th, t = self.pose
            if time.time() - t > 0.5: return False, 'odom_lost', d0
            dx, dy = x - px, y - py
            d = math.hypot(dx, dy)
            along = dx * math.cos(th) + dy * math.sin(th)                   # quãng còn lại theo hướng đang nhìn
            if d < 0.01 or along < 0.003: return True, 'ok', d               # tới nơi / vừa vượt qua
            free = self.free_space(True)
            if free is not None and free < min(d, 0.25) + 0.12: return False, 'obstacle', d
            v = GOTO_SPEED if along > 0.15 else max(GOTO_SLOW * 0.5, GOTO_SLOW * along / 0.15 + 0.012)
            bearing = _wrap(math.atan2(dy, dx) - th)
            tw.linear.x = v
            tw.angular.z = max(-0.4, min(0.4, 1.5 * bearing)) if d > 0.05 else 0.0   # bám hướng, gần tới thì thôi
            self.pub.publish(tw); time.sleep(0.05)
        return False, 'timeout', math.hypot(x - self.pose[0], y - self.pose[1])

    def _run(self, cmd, on_progress):
        x0, y0, th0, _ = self.pose
        target = abs(cmd.value)
        fwd = cmd.value > 0
        tw = self.Twist()
        if cmd.kind == 'move':
            free = self.free_space(fwd)
            if free is not None and free < target + CLEARANCE:
                return False, 'obstacle', 0.0
            tw.linear.x = LIN_SPEED if fwd else -LIN_SPEED
            deadline = time.time() + target / LIN_SPEED * 1.6 + 1.5
        else:
            tw.angular.z = ANG_SPEED if fwd else -ANG_SPEED
            deadline = time.time() + target / ANG_SPEED * 1.6 + 1.5
        done, prev_th, turned = 0.0, th0, 0.0
        while time.time() < deadline:
            if self.abort.is_set(): return False, 'aborted', done
            x, y, th, t = self.pose
            if time.time() - t > 0.5: return False, 'odom_lost', done
            if cmd.kind == 'move':
                done = math.hypot(x - x0, y - y0)
                free = self.free_space(fwd)
                if free is not None and free < (target - done) + CLEARANCE * 0.6 and free < CLEARANCE + 0.15:
                    return False, 'obstacle', done
            else:
                turned += abs(_wrap(th - prev_th)); prev_th = th; done = turned
            if done >= target - (0.003 if cmd.kind == 'move' else math.radians(1.0)):
                return True, 'ok', done
            if on_progress: on_progress(done)
            self.pub.publish(tw)
            time.sleep(0.05)
        return False, 'timeout', done
