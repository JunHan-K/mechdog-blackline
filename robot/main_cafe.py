# MechDog: 터치 센서 없이 검은 선 따라가기 (black_follow.py 수정본, 2026-12-01)
#
# 터치 센서 대신 머리 초음파 센서를 '손 버튼'으로 사용
# - 출발: 초음파 센서 앞 5~10cm 에 손바닥을 1초 대고 있으면 눈이 하늘색 → 손을 떼면 1초 뒤 출발
# - 자동 출발: AUTO_START_S > 0 이면 전원을 켜고 그 시간(초) 뒤 처음 한 번 자동 출발
# - 걷는 중 정지: 손바닥을 센서 앞 10cm 이내에 1초 대면 완전 정지 (터치 정지 대신)
# - 노란 테이프 정지 후: MARK_RESUME_S > 0 이면 그 시간 뒤 자동으로 다시 출발 (손으로 더 빨리 출발 가능)
# - 선 따라가기, 장애물 정지(25cm), 노란 테이프 정지는 black_follow.py 와 같음
# - 초음파 센서를 못 찾으면 손 버튼을 쓸 수 없으므로 5초 뒤 자동 출발로 동작
# - [2026-12-01 추가] 노트북 리모컨(remote.py): 스페이스바 = 출발/정지, Esc = 정지
#   Wi-Fi: 로봇이 AP_SSID Wi-Fi 를 켬 → 노트북이 접속 → UDP 9100 으로 명령 / USB 선: 같은 명령을 시리얼로
#   명령 한 글자: T = 출발/정지 바꾸기, G = 출발, S = 정지, P = 상태 묻기 → 로봇은 "STATE ..." 로 답함
# - [2026-12-05 추가] 카페 Wi-Fi(STA) 접속. 검사 피드백 (라즈베리파이 → UDP): 소리 + 헤드 LED 항상 함께
#   K = 긍정 (초록, 높은 삐-삐)   X = 부정 (빨강, 낮은 삐—)   I = 대기 (파랑, 짧은 틱)  → 로봇은 "FB K" 처럼 답함
#   부저는 기다리지 않고 울림(playTone wait=False) → 걷는 중에도 걸음이 끊기지 않음
# - [2026-12-05 추가] 검은 네모 = 미션 지점: 검정 띠 두 개가 모두 화면 폭 SQUARE_W 이상 → 정지,
#   상태 "미션 지점 - 검사 중" → 라즈베리파이가 옆면 카메라(분류)로 판정해 K/X 를 보냄
#   → 긍정(K)일 때만 MISSION_RESUME_S 초 뒤 자동 출발 (부정이면 계속 대기), 네모를 빠져나갈 때까지 네모 무시.
#   노란 테이프 정지는 끔.
#
# 실행: python -m mpremote connect COM번호 cp black_follow_notouch.py :main.py  → 리셋
import sys
import time
import select
import socket
import _thread
import network
import Hiwonder_IIC
from HW_MechDog import MechDog

# ---- 노트북 리모컨 ----
WIFI_AP = True              # False = Wi-Fi 안 켬 (USB 선으로만 리모컨)
AP_SSID = "MechDog-FQ"      # 노트북에서 접속할 Wi-Fi 이름
AP_PASSWORD = "CHANGE_ME"   # 로봇 자체 AP 비밀번호 — 배포 전 각자 바꿀 것 (8자 이상)
UDP_PORT = 9100
# [2026-12-05] 카페 Wi-Fi 에 접속 (라즈베리파이·카메라와 같은 네트워크). 실패하면 위 AP 로 대체
WIFI_STA = True
STA_SSID = "cafeYarn_3F_2.4G"
STA_PASSWORD = ""           # 공개 Wi-Fi
STA_TIMEOUT_S = 15
HOSTNAME = "mechdog"

# ---- 터치 대신 쓰는 설정 ----
AUTO_START_S = 0      # 전원 켜고 처음 자동 출발까지(초). 0 = 자동 출발 안 함(손으로만 출발)
HAND_CM = 10          # 손 버튼 거리(cm). 이보다 가까우면 '손을 댄 것'
HAND_COUNT = 10       # 연속 10번(약 1초) 가까워야 손 버튼으로 인정 — 지나가는 물체는 무시
MARK_RESUME_S = 5     # 노란 테이프에서 멈춘 뒤 자동 재출발까지(초). 0 = 손으로만 재출발

# ---- 직진 기본값 ----
STRIDE = 30         # 보폭 (2026-11-24: 70 → 50 → 30)
TRIM = -4           # 직진 회전값 (+ 왼쪽 / - 오른쪽). 2026-12-05: 2호기가 왼쪽으로 휨 → -4

# ---- 테이프 따라가기 (follow_tape.py) ----
CENTER_X = 80
DEADBAND = 4
KP = 0.7
KH = 0.8
START_STRIDE = 30
RAMP_S = 1.5
MAX_ANGLE = 38
TURN_STRIDE = 40
TURN_ERR = 18
FAR_WEIGHT = 7
MIN_WIDTH = 15
LOST_LIMIT = 3
STOP_CM = 25        # 머리 초음파: 이 거리(cm) 안에 장애물이면 정지 (0 = 사용 안 함)
CLEAR_CM = 35       # 장애물이 이보다 멀어지면 다시 출발
STOP_COUNT = 2      # 연속 2번(0.2초) 가까워야 정지
CLEAR_COUNT = 5     # 연속 5번(0.5초) 멀어야 다시 출발
SEARCH_S = 10       # 장애물이 사라진 뒤 서서 테이프를 찾는 시간(초)
LOOP_S = 0.1

# ---- 선 위의 다른 색 표시 → 정지 ----
MARK_COLORS = ()            # [2026-12-05] 노란 테이프 정지 끔 (원래 ("YELLOW",))
MARK_AREA = 200
MARK_COUNT = 2
MARK_CLEAR = 5
MARK_EYES = {"YELLOW": (255, 200, 0)}

START_DELAY_S = 1   # 출발 신호 후 실제 출발까지 대기(초)

# ---- 검은 네모 = 미션 지점 ----
LANE_TIMEOUT_MS = 2500   # 차선 조향 명령(A)이 이 시간 동안 없으면 정지 (1초는 와이파이 끊김에 너무 짧았음)
LINE_STALE_MS = 500      # 라인 카메라 seq 가 이 시간 동안 안 바뀌면 '선 없음'
SQUARE_MIN_S = 3         # 네모에서 출발 후 최소 이 시간은 같은 네모로 다시 멈추지 않음
LINE_MIRROR = -1         # 라인 펌웨어 좌우 방향 (+1 / -1)
SQUARE_EXIT_S = 4        # 네모 위에서 출발할 때 선 없이 곧장 걷는 최대 시간
SQUARE_Q_MS = 500        # 파이의 Q(검은 네모) 가 이 시간 안에 왔으면 네모 위
SQUARE_W = 120          # 검정 띠 폭(px, 화면 160) 이 이 이상이면 '넓은 검정'
SQUARE_COUNT = 2        # 먼 띠·가까운 띠 모두 넓은 상태가 연속 2번 → 네모
SQUARE_CLEAR = 5        # 다시 출발한 뒤 넓지 않은 상태가 연속 5번 → 네모를 빠져나감
MISSION_TIMEOUT_S = 20  # 이 시간 동안 판정이 하나도 없으면 부정 피드백(X)으로 알림 (계속 대기)
MISSION_RESUME_S = 2    # 긍정(K) 피드백 후 자동 출발까지(초)

KNOWN = (0x34, 0x6A, 0x77)   # WonderEcho, IMU, 초음파

mechdog = MechDog()
lock = _thread.allocate_lock()
state = {"stop": None, "mark_ignore": False, "mark": None, "square_ignore": False}

i2c1 = Hiwonder_IIC.IIC(1)
try:
    sonar = Hiwonder_IIC.I2CSonar(i2c1)
except Exception:
    sonar = None


def eyes(r, g, b):
    if sonar:
        try:
            sonar.setRGB(0, r, g, b)
        except Exception:
            pass


# ===================== 노트북 리모컨 (USB 시리얼 + Wi-Fi UDP) =====================
rc = {"poll": None, "sock": None, "peer": None, "state": "준비 중", "dist": 0}


def remote_init():
    try:
        p = select.poll()
        p.register(sys.stdin, select.POLLIN)
        rc["poll"] = p
    except Exception as e:
        print("USB 리모컨 사용 불가:", e)
    if not WIFI_AP and not WIFI_STA:
        return
    if WIFI_STA and sta_init():
        return
    if not WIFI_AP:
        return
    try:
        ap = network.WLAN(network.AP_IF)
        # boot_runtime.py 에서 검증된 순서: essid/password/authmode 설정 → active
        ap.config(essid=AP_SSID, password=AP_PASSWORD, authmode=network.AUTH_WPA_WPA2_PSK)
        ap.active(True)
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("0.0.0.0", UDP_PORT))
        s.setblocking(False)
        rc["sock"] = s
        print("Wi-Fi 리모컨:", AP_SSID, ap.ifconfig()[0], "UDP", UDP_PORT)
    except Exception as e:
        print("Wi-Fi 시작 실패 (USB 리모컨만 사용):", e)


def sta_init():
    """카페 Wi-Fi 접속 + UDP 소켓. 성공하면 True"""
    try:
        try:
            network.hostname(HOSTNAME)
        except Exception:
            pass
        network.WLAN(network.AP_IF).active(False)
        sta = network.WLAN(network.STA_IF)
        sta.active(True)
        try:
            sta.config(pm=sta.PM_NONE)       # 와이파이 절전 끔: 절전이면 명령이 0.2~0.9초씩 늦게 옴 (2026-12-06 측정)
        except Exception as e:
            print("Wi-Fi 절전 끄기 실패:", e)
        if not sta.isconnected():
            sta.connect(STA_SSID, STA_PASSWORD)
            t0 = time.time()
            while not sta.isconnected() and time.time() - t0 < STA_TIMEOUT_S:
                time.sleep(0.25)
        if not sta.isconnected():
            print("카페 Wi-Fi 접속 실패 → AP 로 대체:", STA_SSID)
            sta.active(False)
            return False
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("0.0.0.0", UDP_PORT))
        s.setblocking(False)
        rc["sock"] = s
        print("Wi-Fi 리모컨(STA):", STA_SSID, sta.ifconfig()[0], "UDP", UDP_PORT)
        return True
    except Exception as e:
        print("카페 Wi-Fi 시작 실패:", e)
        return False


def send_state(text=None):
    if text is not None:
        rc["state"] = text
    msg = "STATE %s|%d" % (rc["state"], int(rc["dist"] or 0))   # | 뒤 = 초음파 거리(cm)
    print(msg)
    s, peer = rc["sock"], rc["peer"]
    if s and peer:
        try:
            s.sendto(msg.encode(), peer)
        except Exception:
            pass


# ===================== 검사 피드백: 소리 + 헤드 LED (항상 함께) =====================
try:
    import Hiwonder
    bz = Hiwonder.bz
except Exception:
    bz = None
FEEDBACK = {
    "K": ((0, 255, 0), ((1500, 120), (2000, 160))),   # 긍정: 초록 + 높은 삐-삐
    "X": ((255, 0, 0), ((400, 600),)),               # 부정: 빨강 + 낮은 삐—
    "I": ((0, 0, 255), ((1000, 50),)),               # 대기: 파랑 + 짧은 틱
}
fb = {"queue": [], "next": 0, "verdicts": 0, "last": None}
ARRIVE_MELODY = ((523, 110), (659, 110), (784, 110), (1047, 260))   # 스테이션 도착: 도-미-솔-도
VOICE_OK_ID = 6                                    # WonderEcho 방송 6번 = "working complete" (긍정)
try:
    voice = Hiwonder_IIC.asr_module(i2c1)
except Exception:
    voice = None


def say(n):
    if voice:
        try:
            voice.speak(voice.ASR_ANNOUNCER, n)
        except Exception:
            pass


def melody(tones):
    """논블로킹 멜로디 (fb_tick 이 이어서 재생)"""
    fb["queue"] = list(tones)
    fb["next"] = time.ticks_ms()
    fb_tick()


def fb_tick():
    """예약된 다음 음 재생 (poll_cmd 마다 호출)"""
    if fb["queue"] and time.ticks_diff(time.ticks_ms(), fb["next"]) >= 0:
        f, ms = fb["queue"].pop(0)
        if bz:
            try:
                bz.playTone(f, ms, False)
            except Exception:
                pass
        fb["next"] = time.ticks_add(time.ticks_ms(), ms + 60)


def feedback(c):
    color, tones = FEEDBACK[c]
    if c in ("K", "X"):
        fb["verdicts"] += 1          # 미션 지점에서 판정을 기다리는 루프가 확인
        fb["last"] = c
    eyes(*color)
    if c == "K":
        say(VOICE_OK_ID)             # "working complete"
    melody(tones)
    s, peer = rc["sock"], rc["peer"]
    if s and peer:
        try:
            s.sendto(("FB " + c).encode(), peer)
        except Exception:
            pass
    print("FB", c)


def poll_cmd():
    """노트북 명령 한 글자 (T/G/S), 없으면 None. P(상태 묻기)는 여기서 바로 답함.
    K/X/I(검사 피드백)도 여기서 바로 실행"""
    fb_tick()
    got = []
    p = rc["poll"]
    if p:
        try:
            while p.poll(0):
                got.append(sys.stdin.read(1))
        except Exception:
            pass
    s = rc["sock"]
    if s:
        try:
            while True:
                data, addr = s.recvfrom(16)
                c = data[:1].decode()
                if c == "Q":                 # 파이 검은 네모 신호: 답장 없음, 답장 주소도 안 바꿈
                    rc["sq_at"] = time.ticks_ms()
                    continue
                if c == "A":                 # 차선 조향 A<각도> (노트북/파이 차선 검출): 답장 없음
                    try:
                        rc["steer"] = int(data[1:])
                        rc["steer_at"] = time.ticks_ms()
                    except ValueError:
                        pass
                    continue
                got.append((c, addr))
        except Exception:
            pass
    got = [(c, None) if isinstance(c, str) else c for c in got]
    cmd = None
    for c, addr in got:
        if addr:
            rc["peer"] = addr                # 이 패킷을 보낸 소켓으로 답장 (P→STATE, K→FB K)
        if c == "P":
            send_state()
        elif c in FEEDBACK:
            feedback(c)
        elif c == "Q":
            rc["sq_at"] = time.ticks_ms()   # 파이: 바닥 카메라에 검은 네모
        elif c in ("T", "G", "S"):
            cmd = c
    return cmd


def drive(stride, angle):
    """정지 요청이 없을 때만 move. 정지 요청이 있으면 False"""
    with lock:
        if state["stop"]:
            return False
        mechdog.move(stride, angle)
        return True


# ===================== 카메라 =====================
class LineCam:
    """[2026-12-05] 우리 라인 펌웨어(firmware/mechdog_cam): 레지스터 0xB0 → 8바이트
    [0]0x4C [1]seq [2]found [3]strips [4]x_near [5]x_far [6]err (int8 -100..100 = 왼쪽..오른쪽)"""
    def __init__(self, bus):
        self.bus = bus


def s8(v):
    return v - 256 if v > 127 else v


def find_line_cam():
    bus = Hiwonder_IIC.IIC(2)
    for _ in range(3):
        try:
            d = bus.readfrom_mem(0x53, 0xB0, 8)
            if d and d[0] == 0x4C:
                print("카메라: 라인 펌웨어 (0xB0)")
                return LineCam(bus)
        except Exception:
            pass
        time.sleep(0.05)
    return None


def find_camera():
    lc = find_line_cam()
    if lc:
        return lc
    for n in (2, 1):
        bus = Hiwonder_IIC.IIC(n)
        if not [a for a in bus.scan() if a not in KNOWN]:
            continue
        c = Hiwonder_IIC.ESP32S3Cam(bus)
        try:
            c.line_follow(c.BLACK)
            print("카메라: IIC(%d)" % n)
            return c
        except Exception:
            pass
    return None


def read_cm():
    """초음파 거리(cm). 못 읽거나 400cm 이상이면 0"""
    if not sonar:
        return 0
    try:
        d = sonar.getDistance()
        return d if 0 < d < 400 else 0
    except Exception:
        return 0


def distance_cm():
    return read_cm() if STOP_CM else 0


def band_x(c, o):
    if c[o] == 255 or c[o + 3] - c[o + 1] < MIN_WIDTH:
        return None
    return c[o + 5]


def band_wide(c, o):
    return c[o] != 255 and c[o + 3] - c[o + 1] >= SQUARE_W


def is_square(c):
    if time.ticks_diff(time.ticks_ms(), rc.get("sq_at", -100000)) < SQUARE_Q_MS:
        return True                       # 파이가 바닥 영상에서 검은 네모를 봄 (Q)
    if isinstance(cam, LineCam):
        return False
    return bool(c) and band_wide(c, 0) and band_wide(c, 7)


hist = []
tilt = [0]
raw = {"B": None, "Y": None}   # 카메라가 마지막으로 보낸 값 (PC 화면 도구 camera_view.py 용)


def report(d):
    """PC 화면 도구용 한 줄: DATA <검정 14개> <노랑 14개> <거리>"""
    rc["dist"] = d
    b, y = raw["B"], raw["Y"]
    print("DATA", "B" if b else "-", ",".join(map(str, list(b[:14]))) if b else "",
          "Y" if y else "-", ",".join(map(str, list(y[:14]))) if y else "", d)


def read_color(color):
    """카메라는 한 번 늦게 응답함 → 두 번 읽고 두 번째 값 사용"""
    if isinstance(cam, LineCam):
        return None
    try:
        cam.line_follow(color)
        c = cam.line_follow(color)
    except Exception:
        return None
    return c if c and len(c) >= 14 else None


def band_area(c, o):
    if c[o] == 255:
        return 0
    w, h = c[o + 3] - c[o + 1], c[o + 4] - c[o + 2]
    return w * h if w > 0 and h > 0 else 0


def mark_color():
    best, best_a = None, 0
    for name in MARK_COLORS:
        c = read_color(getattr(cam, name))
        if name == "YELLOW":
            raw["Y"] = c
        a = (band_area(c, 0) + band_area(c, 7)) if c else 0
        if a >= MARK_AREA and a > best_a:
            best, best_a = name, a
    return best, best_a


def line_x():
    """라인 펌웨어: near/far 를 160px 화면 좌표로 바꿔 기존 조향에 그대로 사용"""
    try:
        d = cam.bus.readfrom_mem(0x53, 0xB0, 8)
    except Exception:
        hist.clear()
        return None
    raw["B"] = list(d) if d else None
    if not d or d[0] != 0x4C:
        hist.clear()
        return None
    now = time.ticks_ms()
    if d[1] != rc.get("seq"):
        rc["seq"], rc["seq_at"] = d[1], now
    elif time.ticks_diff(now, rc.get("seq_at", now)) > LINE_STALE_MS:
        hist.clear()                         # 카메라가 멈춤: 같은 결과를 계속 따라가지 않음
        return None
    if not d[2]:
        hist.clear()
        return None
    # LINE_MIRROR: 2호기 바닥 카메라는 좌우가 반대 (2026-12-05 주행 로그: 선이 오른쪽인데 -회전 → 더 오른쪽)
    near = CENTER_X + LINE_MIRROR * s8(d[4]) * 80 // 100
    far = CENTER_X + LINE_MIRROR * s8(d[5]) * 80 // 100
    if d[3] >= 4:
        x = (FAR_WEIGHT * far + (10 - FAR_WEIGHT) * near) // 10
        tilt[0] = far - near
    else:
        x = near
        tilt[0] = 0
    hist.append(x)
    if len(hist) > 3:
        hist.pop(0)
    return sorted(hist)[len(hist) // 2]


def tape_x():
    if isinstance(cam, LineCam):
        return line_x()
    c = read_color(cam.BLACK)
    raw["B"] = c
    if c is None:
        return None
    far, near = band_x(c, 0), band_x(c, 7)
    if far is not None and near is not None:
        x = (FAR_WEIGHT * far + (10 - FAR_WEIGHT) * near) // 10
        tilt[0] = far - near
    else:
        x = far if far is not None else near
        tilt[0] = 0
    if x is None:
        hist.clear()
        return None
    hist.append(x)
    if len(hist) > 3:
        hist.pop(0)
    return sorted(hist)[len(hist) // 2]


def steer(x, base_stride):
    err = CENTER_X - x
    angle = TRIM - tilt[0] * KH
    if abs(err) > DEADBAND:
        angle += (err - DEADBAND if err > 0 else err + DEADBAND) * KP
    angle = int(round(max(-MAX_ANGLE, min(MAX_ANGLE, angle))))
    stride = base_stride if abs(err) <= TURN_ERR else min(base_stride, TURN_STRIDE)
    return stride, angle


def wait_s(sec):
    t = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t) < sec * 1000:
        if state["stop"]:
            return False
        time.sleep(0.02)
    return True


# ===================== 손 버튼 (터치 대신) =====================
def wait_for_start(timeout_s, why=None):
    """노트북 명령이면 '노트북', 손을 1초 대고 있다가 떼면 '손', timeout_s 초가 지나면 '자동'.
    timeout_s 가 None 이면 자동 출발 없음"""
    t = time.ticks_ms()
    held = 0
    armed = False
    head = (why + " - ") if why else "대기 - "
    send_state(head + ("%d초 뒤 자동 출발 (스페이스바로 바로 출발)" % timeout_s if timeout_s
                       else "스페이스바로 출발"))
    while True:
        c = poll_cmd()
        if c in ("T", "G"):
            return "노트북"
        d = read_cm()
        if isinstance(cam, LineCam):        # 서 있는 동안에도 PC 화면에 카메라 결과 보내기
            line_x()
        else:
            raw["B"] = read_color(cam.BLACK)
        raw["Y"] = read_color(cam.YELLOW) if MARK_COLORS else None
        report(d)
        if 0 < d < HAND_CM:
            held += 1
            if held >= HAND_COUNT and not armed:
                armed = True
                eyes(0, 255, 255)
                print("손 인식 - 손을 떼면 출발합니다")
        else:
            held = 0
            if armed:
                return "손"
        if (timeout_s is not None and not armed
                and time.ticks_diff(time.ticks_ms(), t) >= timeout_s * 1000):
            return "자동"
        time.sleep(LOOP_S)


# ===================== 따라가기 1회 =====================
def follow():
    """정지 사유 문자열을 돌려줌"""
    hist.clear()
    eyes(0, 255, 255)
    print("%d초 후 출발" % START_DELAY_S)
    if not wait_s(START_DELAY_S):
        return state["stop"]

    exit_until = None
    t_go = time.ticks_ms()
    if state["square_ignore"]:
        # 검은 네모 위에서 출발: 선이 안 보여도 SQUARE_EXIT_S 초 동안 곧장 걸어 나감
        exit_until = time.ticks_add(time.ticks_ms(), SQUARE_EXIT_S * 1000)
    elif tape_x() is None:
        time.sleep(0.3)
        if tape_x() is None:
            return "테이프가 보이지 않음"

    lost = 0
    last = None
    t0 = time.ticks_ms()
    blocked = False
    near = clear = 0
    hand_n = 0
    search_until = None
    mark_n = 0
    sq_n = 0
    send_state("걷는 중")
    while True:
        if state["stop"]:
            return state["stop"]

        # ---- 노트북 정지 (스페이스바 / Esc) ----
        if poll_cmd() in ("T", "S"):
            drive(0, 0)
            return "노트북 정지"

        d = distance_cm()
        report(d)

        # ---- 손 정지 (터치 정지 대신): 10cm 이내에 1초 ----
        hand_n = hand_n + 1 if 0 < d < HAND_CM else 0
        if hand_n >= HAND_COUNT:
            drive(0, 0)
            return "손 정지"

        # ---- 머리 초음파 장애물 정지 ----
        near = near + 1 if 0 < d < STOP_CM else 0
        clear = 0 if 0 < d < CLEAR_CM else clear + 1
        if not blocked and near >= STOP_COUNT:
            blocked = True
            drive(0, 0)
            last = None
            eyes(255, 0, 0)
            print("장애물 %dcm - 정지" % d)
            send_state("장애물 때문에 멈춤 (치우면 다시 출발)")
        elif blocked and clear >= CLEAR_COUNT:
            blocked = False
            search_until = time.ticks_add(time.ticks_ms(), SEARCH_S * 1000)
            print("장애물 사라짐 - 테이프 찾는 중")
            send_state("걷는 중")
        if blocked:
            wait_s(LOOP_S)
            continue

        # ---- 선 위 다른 색 표시 → 정지 ----
        mc, ma = mark_color()
        if state["mark_ignore"]:
            mark_n = 0 if mc else mark_n + 1
            if mark_n >= MARK_CLEAR:
                state["mark_ignore"] = False
                mark_n = 0
                print("색 표시 지나감 - 다음 색 표시에서 멈춤")
        else:
            mark_n = mark_n + 1 if mc else 0
            if mark_n >= MARK_COUNT:
                drive(0, 0)
                state["mark_ignore"] = True
                state["mark"] = mc
                return "색 표시 노랑 (넓이 %d)" % ma

        x = tape_x()

        # ---- 검은 네모 = 미션 지점 → 정지 ----
        sq = is_square(raw["B"])
        if state["square_ignore"]:
            sq_n = 0 if (sq or x is None) else sq_n + 1
            if sq_n >= SQUARE_CLEAR and time.ticks_diff(time.ticks_ms(), t_go) >= SQUARE_MIN_S * 1000:
                state["square_ignore"] = False
                sq_n = 0
                print("검은 네모 지나감 - 다음 네모에서 멈춤")
        else:
            sq_n = sq_n + 1 if sq else 0
            if sq_n >= SQUARE_COUNT:
                drive(0, 0)
                state["square_ignore"] = True
                return "미션 지점"

        if x is None and exit_until is not None and time.ticks_diff(exit_until, time.ticks_ms()) > 0:
            if last != (START_STRIDE, TRIM):
                if not drive(START_STRIDE, TRIM):
                    return state["stop"]
                last = (START_STRIDE, TRIM)
            eyes(0, 255, 255)
            wait_s(LOOP_S)
            continue
        if x is not None:
            exit_until = None
        if x is None:
            if search_until is None:
                lost += 1
                print("테이프 안 보임 %d/%d" % (lost, LOST_LIMIT))
                if lost < LOST_LIMIT:
                    wait_s(LOOP_S)
                    continue
                # [2026-12-01] 바로 '테이프 끝'으로 끝내지 않음: 초음파가 못 잡는 낮은 물건이
                # 카메라를 가려도 멈춰서 기다리다가, 치워서 선이 다시 보이면 이어서 걸음.
                # SEARCH_S 초 동안 계속 안 보일 때만 '테이프 끝'
                search_until = time.ticks_add(time.ticks_ms(), SEARCH_S * 1000)
                print("선 안 보임 (앞 %scm) - 서서 %d초 동안 찾는 중" % (d or "-", SEARCH_S))
                send_state("선이 안 보여서 멈춤 - 앞을 치우면 다시 출발")
            if last:
                drive(0, 0)
                last = None
            eyes(255, 120, 0)
            if time.ticks_diff(time.ticks_ms(), search_until) >= 0:
                return "테이프 끝"
            wait_s(LOOP_S)
            continue

        if search_until is not None:
            search_until = None
            t0 = time.ticks_ms()
            print("테이프 찾음 - 다시 따라가기")
            send_state("걷는 중")
        lost = 0
        t = time.ticks_diff(time.ticks_ms(), t0) / 1000
        base = STRIDE if t >= RAMP_S else int(START_STRIDE + (STRIDE - START_STRIDE) * t / RAMP_S)
        cmd = steer(x, base)
        if cmd != last:
            if not drive(cmd[0], cmd[1]):
                return state["stop"]
            last = cmd
        eyes(0, 255, 0)
        print("x=%3d 기울기=%+d 보폭=%3d 회전=%+d 거리=%s 색=%s" % (x, tilt[0], cmd[0], cmd[1], d or "-",
                                                             "%s %d" % (mc, ma) if mc else "-"))
        wait_s(LOOP_S)


# ===================== 차선 주행 (2026-12-06): 조향은 노트북/파이가 A<각도>로 보냄 =====================
def lane_fresh():
    return time.ticks_diff(time.ticks_ms(), rc.get("steer_at", -100000)) < LANE_TIMEOUT_MS


def lane_walk():
    """양옆 검은 선 사이 직진. 정지 사유 문자열을 돌려줌"""
    eyes(0, 255, 255)
    if not wait_s(START_DELAY_S):
        return state["stop"]
    send_state("차선 주행 중")
    last = None
    t0 = time.ticks_ms()
    hand_n = near = clear = 0
    blocked = False
    while True:
        if state["stop"]:
            return state["stop"]
        if poll_cmd() in ("T", "S"):
            drive(0, 0)
            return "노트북 정지"
        d = distance_cm()
        rc["dist"] = d
        hand_n = hand_n + 1 if 0 < d < HAND_CM else 0
        if hand_n >= HAND_COUNT:
            drive(0, 0)
            return "손 정지"
        near = near + 1 if 0 < d < STOP_CM else 0
        clear = 0 if 0 < d < CLEAR_CM else clear + 1
        if not blocked and near >= STOP_COUNT:
            blocked = True
            drive(0, 0)
            last = None
            eyes(255, 0, 0)
            send_state("장애물 때문에 멈춤 (치우면 다시 출발)")
        elif blocked and clear >= CLEAR_COUNT:
            blocked = False
            send_state("차선 주행 중")
        if blocked:
            wait_s(LOOP_S)
            continue
        if not lane_fresh():
            drive(0, 0)
            return "차선 명령 끊김"
        t = time.ticks_diff(time.ticks_ms(), t0) / 1000
        base = STRIDE if t >= RAMP_S else int(START_STRIDE + (STRIDE - START_STRIDE) * t / RAMP_S)
        angle = int(max(-MAX_ANGLE, min(MAX_ANGLE, rc["steer"] + TRIM)))
        cmd = (base, angle)
        if cmd != last:
            if not drive(cmd[0], cmd[1]):
                return state["stop"]
            last = cmd
        eyes(0, 255, 0)
        wait_s(LOOP_S)


# ===================== 미션 지점: 판정 기다리기 =====================
def mission_wait():
    """긍정(K) 판정이 나올 때까지 기다림. 'continue' = 긍정 → 자동 출발 / 그 외 = 정지 사유 (대기로)
    부정(X)이면 계속 기다림 (물건을 바로 놓으면 파이가 K 를 보냄). 판정이 MISSION_TIMEOUT_S 동안
    하나도 없으면 부정 피드백으로 알리고 계속 기다림."""
    eyes(255, 255, 255)                       # 흰색 = 검사 중
    melody(ARRIVE_MELODY)                     # 도착 멜로디 (poll_cmd 가 이어서 재생)
    send_state("미션 지점 - 검사 중")
    seen = fb["verdicts"]
    t = time.ticks_ms()
    hand_n = 0
    while True:
        c = poll_cmd()
        if c in ("T", "S"):
            return "노트북 정지"
        d = read_cm()
        rc["dist"] = d
        hand_n = hand_n + 1 if 0 < d < HAND_CM else 0
        if hand_n >= HAND_COUNT:              # 1초 동안 손 (물건 놓을 때 순간 값은 무시)
            return "손 정지"
        if fb["verdicts"] != seen:
            seen = fb["verdicts"]
            t = time.ticks_ms()
            if fb["last"] == "K":
                break
            print("미션 부정 판정 - 바르게 놓일 때까지 대기")
            send_state("미션 지점 - 불량, 다시 검사 중")
        elif time.ticks_diff(time.ticks_ms(), t) >= MISSION_TIMEOUT_S * 1000:
            print("미션 판정 없음 (%d초) - 부정 피드백, 계속 대기" % MISSION_TIMEOUT_S)
            feedback("X")
            seen = fb["verdicts"]
            t = time.ticks_ms()
            send_state("미션 지점 - 판정 없음, 다시 검사 중")
        time.sleep(LOOP_S)
    print("미션 통과")
    send_state("미션 통과 - %d초 뒤 출발" % MISSION_RESUME_S)
    t = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t) < MISSION_RESUME_S * 1000:
        if poll_cmd() in ("T", "S"):          # poll_cmd 가 두 번째 음도 울림
            return "노트북 정지"
        time.sleep(0.05)
    return "continue"


# ===================== 시작 =====================
mechdog.set_default_pose()
eyes(0, 0, 255)
remote_init()

cam = None
while cam is None:
    cam = find_camera()
    if cam is None:
        print("카메라를 찾지 못했습니다. 3초 후 다시 찾습니다.")
        send_state("카메라를 못 찾음 - 카메라 선 확인")
        poll_cmd()
        eyes(255, 120, 0)
        time.sleep(3)

# 노트북 리모컨이 있으므로 초음파가 없어도 자동 출발은 하지 않음 (노트북으로만 출발)
next_auto = AUTO_START_S if AUTO_START_S > 0 else None
why = None

eyes(0, 0, 255)
print("준비 완료 - 노트북 스페이스바 또는 손바닥(센서 앞 10cm, 1초)으로 출발")

go_now = False
while True:
    how = "미션 후 자동" if go_now else wait_for_start(next_auto, why)
    go_now = False
    print("출발 신호:", how)
    with lock:
        state["stop"] = None
    reason = lane_walk() if lane_fresh() else follow()   # 차선 조향이 들어오고 있으면 차선 주행
    with lock:
        mechdog.move(0, 0)
        state["stop"] = None
    print("정지:", reason)

    if reason == "미션 지점":
        r = mission_wait()
        if r == "continue":
            go_now = True
            continue
        reason = r
        state["square_ignore"] = True         # 네모 위에서 다시 출발해도 바로 멈추지 않게

    is_mark = bool(reason) and reason.startswith("색 표시")
    if is_mark:
        eyes(*MARK_EYES[state["mark"]])   # 눈 = 본 색
    elif reason in ("테이프 끝", "테이프가 보이지 않음"):
        eyes(255, 120, 0)                # 주황 = 테이프 문제
    else:
        eyes(255, 0, 0)                  # 빨강 = 손 정지 등
    time.sleep(0.5)
    mechdog.set_default_pose()
    time.sleep(1)

    # 다음 출발 방법 정하기
    why = "노란 표시에서 멈춤" if is_mark else "멈춤: %s" % reason
    if is_mark and MARK_RESUME_S > 0:
        next_auto = MARK_RESUME_S        # 노란 테이프: 잠시 서 있다가 자동 재출발
    else:
        next_auto = None                 # 그 외: 손 버튼으로만 재출발

    if is_mark:
        print("대기 - %s" % ("%d초 뒤 자동 출발" % next_auto if next_auto else "손 버튼으로 출발"))
    else:
        eyes(0, 0, 255)
        print("대기 - 손바닥을 센서 앞에 1초 대고 떼면 다시 출발")

