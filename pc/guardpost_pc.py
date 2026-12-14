"""
위병소 근무 시뮬레이터 - PC 상황실 프로그램 (Python + tkinter + pyserial)

UNO 와 UART 9600bps 8N1 로 통신한다.
  패킷 : $<종류>[,필드...]*<체크섬>\\n   체크섬 = '$' 와 '*' 사이 바이트 XOR (16진 2자리)

하는 일 (정리 문서 7장)
  - CCTV 그림 : 초음파 거리대로 차가 위병소로 다가오고, 가까워지면 번호판이 읽힌다
  - 부대 차량 목록 (책) : 번호판을 대조해 부대 / 장성 / 방문 / 거동수상 차량을 판단
  - CCTV 화면 : 차량 번호판, 근무 상태, 거리, 현재 무전 채널, 온열지수 그래프, HP, 점수
  - 근무 시작 : 오늘의 채널표 무작위 생성 -> CHTBL, 장성 방문 명단 -> GEN, START
  - 방문 차량 승인 / 거부 (VISIT), 탐조등 원격 제어 (LIGHT)
  - 교관 모드 : 차량 종류를 골라 불러오기 (SPAWN), 가상 온습도 (SIM), 진급 시연
  - 호봉제 : 감점 없이 처리할 때마다 1호봉, 호봉을 다 채우면 진급 (이병 3 / 일병 6 / 상병 6 / 병장 3), 끝나면 전역
  - 근무일지 자동 기록 (logs 폴더), 사격 경위 보고서, 근무 종료 결과
  - 통신 : 2초마다 PING, 명령 후 1초 안에 OK/ERR 이 없으면 최대 3번 재전송, 받은 패킷 체크섬 검사

실행 : py -m pip install pyserial   (처음 한 번)
       py guardpost_pc.py
"""

import os
import queue
import random
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import font as tkfont, messagebox, ttk

try:
    import serial
    import serial.tools.list_ports
except ImportError:  # pyserial 이 없으면 안내만 하고 끝낸다
    serial = None

BAUD = 9600
PING_SEC = 2.0     # 연결 확인 간격
REPLY_SEC = 1.0    # 명령 응답 기다리는 시간
RETRY_MAX = 3      # 응답이 없을 때 다시 보내는 횟수
HEAT_POINTS = 120  # 열지수 그래프 점 개수 (0.5초 x 120 = 1분)

DEPTS = ["CMD", "MP", "MED", "DUTY"]
DEPT_KO = {"CMD": "상황실", "MP": "군사경찰", "MED": "의무대", "DUTY": "당직사령", "NONE": "없음"}
CAR_KO = {"G": "장성 차량", "U": "부대 차량", "V": "방문 차량", "S": "거동수상 차량", "F": "장성 사칭 차량"}
STATE_KO = {"STOP": "근무 전", "IDLE": "차량 대기", "APPR": "차량 접근", "HOLD": "정지선 대기",
            "PASS": "처리 완료", "PAUSE": "근무 중지", "LINK": "통신 두절", "OVER": "근무 종료"}
HEAT_KO = ["정상", "주의", "경고", "위험"]
JUDGE_KO = {"OK": "정상 처리", "LATE": "지연", "BLOCKGEN": "장성 차단",
            "NOREPORT": "보고 누락", "BADCH": "틀린 채널", "BREACH": "돌파 · 수상 차량 통과",
            "FAKE": "사칭 차량 통과", "EARLYFIRE": "절차 위반 사격", "OVERKILL": "과잉 대응",
            "CHECKSKIP": "검문 생략", "FRIENDLY": "아군 사격",
            "NEEDLESS": "불필요한 수하 · 검문", "NOCHECKGEN": "장성 차량 검문 생략",
            "SLEEP": "선임 수면 중 차량 통과"}
# HP 가 다 닳았을 때 화면에 띄울 사유
JUDGE_REASON = {"LATE": "차량 처리 지연", "BLOCKGEN": "장성 차량을 막아 세움",
                "NOREPORT": "상황 보고 누락",
                "BADCH": "엉뚱한 무전 채널로 보고", "BREACH": "거동수상 차량 통과 · 정지선 돌파 허용",
                "FAKE": "장성 사칭 차량을 통과시킴", "EARLYFIRE": "수하 절차 없이 사격",
                "OVERKILL": "정지에 응한 차량에 사격 (과잉 대응)", "CHECKSKIP": "검문 생략",
                "FRIENDLY": "아군 차량에 사격", "NEEDLESS": "부대 차량을 수하 · 검문함",
                "NOCHECKGEN": "장성 차량을 검문 없이 통과시킴",
                "SLEEP": "선임이 자는 동안 차량을 들여보냄"}
# 교관 모드 차량 메뉴 : (버튼 이름, SPAWN 종류, 번호판 지정)
#   번호판 지정 : unit 부대 차량 / staff 간부 출퇴근 / civil 민간(미등록) / forged 위조 군 번호판 / None 자동
SPAWN_MENU = [("장성 차량", "G", None), ("장성 사칭 차량", "F", None),
              ("부대 차량", "U", "unit"), ("간부 출퇴근 차량", "U", "staff"),
              ("방문 차량", "V", None), ("미확인 돌진 차량", "SR", None),
              ("미등록 (민간 번호판)", "SC", "civil"), ("미등록 (위조 군번호판)", "SC", "forged")]

# 호봉제 : (계급, 최대 호봉). 차량을 감점 없이 처리할 때마다 1호봉씩 오르고, 다 채우면 진급, 병장 다음은 전역
RANKS = [("이병", 3), ("일병", 6), ("상병", 6), ("병장", 3)]

# 중대한 행위 (부당한 사격) : '영창' 대신 '국군교도소'
GRAVE_JUDGES = {"FRIENDLY", "EARLYFIRE", "OVERKILL"}
ERR_KO = {"1": "체크섬", "2": "없는 명령", "3": "인자 오류", "4": "지금 상태에서 불가", "5": "패킷 너무 김"}

# ── 번호판 · 부대 차량 목록 ─────────────────────────────
# UNO 는 차량 종류만 알려 준다 ($EVT,CAR,<id>,<종류>,<별>).
# 번호판은 PC 가 종류에 맞게 만들어 붙이고, 화면에는 종류를 숨긴 채 번호판만 보여 준다.
# 근무자는 번호판을 '부대 차량 목록' 책과 대조해서 누구인지 판단한다.
#   부대 차량 (U)   : 우리 부대 군 번호판 (3014  08) 또는 간부 출퇴근 차량 (민간 번호판), 둘 다 책에 있음
#   장성 차량 (G)   : 별판. 별 개수가 오늘 장성 방문 명단에 있음
#   장성 사칭 (F)   : 별판. 별 개수가 명단에 없음
#   방문 차량 (V)   : 민간 번호판, 책의 오늘 방문 예정 차량에 있음
#   거동수상 (S)    : 목록에 없는 군 번호판(위조) 또는 민간 번호판
PLATE_HANGUL = "가나다라마거너더러머버서어저고노도로모보소오조구누두루무부수우주"
UNIT_CODE = 3014  # 우리 부대 번호 : 군 번호판 앞 4자리
UNIT_MODELS = ["K-311A 1¼톤 트럭", "K-511 2½톤 트럭", "레토나 지휘차량", "구급차", "25인승 버스"]
UNIT_CAR_COUNT = 5     # 부대 차량 대수 (차종마다 1대)
STAFF_MODELS = ["승용차", "SUV", "경차", "소형 SUV", "승합차"]
STAFF_RANKS = ["대위", "중위", "상사", "중사", "하사", "원사", "소령"]
STAFF_SURNAMES = "김이박최정강조윤장임한오서신권황"
STAFF_CAR_COUNT = 5    # 간부 출퇴근 차량 대수
VISIT_MODELS = ["승용차", "SUV", "1톤 트럭", "승합차", "택배 탑차"]
VISIT_PURPOSE = ["면회", "급식 납품", "시설 공사", "택배", "PX 납품", "정수기 점검"]
VISIT_COUNT = 5
CIVIL_COLORS = ["#d8d8d8", "#f4f4f4", "#3060a0", "#a03030", "#404040", "#c09040"]

# CCTV 그림 : 초음파 거리(cm) -> 화면 위치
STOP_CM = 8       # 정지선 (펌웨어 WINCH_STOP_CM)
FAR_CM = 50       # 화면 왼쪽 끝에 해당하는 거리
READ_CM = 30      # 이 거리보다 가까워야 번호판이 읽힌다
CAR_MAX_SPEED = 20  # 그림 속 차가 움직이는 최대 속도 (cm/s). 이보다 빠른 변화는 튀는 값으로 본다

# 신호등 : $STAT 의 light_mode (펌웨어 traffic_light.h)
#   (빨강, 노랑, 초록 켜짐, 점멸 간격 ms 또는 0, 화면 글)
LIGHT_INFO = {0: (0, 0, 0, 0, "꺼짐"), 1: (1, 0, 0, 0, "빨강 : 정지"),
              2: (0, 1, 0, 0, "노랑 : 시동 끄기 · 하차"), 3: (0, 0, 1, 0, "초록 : 통과 허가"),
              4: (1, 0, 0, 100, "빨강 빠른 점멸 : 비상"), 5: (1, 1, 1, 500, "전체 점멸 : 통신 두절")}

# 무전기 주파수
#   채널(1 ~ 8) 하나가 1 MHz 폭을 차지한다. 예) 군사경찰 30.00 ~ 31.00
#   채널마다 시작 주파수를 근무 시작 때 무작위로 정한다 (30 ~ 86 MHz, 다이얼 방향으로 커지게 정렬)
#   -> 근무자는 CEOI 책에서 부서의 주파수 범위를 찾고, 다이얼을 돌려 액정 숫자를 그 범위에 맞춘다
#   채널 안에서는 다이얼 값(ADC 128 칸)을 0.00 ~ 0.99 MHz 로 바꿔 연속으로 보여 준다
CH_COUNT = 8
CH_ADC_WIDTH = 128  # 펌웨어 dial.cpp 의 CH_WIDTH
# CEOI 에 같이 적을 다른 통신망 (근무 부서가 안 쓰는 채널을 채운다 -> 틀린 채널로 보고하면 감점)
OTHER_NETS = ["대대 지휘망", "인접부대 협조망", "화력지원망", "비상 예비망"]
CALL_SIGNS = ["독수리", "백호", "청룡", "천둥", "번개", "송골매", "두루미", "표범", "흑곰", "은하", "북두", "태백"]


def make_bands():
    """채널 1 ~ 8 의 시작 주파수 (MHz, 정수). 서로 겹치지 않고 채널 순서대로 커진다"""
    return sorted(random.sample(range(30, 87), CH_COUNT))


def unit_plate(code, num):
    """부대 차량 번호판 : 부대 번호 4자리와 호차 2자리를 띄워 쓴다  예) 3014    08"""
    return f"{code}    {num:02d}"


def civil_plate():
    """민간 번호판 예) 123가 4567"""
    return f"{random.randint(10, 399)}{random.choice(PLATE_HANGUL)} {random.randint(1000, 9999)}"


def make_unit_cars():
    """부대 차량 : 우리 부대 번호 + 서로 다른 호차. 프로그램을 켤 때 한 번 만든다"""
    nums = sorted(random.sample(range(1, 30), UNIT_CAR_COUNT))
    models = random.sample(UNIT_MODELS, UNIT_CAR_COUNT)
    return [(unit_plate(UNIT_CODE, n), m, f"{n}호차") for n, m in zip(nums, models)]


def make_staff_cars(used):
    """간부 출퇴근 차량 : 민간 번호판 + 소유 간부 (이름은 성만, 나머지는 ○○)"""
    cars = []
    while len(cars) < STAFF_CAR_COUNT:
        p = civil_plate()
        if p not in used:
            used.add(p)
            owner = f"{random.choice(STAFF_RANKS)} {random.choice(STAFF_SURNAMES)}○○"
            cars.append((p, random.choice(STAFF_MODELS), owner))
    return cars


def make_visitors(used):
    """오늘 방문 예정 차량 : 근무 시작마다 새로 만든다"""
    cars = []
    while len(cars) < VISIT_COUNT:
        p = civil_plate()
        if p not in used:
            used.add(p)
            cars.append((p, random.choice(VISIT_MODELS), random.choice(VISIT_PURPOSE)))
    return cars


def draw_plate(c, x, y, plate, style, size=14):
    """캔버스 c 의 (x, y) 를 가운데로 번호판 그리기
       style : 'star' 별판(빨강), 'mil' 군 번호판(짙은 녹색), 'civil' 민간(흰색)"""
    bg, fg = {"star": ("#b00000", "#ffd700"), "mil": ("#2f4f2f", "#ffffff"),
              "civil": ("#ffffff", "#000000")}[style]
    f = tkfont.Font(family="맑은 고딕", size=size, weight="bold")
    w = f.measure(plate) + 12          # 실제 글자 폭에 맞춘 판 크기
    h = f.metrics("linespace") + 4
    c.create_rectangle(x - w / 2, y - h / 2, x + w / 2, y + h / 2, fill=bg, outline="#000", width=2)
    c.create_text(x, y, text=plate, fill=fg, font=f)


# ── 프로토콜 ───────────────────────────────────────────
def checksum(body: str) -> str:
    """'$' 와 '*' 사이 모든 바이트 XOR -> 대문자 16진 2자리"""
    cs = 0
    for b in body.encode("ascii"):
        cs ^= b
    return f"{cs:02X}"


def make_packet(body: str) -> bytes:
    return f"${body}*{checksum(body)}\n".encode("ascii")


def parse_packet(line: str):
    """'$...*XX' 한 줄 -> 필드 리스트. 체크섬이 틀리면 None"""
    if not line.startswith("$") or "*" not in line:
        return None
    body, _, cs = line[1:].partition("*")
    if len(cs) != 2 or cs.upper() != checksum(body):
        return None
    return body.split(",")


class Link:
    """시리얼 포트 + 받는 스레드 + 재전송"""

    def __init__(self, on_packet, on_bad, on_text):
        self.ser = None
        self.rx_queue = queue.Queue()
        self.on_packet = on_packet  # 정상 패킷 (필드 리스트)
        self.on_bad = on_bad        # 체크섬 오류
        self.on_text = on_text      # '$' 가 없는 디버그 줄
        self.pending = []           # [명령 이름, 패킷, 보낸 시각, 보낸 횟수]
        self.alive = False

    def open(self, port):
        self.ser = serial.Serial(port, BAUD, timeout=0.1)
        self.alive = True
        threading.Thread(target=self._reader, daemon=True).start()

    def close(self):
        self.alive = False
        if self.ser:
            self.ser.close()
            self.ser = None
        self.pending.clear()

    def _reader(self):
        buf = b""
        while self.alive:
            try:
                data = self.ser.read(64)
            except Exception:
                self.rx_queue.put(("closed", None))
                return
            if not data:
                continue
            buf += data
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                self.rx_queue.put(("line", raw.decode("utf-8", "replace").strip("\r")))

    def send(self, body, track=True):
        """명령 보내기. track 이면 OK/ERR 을 기다리며 재전송"""
        if not self.ser:
            return False
        pkt = make_packet(body)
        self.ser.write(pkt)
        if track:
            name = body.split(",")[0]
            self.pending.append([name, pkt, time.time(), 1])
        return True

    def ack(self, name):
        """OK/ERR 을 받으면 같은 이름의 가장 오래된 대기 명령을 지운다"""
        for p in self.pending:
            if p[0] == name:
                self.pending.remove(p)
                return

    def poll(self):
        """받은 줄 처리 + 재전송. 실패한 명령 이름 목록을 돌려준다"""
        while not self.rx_queue.empty():
            kind, line = self.rx_queue.get()
            if kind == "closed":
                self.close()
                self.on_text("[PC] 포트가 닫혔습니다")
                continue
            if "$" not in line:
                if line:
                    self.on_text(line)
                continue
            line = line[line.index("$"):]  # '$' 앞의 글자는 버린다
            fields = parse_packet(line)
            if fields is None:
                self.on_bad(line)
            else:
                self.on_packet(fields)

        failed = []
        now = time.time()
        for p in list(self.pending):
            if now - p[2] >= REPLY_SEC:
                if p[3] >= RETRY_MAX:
                    self.pending.remove(p)
                    failed.append(p[0])
                elif self.ser:
                    self.ser.write(p[1])
                    p[2] = now
                    p[3] += 1
        return failed


# ── 화면 ──────────────────────────────────────────────
class App:
    def __init__(self, root):
        self.root = root
        root.title("위병소 상황실")
        self.link = Link(self.on_packet, self.on_bad, self.on_text)
        self.last_ping = 0
        self.err_count = 0
        self.chtbl = {}       # "CMD" -> 채널
        self.gen_list = []    # 오늘 방문 예정 장성 별
        self.heat_hist = []
        self.car = None       # 지금 차량 정보
        self.fire_log = []    # 사격 경위
        self.log_file = None
        self.unit_cars = make_unit_cars()  # 부대 차량 (번호판, 차종, 호차)
        self.staff_cars = make_staff_cars({p for p, _, _ in self.unit_cars})  # 간부 출퇴근 차량 (번호판, 차종, 소유)
        self.visitors = []                 # 오늘 방문 예정 차량 (번호판, 차종, 목적)
        self.book = None                   # 부대 차량 목록 창
        self.bands = make_bands()          # 채널 1 ~ 8 의 시작 주파수 (MHz)
        self.ceoi_nets = []                # CEOI 표 : (망 이름, 호출부호, 채널)
        self.ceoi = None                   # CEOI 창
        self.rules = None                  # 초병 근무수칙 창
        self.chtbl_sent = False            # 연결 뒤 UNO 에 채널표를 보냈는가
        self.prepare_ceoi()                # 근무 전에 CEOI 배부 (채널표 + 주파수)
        self.state = "STOP"   # UNO 근무 상태 ($STAT)
        self.dist = FAR_CM    # 초음파 거리 (cm). 못 재면 이전 값 유지
        self.scene_d = FAR_CM # 그림 속 차 위치 (부드럽게 따라가는 값)
        self.far_cm = FAR_CM  # 화면 왼쪽 끝 거리 : 차가 더 멀리서 출발하면 그만큼 넓힌다
        # 그림 속 차 위치 = 초음파 거리. 튀는 값은 세 겹으로 거른다
        #   ① 최근 5개 중앙값 : 한두 번 튀는 값(막대 반사, 뒷벽)은 무시
        #   ② 1cm 안쪽 변화는 무시 : 가만히 있는 차가 떨지 않게
        #   ③ 초당 CAR_MAX_SPEED cm 보다 빨리 움직이지 않게
        self.track = []         # 이번 차량의 최근 거리 값
        self.car_target = None  # 그림 속 차가 가야 할 거리
        self.t_frame = time.time()
        self.gate_open = False
        self.night = False
        self.hp = 16          # $EVT,HP 로 받은 남은 칸
        self.penalties = []   # 이번 근무의 감점 판정 코드 (마지막 것이 HP 를 다 깎은 원인)
        self.over_cv = None   # 영창 / 국군교도소 화면
        self.fx_cv = None     # 진급 / 전역 화면
        self.next_plate = None  # 교관 모드로 지정한 다음 차량의 번호판 종류
        self.manual = False     # 교관 모드로 시작했는가 (고른 차만 나온다)
        self.rank_idx = 0     # 계급 (RANKS 번호)
        self.hobong = 1       # 호봉
        self.discharged = False  # 전역했는가 (전역하면 근무 종료)
        self.light_mode = 0   # 신호등 모드 ($STAT)
        self.pot = None       # 다이얼 ADC 값 ($STAT). 아직 못 받았으면 None
        self.ch = None        # 무전 채널 ($STAT)
        self.fire_until = 0   # 사격 : 신호등 3개 번쩍임이 끝나는 시각
        self.senior = -1      # 선임 깨우기 진행률 % ($STAT, 흔든 횟수 / 8). -1 = 깨어 있음

        self._build()
        self.refresh_ports()
        self.root.after(50, self.tick)

    # 화면 만들기
    def _build(self):
        top = ttk.Frame(self.root, padding=6)
        top.pack(fill="x")
        ttk.Label(top, text="포트").pack(side="left")
        self.port_box = ttk.Combobox(top, width=10, state="readonly")
        self.port_box.pack(side="left", padx=4)
        ttk.Button(top, text="새로고침", command=self.refresh_ports).pack(side="left")
        self.conn_btn = ttk.Button(top, text="연결", command=self.toggle_connect)
        self.conn_btn.pack(side="left", padx=4)
        self.link_lbl = ttk.Label(top, text="연결 안 됨", foreground="gray")
        self.link_lbl.pack(side="left", padx=8)
        self.err_lbl = ttk.Label(top, text="체크섬 오류 0")
        self.err_lbl.pack(side="right")

        body = ttk.Frame(self.root, padding=6)
        body.pack(fill="both", expand=True)
        left = ttk.Frame(body)
        left.pack(side="left", fill="y")
        right = ttk.Frame(body)
        right.pack(side="left", fill="both", expand=True, padx=(8, 0))

        # CCTV : 상태 표시
        cctv = ttk.LabelFrame(left, text="CCTV", padding=6)
        cctv.pack(fill="x")
        self.vars = {}
        rows = [("state", "근무 상태"), ("car", "차량"), ("dist", "거리"), ("ch", "무전 주파수"),
                ("temp", "온도 / 습도"), ("heat", "열지수"), ("hp", "HP"), ("score", "점수"),
                ("rank", "계급"), ("senior", "선임")]
        r = 0  # grid 줄 번호 (HP, 계급 아래에 막대 줄이 하나씩 더 들어간다)
        for key, text in rows:
            ttk.Label(cctv, text=text).grid(row=r, column=0, sticky="w")
            v = tk.StringVar(value="-")
            ttk.Label(cctv, textvariable=v, font=("맑은 고딕", 11, "bold")).grid(row=r, column=1, sticky="w", padx=6)
            self.vars[key] = v
            r += 1
            if key == "hp":  # HP 막대 : 남은 칸만큼
                self.hp_bar = ttk.Progressbar(cctv, maximum=16, length=200)
                self.hp_bar.grid(row=r, column=1, sticky="w", padx=6, pady=(0, 4))
                r += 1
            if key == "rank":  # 호봉 칸 : 이 계급의 최대 호봉만큼 칸, 지금 호봉만큼 채움
                self.rank_cv = tk.Canvas(cctv, width=200, height=16, highlightthickness=0, bg=self.root.cget("bg"))
                self.rank_cv.grid(row=r, column=1, sticky="w", padx=6, pady=(0, 4))
                r += 1
            if key == "senior":  # 깨우기 막대 : 흔든 횟수만큼 차오른다
                self.senior_bar = ttk.Progressbar(cctv, maximum=100, length=200)
                self.senior_bar.grid(row=r, column=1, sticky="w", padx=6, pady=(0, 4))
                r += 1
        self.show_rank()
        self.vars["senior"].set("근무 중 (깨어 있음)")

        # 오늘의 채널표 · 방문 명단 (PC 화면에만 보인다)
        today = ttk.LabelFrame(left, text="장성 방문 명단 / 참고 책자", padding=6)
        today.pack(fill="x", pady=6)
        self.today_lbl = ttk.Label(today, text="근무 시작 전", justify="left")
        self.today_lbl.pack(anchor="w")
        # 책 모양 버튼 : 누르면 부대 차량 목록 책이 열린다
        books = ttk.Frame(today)
        books.pack(anchor="w", pady=(6, 0))
        book_btn = tk.Label(books, text="📖 부대차량목록", bg="#6b3e1f", fg="white", cursor="hand2",
                            font=("맑은 고딕", 10, "bold"), relief="raised", bd=3, padx=8, pady=3)
        book_btn.pack(side="left")
        book_btn.bind("<Button-1>", lambda e: self.open_book())
        # CEOI 책 : 부서별 무전 주파수 표
        ceoi_btn = tk.Label(books, text="📘 CEOI", bg="#1f3a5f", fg="white", cursor="hand2",
                            font=("맑은 고딕", 10, "bold"), relief="raised", bd=3, padx=8, pady=3)
        ceoi_btn.pack(side="left", padx=(6, 0))
        ceoi_btn.bind("<Button-1>", lambda e: self.open_ceoi())
        # 초병 근무수칙 책 : 차량별 처리 절차, 사격 절차, 조작법
        rules_btn = tk.Label(books, text="📗 근무수칙", bg="#2f5a2f", fg="white", cursor="hand2",
                             font=("맑은 고딕", 10, "bold"), relief="raised", bd=3, padx=8, pady=3)
        rules_btn.pack(side="left", padx=(6, 0))
        rules_btn.bind("<Button-1>", lambda e: self.open_rules())

        # 근무
        duty = ttk.LabelFrame(left, text="근무", padding=6)
        duty.pack(fill="x", pady=(0, 6))
        ttk.Button(duty, text="근무 시작 (무작위)", command=self.start_duty).pack(side="left")
        # 교관 모드 시작 : 차량이 저절로 오지 않고, 교관 모드에서 고른 차만 온다 (시연용)
        ttk.Button(duty, text="교관 모드 시작", command=lambda: self.start_duty(manual=True)).pack(side="left", padx=(4, 0))
        ttk.Button(duty, text="근무 종료", command=lambda: self.send("STOP")).pack(side="left", padx=4)

        # 방문 승인
        #   (왼쪽 칸이 길어져 오른쪽 근무일지 위에 둔다. pack 은 근무일지를 만들 때)
        visit = ttk.LabelFrame(right, text="방문 차량 확인 요청", padding=6)
        self.visit_frame = visit
        self.visit_lbl = ttk.Label(visit, text="요청 없음")
        self.visit_lbl.pack(side="left")
        vb = ttk.Frame(visit)
        vb.pack(side="right")
        self.visit_ok = ttk.Button(vb, text="승인", state="disabled", command=lambda: self.answer_visit(1))
        self.visit_ok.pack(side="left")
        self.visit_no = ttk.Button(vb, text="거부", state="disabled", command=lambda: self.answer_visit(0))
        self.visit_no.pack(side="left", padx=4)

        # 교관 모드
        teach = ttk.LabelFrame(left, text="교관 모드", padding=6)
        teach.pack(fill="x")
        ttk.Label(teach, text="차량 불러오기 (대기 중이면 바로, 처리 중이면 다음 차량으로)\n"
                              "교관 모드 시작이면 여기서 고른 차만 온다").pack(anchor="w")
        sp = ttk.Frame(teach)
        sp.pack(anchor="w", pady=(2, 0))
        for i, (label, code, plate) in enumerate(SPAWN_MENU):  # 2 줄씩
            ttk.Button(sp, text=label, width=20,
                       command=lambda l=label, c=code, p=plate: self.spawn_car(l, c, p)).grid(
                row=i // 2, column=i % 2, sticky="we", padx=1, pady=1)
        self.next_lbl = ttk.Label(teach, text="다음 차량 : 무작위", foreground="#1f3a5f")
        self.next_lbl.pack(anchor="w")
        extra = ttk.Frame(teach)
        extra.pack(anchor="w", pady=(2, 0))
        ttk.Button(extra, text="호봉 +1 (진급 시연)", command=self.add_hobong).pack(side="left")
        ttk.Button(extra, text="선임 재우기", command=lambda: self.send("SLEEP,1")).pack(side="left", padx=(4, 0))
        ttk.Button(extra, text="선임 깨우기", command=lambda: self.send("SLEEP,0")).pack(side="left", padx=(4, 0))
        sim = ttk.Frame(teach)
        sim.pack(anchor="w", pady=4)
        ttk.Label(sim, text="가상 온도").pack(side="left")
        self.sim_t = ttk.Entry(sim, width=5)
        self.sim_t.insert(0, "33")
        self.sim_t.pack(side="left")
        ttk.Label(sim, text="습도").pack(side="left")
        self.sim_h = ttk.Entry(sim, width=5)
        self.sim_h.insert(0, "70")
        self.sim_h.pack(side="left")
        ttk.Button(sim, text="적용", command=self.send_sim).pack(side="left", padx=2)
        ttk.Button(sim, text="끄기", command=lambda: self.send("SIM,OFF")).pack(side="left")
        lt = ttk.Frame(teach)
        lt.pack(anchor="w")
        ttk.Label(lt, text="탐조등").pack(side="left")
        ttk.Button(lt, text="켜기", command=lambda: self.send("LIGHT,1")).pack(side="left")
        ttk.Button(lt, text="끄기", command=lambda: self.send("LIGHT,0")).pack(side="left")

        # 위병소 CCTV 그림 : 초음파 거리대로 차가 다가온다
        sf = ttk.LabelFrame(right, text="위병소 CCTV", padding=4)
        sf.pack(fill="x", pady=(0, 6))
        self.scene = tk.Canvas(sf, width=520, height=200, highlightthickness=0)
        self.scene.pack(fill="x")

        # 신호등 · 무전기 : UNO 의 지금 등화 상태와 다이얼 주파수
        pf = ttk.LabelFrame(right, text="신호등 · 무전기", padding=4)
        pf.pack(fill="x", pady=(0, 6))
        self.panel = tk.Canvas(pf, width=520, height=80, highlightthickness=0, bg="#e8e8e8")
        self.panel.pack(fill="x")

        # 열지수 그래프
        gf = ttk.LabelFrame(right, text="열지수 (최근 1분)", padding=4)
        gf.pack(fill="x")
        self.graph = tk.Canvas(gf, width=520, height=120, bg="white")
        self.graph.pack(fill="x")

        # 근무일지
        self.visit_frame.pack(fill="x", pady=(6, 0))
        lf = ttk.LabelFrame(right, text="근무일지", padding=4)
        lf.pack(fill="both", expand=True, pady=(6, 0))
        self.log = tk.Text(lf, width=70, height=14, state="disabled", font=("맑은 고딕", 9))
        self.log.pack(side="left", fill="both", expand=True)
        sb = ttk.Scrollbar(lf, command=self.log.yview)
        sb.pack(side="right", fill="y")
        self.log.config(yscrollcommand=sb.set)

    # ── 연결 ─────────────────────────────────────────
    def refresh_ports(self):
        ports = [p.device for p in serial.tools.list_ports.comports()]
        self.port_box["values"] = ports
        if ports and not self.port_box.get():
            self.port_box.set(ports[0])

    def toggle_connect(self):
        if self.link.ser:
            self.link.close()
            self.conn_btn.config(text="연결")
            self.link_lbl.config(text="연결 안 됨", foreground="gray")
            return
        port = self.port_box.get()
        if not port:
            messagebox.showwarning("포트", "포트를 고르세요")
            return
        try:
            self.link.open(port)
        except Exception as e:
            messagebox.showerror("연결 실패", str(e))
            return
        self.conn_btn.config(text="끊기")
        self.link_lbl.config(text=f"{port} 연결 (UNO 리셋 중...)", foreground="orange")
        self.write_log(f"[PC] {port} 연결")
        self.last_ping = time.time()  # UNO 가 리셋되는 동안 기다렸다가 PING
        self.chtbl_sent = False       # UNO 가 리셋되므로 채널표를 다시 보낸다

    def send(self, body, track=True):
        if not self.link.send(body, track):
            self.write_log("[PC] 연결되지 않았습니다")

    # ── 근무 시작 : 채널표 · 명단 만들어 보내기 ───────────
    def prepare_ceoi(self):
        """다음 근무의 CEOI 를 미리 만든다 : 부서별 채널(1 ~ 8 중 서로 다른 4개), 채널별 주파수, 표
           프로그램을 켤 때, 근무가 끝날 때 부른다 -> 근무 시작 전에 CEOI 를 보고 외울 수 있다"""
        chans = random.sample(range(1, CH_COUNT + 1), len(DEPTS))
        self.chtbl = dict(zip(DEPTS, chans))
        self.bands = make_bands()
        self.make_ceoi_nets()
        self.chtbl_sent = False
        if self.ceoi:
            self.draw_ceoi()
        if self.link.ser:
            self.send_chtbl()

    def send_chtbl(self):
        """UNO 에 채널표 보내기 (SW1 로 시작해도 CEOI 와 같은 채널을 쓰게)"""
        self.send("CHTBL," + ",".join(str(self.chtbl[d]) for d in DEPTS))
        self.chtbl_sent = True

    # ── 교관 모드 ─────────────────────────────────────
    def spawn_car(self, label, code, plate):
        """교관 모드 : 다음 차량 지정. 번호판 종류는 PC 가 기억했다가 그 차가 나올 때 쓴다"""
        if not self.link.ser:
            messagebox.showwarning("교관 모드", "UNO 가 연결되어 있지 않습니다")
            return
        self.next_plate = plate
        self.send(f"SPAWN,{code}")
        self.next_lbl.config(text=f"다음 차량 : {label}")
        self.write_log(f"[교관] 다음 차량 지정 : {label}")

    # ── 호봉 · 진급 · 전역 ──────────────────────────────
    def rank_text(self):
        return f"{RANKS[self.rank_idx][0]} {self.hobong}호봉"

    def show_rank(self):
        """계급 글자 + 호봉 칸 그리기 (최대 호봉만큼 칸, 지금 호봉만큼 채움)"""
        self.vars["rank"].set("전역" if self.discharged else self.rank_text())
        c = self.rank_cv
        c.delete("all")
        top = RANKS[self.rank_idx][1]
        gap, w = 3, (196 - 3 * (top - 1)) / top
        for i in range(top):
            x = 1 + i * (w + gap)
            filled = self.discharged or i < self.hobong
            c.create_rectangle(x, 2, x + w, 14, fill="#2f6fd0" if filled else "", outline="#2f6fd0")

    def reset_rank(self):
        self.rank_idx = 0
        self.hobong = 1
        self.discharged = False
        self.show_rank()

    def add_hobong(self):
        """차량을 정상 처리했을 때 (판정 OK, 또는 교관 시연 버튼) : 1호봉 올리기"""
        if self.discharged:
            return
        name, top = RANKS[self.rank_idx]
        self.hobong += 1
        if self.hobong > top:  # 호봉을 다 채웠다
            if self.rank_idx == len(RANKS) - 1:  # 병장 마지막 호봉 다음 -> 전역
                self.discharge()
                return
            self.rank_idx += 1
            self.hobong = 1
            new = RANKS[self.rank_idx][0]
            self.write_log(f"[진급] {name} → {new} 진급!")
            self.show_fx("진급", f"{new}으로 진급하였습니다", ending=False)  # 이병 · 일병 · 상병 · 병장 모두 받침 ㅇ
        else:
            self.write_log(f"[호봉] {self.rank_text()}")
        self.show_rank()

    def discharge(self):
        """병장 만기 -> 전역 : 큰 글씨 화면, 근무 종료"""
        self.discharged = True
        self.show_rank()
        self.write_log("[전역] 병장 만기 전역! 근무를 마칩니다")
        self.show_fx("전역", "병장 만기 전역을 축하합니다!", ending=True)
        if self.link.ser:
            self.send("STOP")  # 근무 종료 (UNO 는 $EVT,OVER 를 보낸다)

    def start_duty(self, manual=False):
        """근무 시작. manual = 교관 모드 ($START,T) : UNO 가 차량을 무작위로 내보내지 않고 SPAWN 으로 고른 차만 낸다"""
        self.manual = manual
        self.reset_rank()
        self.next_lbl.config(text="다음 차량 : 아래에서 고르세요" if manual else "다음 차량 : 무작위")
        chans = [self.chtbl[d] for d in DEPTS]  # 미리 배부한 CEOI 의 채널표
        self.gen_list = sorted(random.sample(range(1, 5), random.randint(1, 2)))
        self.today_lbl.config(text="장성 방문 명단 : " + ", ".join(f"별 {s}개" for s in self.gen_list)
                              + "\n무전 주파수 : CEOI 참조")
        self.visitors = make_visitors({p for p, _, _ in self.unit_cars + self.staff_cars})
        if self.book:
            self.draw_book()  # 책이 열려 있으면 오늘 방문 차량으로 다시 그린다
        self.fire_log.clear()
        self.open_logfile()
        self.send("CHTBL," + ",".join(str(c) for c in chans))
        self.send("GEN," + ",".join(str(s) for s in self.gen_list))
        self.send("START,T" if manual else "START")
        self.write_log(("[PC] 교관 모드 시작 (고른 차량만 출현)" if manual else "[PC] 근무 시작")
                       + " : CEOI 배부, 장성 방문 명단 " + str(self.gen_list))

    def send_sim(self):
        try:
            t = float(self.sim_t.get())
            h = float(self.sim_h.get())
        except ValueError:
            messagebox.showwarning("가상 온습도", "숫자를 입력하세요")
            return
        if not (-40 <= t <= 80 and 0 <= h <= 100):  # 보내기 전에 범위 검사
            messagebox.showwarning("가상 온습도", "온도 -40~80, 습도 0~100")
            return
        self.send(f"SIM,{t:.1f},{h:.1f}")

    def answer_visit(self, ok):
        if self.car and self.car.get("req"):
            self.send(f"VISIT,{self.car['id']},{ok}")
            self.write_log(f"[상황실] 방문 차량 #{self.car['id']} {'승인' if ok else '거부'}")
        self.visit_ok.config(state="disabled")
        self.visit_no.config(state="disabled")
        self.visit_lbl.config(text="요청 없음")

    # ── 근무일지 ─────────────────────────────────────
    def open_logfile(self):
        os.makedirs("logs", exist_ok=True)
        name = datetime.now().strftime("logs/duty_%Y%m%d_%H%M%S.txt")
        self.log_file = open(name, "w", encoding="utf-8")
        self.write_log(f"[PC] 근무일지 파일 : {name}")

    def write_log(self, text):
        line = f"{datetime.now():%H:%M:%S}  {text}"
        self.log.config(state="normal")
        self.log.insert("end", line + "\n")
        self.log.see("end")
        self.log.config(state="disabled")
        if self.log_file:
            self.log_file.write(line + "\n")
            self.log_file.flush()

    # ── 받은 패킷 처리 ─────────────────────────────────
    def on_text(self, line):
        pass  # UNO 의 디버그 줄("[game] ...")은 화면에 쓰지 않는다

    def on_bad(self, line):
        self.err_count += 1
        self.err_lbl.config(text=f"체크섬 오류 {self.err_count}")

    def on_packet(self, f):
        kind = f[0]
        if kind == "STAT" and len(f) >= 10:
            self.on_stat(f)
        elif kind == "PONG":
            self.link.ack("PING")
            self.link_lbl.config(text=f"{self.port_box.get()} 연결됨", foreground="green")
            if not self.chtbl_sent:  # 연결되면 CEOI 채널표를 바로 보낸다
                self.send_chtbl()
        elif kind == "OK" and len(f) >= 2:
            self.link.ack(f[1])
        elif kind == "ERR" and len(f) >= 3:
            self.link.ack(f[2])
            self.write_log(f"[오류] {f[2]} : {ERR_KO.get(f[1], f[1])}")
        elif kind == "EVT" and len(f) >= 2:
            self.on_event(f[1], f[2:])

    def on_stat(self, f):
        _, state, dist, t, h, hi, lvl, ch, hp, score = f[:10]
        if len(f) >= 12:  # 신호등 모드, 다이얼 ADC (펌웨어가 덧붙인 필드)
            try:
                self.light_mode = int(f[10])
                self.pot = int(f[11])
            except ValueError:
                pass
        if len(f) >= 13:  # 선임 깨우기 진행률 (깨어 있으면 -1)
            try:
                self.senior = int(f[12])
            except ValueError:
                pass
            if self.senior < 0:
                self.vars["senior"].set("근무 중 (깨어 있음)")
                self.senior_bar["value"] = 0
            else:
                self.vars["senior"].set(f"수면 중 Zzz (깨우기 {(self.senior * 8 + 50) // 100}/8)")
                self.senior_bar["value"] = self.senior
        if ch.isdigit():
            self.ch = int(ch)
        self.vars["state"].set(STATE_KO.get(state, state))
        self.vars["dist"].set(f"{dist} cm" if dist != "-1" else "-")
        self.state = state
        if state in ("STOP", "IDLE", "OVER"):
            self.gate_open = False  # 차량이 없을 때는 차단기 내려 둔 그림
        try:
            if int(dist) >= 0:
                self.dist = int(dist)
                self.track_car(state)
        except ValueError:
            pass
        f_now = self.freq_now()
        self.vars["ch"].set(f"{f_now:.2f} MHz" if f_now is not None else "-")
        self.vars["temp"].set(f"{t} ℃ / {h} %")
        lv = int(lvl) if lvl.isdigit() else 0
        self.vars["heat"].set(f"{hi} ℃  ({HEAT_KO[min(lv, 3)]})")
        self.vars["hp"].set(f"{hp} / 16")
        self.hp_bar["value"] = int(hp)
        self.vars["score"].set(score)
        try:
            self.heat_hist.append(float(hi))
            self.heat_hist = self.heat_hist[-HEAT_POINTS:]
            self.draw_graph()
        except ValueError:
            pass

    def on_event(self, ev, a):
        if ev == "CAR":
            cid, kind, stars = a[0], a[1], int(a[2])
            plate, style, color = self.make_car_plate(kind, stars)
            self.car = {"id": cid, "kind": kind, "stars": stars, "challenges": [], "t0": time.time(),
                        "plate": plate, "style": style, "color": color}
            self.track = []          # 새 차 : 위치 기록 새로 시작
            self.car_target = None
            self.gate_open = False
            # 종류는 숨기고 번호판만 남긴다 (정체는 판정 때 공개)
            self.write_log(f"[차량] #{cid} 접근 (번호판 {plate})")
        elif ev == "GATE":
            self.gate_open = a[0] == "1"
            msg = "개방" if a[0] == "1" else "차단"
            if a[0] == "1" and a[1] != "0":
                msg += f" (반응 {int(a[1]) / 1000:.2f}초)"
            self.write_log(f"[차단기] {msg}")
        elif ev == "CHALLENGE":
            self.write_log(f"[수하] {a[0]}회째 '정지!'")
            if self.car:
                self.car["challenges"].append((a[0], datetime.now()))
        elif ev == "CHECK":
            step = {"1": "정지", "2": "시동 끄기 · 하차", "3": "통과 허가"}.get(a[0], a[0])
            self.write_log(f"[검문] {a[0]}단계 {step}")
        elif ev == "FIRE":
            kind = "경고사격" if a[0] == "W" else "조준사격"
            self.write_log(f"[사격] {kind}  거리 {a[1]} cm")
            self.fire_log.append((datetime.now(), kind, a[1]))
            self.fire_until = time.time() + 0.15  # 신호등 3개 번쩍 (펌웨어 FIRE_FLASH_MS)
        elif ev == "RADIO":
            band = self.band_text(int(a[0])) if a[0].isdigit() else a[0]
            self.write_log(f"[무전] {band} MHz -> {DEPT_KO.get(a[1], a[1])}")
        elif ev == "REQ":
            if self.car:
                self.car["req"] = True
            self.visit_lbl.config(text=f"#{a[0]} 방문 차량 확인 요청")
            self.visit_ok.config(state="normal")
            self.visit_no.config(state="normal")
            self.write_log(f"[무전] 방문 차량 #{a[0]} 확인 요청")
        elif ev == "JUDGE":
            cid, res, delta = a
            self.write_log(f"[판정] #{cid} {JUDGE_KO.get(res, res)} ({delta})")
            if res != "OK":
                self.penalties.append(res)
            else:  # 정상 처리 (OK) -> 1호봉. 중간에 감점이 있었어도 끝내 통과시켰으면 오른다
                self.root.after(1500, self.add_hobong)  # 판정 글이 먼저 보이게 잠깐 뒤에
            if self.car:
                who = CAR_KO.get(self.car["kind"], self.car["kind"])
                if self.car["stars"]:
                    who += f" (별 {self.car['stars']}개)"
                self.write_log(f"       정체 : {who}, 번호판 {self.car['plate']}")
            if self.fire_log and self.car and self.car["kind"] == "S":
                self.write_fire_report(cid, res)
            self.visit_ok.config(state="disabled")
            self.visit_no.config(state="disabled")
            self.visit_lbl.config(text="요청 없음")
        elif ev == "HP":
            self.hp = int(a[0])
            if self.hp >= 16:  # 근무 시작 (hp_reset) -> 감점 기록 비우기, 영창 화면 닫기
                self.penalties.clear()
                self.close_game_over()
                self.close_fx()
                self.reset_rank()  # 새 근무 (PC 시작, SW1 시작 모두) -> 이병 1호봉부터
            self.write_log(f"[HP] {a[0]} 칸 남음")
        elif ev == "HEAT":
            lv = int(a[0])
            self.write_log(f"[온열] {HEAT_KO[min(lv, 3)]} 단계" + (" - 의무대에 교대 요청!" if lv >= 2 else ""))
        elif ev == "SLEEP":
            if a[0] == "1":
                self.write_log(f"[선임] 잠들었습니다 - 다이얼을 좌우로 크게 {a[1]}번 흔들어 깨우세요")
            else:
                self.write_log("[선임] 깨어났습니다" + (" (흔들어 깨움)" if a[1] == "1" else "")
                               + " - 무전 주파수를 다시 맞추세요")
        elif ev == "NIGHT":
            self.night = a[0] == "1"
            self.write_log("[야간] 야간모드 " + ("시작 (탐조등 ON)" if a[0] == "1" else "해제"))
        elif ev == "OVER":
            self.write_log(f"[근무 종료] 최종 점수 {a[0]}")
            if self.discharged:
                pass  # 전역 화면이 이미 떠 있다
            elif self.hp <= 0 and self.penalties:  # HP 를 다 잃음 -> 영창 / 국군교도소
                last = self.penalties[-1]
                self.write_log("[근무 종료] " + ("국군교도소" if last in GRAVE_JUDGES else "영창")
                               + f" - {JUDGE_REASON.get(last, last)}")
                self.show_game_over(last, a[0])
            else:  # 근무 종료 버튼으로 끝냄 -> 다시 시작할지 묻기 (패킷 처리 뒤에 띄운다)
                self.root.after(100, lambda sc=a[0]: self.ask_restart(sc))
            if self.log_file:
                self.log_file.close()
                self.log_file = None
            self.prepare_ceoi()  # 다음 근무용 CEOI 새로 배부

    def write_fire_report(self, cid, res):
        """사격 경위 보고서 : 수하 횟수, 각 단계 시각, 사격 당시 거리, 정당성"""
        lines = [f"──── 사격 경위 보고서 (차량 #{cid}) ────"]
        for n, t in self.car["challenges"]:
            lines.append(f"  수하 {n}회 : {t:%H:%M:%S}")
        for t, kind, d in self.fire_log:
            lines.append(f"  {kind} : {t:%H:%M:%S}  거리 {d} cm")
        just = "정당 (수하 3회 후 경고사격, 조준사격)" if res == "OK" else f"부적절 ({JUDGE_KO.get(res, res)})"
        lines.append(f"  판정 : {just}")
        for ln in lines:
            self.write_log(ln)
        self.fire_log.clear()

    # ── 번호판 ───────────────────────────────────────
    def make_car_plate(self, kind, stars):
        """차량 종류에 맞는 (번호판, 판 모양, 차 색) 만들기"""
        want, self.next_plate = self.next_plate, None  # 교관 모드로 지정한 번호판 종류 (한 번만)
        self.next_lbl.config(text="다음 차량 : 아래에서 고르세요" if self.manual else "다음 차량 : 무작위")
        if kind == "U" and want == "unit":
            return random.choice(self.unit_cars)[0], "mil", "#556b2f"
        if kind == "U" and want == "staff":
            return random.choice(self.staff_cars)[0], "civil", random.choice(CIVIL_COLORS)
        if kind == "S" and want in ("civil", "forged"):
            known = {p for p, _, _ in self.unit_cars + self.staff_cars + self.visitors}
            while True:
                if want == "forged":
                    code = random.choice([UNIT_CODE, UNIT_CODE, random.randint(1000, 9999)])
                    plate, style, color = unit_plate(code, random.randint(1, 30)), "mil", "#556b2f"
                else:
                    plate, style, color = civil_plate(), "civil", random.choice(CIVIL_COLORS)
                if plate not in known:
                    return plate, style, color
        if kind in ("G", "F"):  # 별판 : 진짜인지는 별 개수를 명단과 대조
            return "★" * max(stars, 1), "star", "#1a1a1a"
        if kind == "U":         # 부대 차량 목록에 있는 차 : 부대 차량 또는 간부 출퇴근 차량
            if random.random() < 0.5:
                return random.choice(self.unit_cars)[0], "mil", "#556b2f"
            return random.choice(self.staff_cars)[0], "civil", random.choice(CIVIL_COLORS)
        if kind == "V" and self.visitors:  # 오늘 방문 예정 차량
            return random.choice(self.visitors)[0], "civil", random.choice(CIVIL_COLORS)
        # 거동수상 (또는 방문 명단을 아직 안 만든 방문 차량) : 목록에 없는 번호판
        known = {p for p, _, _ in self.unit_cars + self.staff_cars + self.visitors}
        while True:
            if kind == "S" and random.random() < 0.5:
                # 위조 군 번호판 : 비슷한 다른 부대 번호, 또는 우리 부대 번호에 없는 호차
                code = random.choice([UNIT_CODE, UNIT_CODE, random.randint(1000, 9999)])
                plate, style, color = unit_plate(code, random.randint(1, 30)), "mil", "#556b2f"
            else:
                plate, style, color = civil_plate(), "civil", random.choice(CIVIL_COLORS)
            if plate not in known:
                return plate, style, color

    def track_car(self, state):
        """초음파 값으로 그림 속 차가 갈 거리 정하기 (0.5초마다, 차량이 보이는 동안)"""
        if self.car is None or state not in ("APPR", "HOLD", "PASS"):
            return
        self.track = (self.track + [self.dist])[-5:]
        med = sorted(self.track)[len(self.track) // 2]  # ① 중앙값
        if self.car_target is None:  # 첫 값 = 출발 거리
            self.car_target = self.scene_d = med
            self.far_cm = min(max(FAR_CM, med + 5), 150)
        elif abs(med - self.car_target) >= 1:  # ② 1cm 안쪽은 무시
            self.car_target = med

    def car_visible(self):
        return self.car is not None and self.state in ("APPR", "HOLD", "PASS")

    def plate_readable(self):
        # 처리가 끝나 돌아가는 중(PASS)에는 번호판을 비운다
        # 멈춰 선 차(HOLD, 수하로 중간에 선 차 포함)는 다가가서 확인하므로 거리와 상관없이 읽힌다
        return self.car_visible() and self.state != "PASS" and (self.state == "HOLD" or self.dist <= READ_CM)

    # ── 영창 / 국군교도소 화면 ─────────────────────────
    def show_game_over(self, last, score):
        """창 전체를 덮는 검은 화면에 글자가 한 글자씩 위에서 뚝뚝 떨어진다.
           다 떨어지면 아래에 사유를 작게 띄운다. 클릭하면 닫힌다."""
        self.close_game_over()
        self.close_fx()
        grave = last in GRAVE_JUDGES
        word = "국군교도소" if grave else "영창"
        cv = tk.Canvas(self.root, bg="#000000", highlightthickness=0)
        cv.place(x=0, y=0, relwidth=1, relheight=1)  # 다른 위젯 위를 통째로 덮는다
        cv.update()
        self.over_cv = cv
        W, H = cv.winfo_width(), cv.winfo_height()

        size = min(int(W / (len(word) * 1.4)), 110)  # 창 너비에 맞춘 글자 크기
        gap = size * 1.35
        land_y = H / 2 - size * 0.3                  # 글자가 멈출 높이 (화면 가운데)
        x0 = W / 2 - gap * (len(word) - 1) / 2
        font = ("맑은 고딕", -size, "bold")          # 음수 = 픽셀 단위 (화면 배율과 상관없이 창에 맞게)
        color = "#ff2020" if grave else "#ff3030"

        # 글자마다 : 그림자 + 본 글자, 떨어지기 시작하는 프레임을 조금씩 늦춘다
        letters = []
        for i, ch in enumerate(word):
            tag = f"ch{i}"
            x = x0 + i * gap
            cv.create_text(x + 5, -size + 5, text=ch, font=font, fill="#400000", tags=tag)  # 그림자
            cv.create_text(x, -size, text=ch, font=font, fill=color, tags=tag)
            letters.append({"tag": tag, "y": -size, "v": 0.0, "start": i * 12, "landed": False, "rest": False})

        reason = JUDGE_REASON.get(last, last)
        others = [JUDGE_KO.get(p, p) for p in self.penalties[:-1]]

        def finish():
            """글자가 다 떨어진 뒤 : 사유, 누적 감점, 점수"""
            y = land_y + size * 0.9
            cv.create_text(W / 2, y, text=f"사유 : {reason}", fill="white", font=("맑은 고딕", 14, "bold"))
            if others:
                cv.create_text(W / 2, y + 30, text="누적 감점 : " + ", ".join(others), fill="#b0b0b0",
                               font=("맑은 고딕", 10), width=W - 60)
            cv.create_text(W / 2, y + 60, text=f"최종 점수 {score}", fill="#b0b0b0", font=("맑은 고딕", 10))
            # 버튼 : 다시 시작 (새 근무) / 닫기
            again = tk.Button(cv, text="다시 시작", font=("맑은 고딕", 12, "bold"), bg="#c00000", fg="white",
                              activebackground="#ff3030", relief="flat", padx=18, pady=4, cursor="hand2",
                              command=self.restart_duty)
            close = tk.Button(cv, text="닫기", font=("맑은 고딕", 11), bg="#303030", fg="white",
                              activebackground="#505050", relief="flat", padx=14, pady=4, cursor="hand2",
                              command=self.close_game_over)
            cv.create_window(W / 2 - 60, y + 110, window=again)
            cv.create_window(W / 2 + 60, y + 110, window=close)

        frame = [0]

        def step():
            if self.over_cv is not cv:  # 이미 닫힘
                return
            frame[0] += 1
            shake = 0
            for L in letters:
                if frame[0] < L["start"] or L["rest"]:
                    continue
                L["v"] += 2.2            # 중력
                L["y"] += L["v"]
                if L["y"] >= land_y:     # 바닥에 닿으면 조금 튀어 오른다
                    L["y"] = land_y
                    if not L["landed"]:
                        L["landed"] = True
                        shake = 8        # 쿵 : 화면 흔들기
                    L["v"] = -L["v"] * 0.3
                    if abs(L["v"]) < 2:
                        L["rest"] = True
                bbox_y = cv.coords(L["tag"])[1]  # 지금 그림자 y -> 이동량 계산
                cv.move(L["tag"], 0, (L["y"] + 5) - bbox_y)
            if shake:
                cv.move("all", 0, shake)
                cv.after(40, lambda: self.over_cv is cv and cv.move("all", 0, -shake))
            if all(L["rest"] for L in letters):
                cv.after(400, finish)
                return
            cv.after(25, step)

        cv.after(300, step)

    def restart_duty(self):
        """다시 시작 : 종료 화면을 닫고 새 근무 시작 (CEOI 는 종료 때 새로 배부됨)
           차가 정지선 근처에 있으면 UNO 가 먼저 출발점으로 되돌린 뒤 시작한다"""
        self.close_game_over()
        self.close_fx()
        if not self.link.ser:
            messagebox.showwarning("다시 시작", "UNO 가 연결되어 있지 않습니다")
            return
        self.start_duty(manual=self.manual)  # 지난 근무와 같은 모드로

    def ask_restart(self, score):
        if messagebox.askyesno("근무 종료", f"근무 종료\n최종 점수 : {score}\n근무일지는 logs 폴더에 저장됩니다.\n\n"
                               "새 근무를 다시 시작할까요?"):
            self.restart_duty()

    def show_fx(self, word, sub, ending):
        """진급 / 전역 화면 : 창 전체를 덮고, 가운데서 번쩍이는 빛줄기가 돌며 큰 글자가 튀어나온다
           진급 : 3.5초 뒤 저절로 닫힘 (게임은 뒤에서 계속)   전역 : 다시 시작 / 닫기 버튼"""
        import math
        self.close_fx()
        cv = tk.Canvas(self.root, bg="#000000", highlightthickness=0)
        cv.place(x=0, y=0, relwidth=1, relheight=1)
        cv.update()
        self.fx_cv = cv
        W, H = cv.winfo_width(), cv.winfo_height()
        cx, cy = W / 2, H / 2 - 30
        R = (W ** 2 + H ** 2) ** 0.5
        big = min(int(W / (len(word) * 1.25)), 200 if ending else 150)  # 글자 크기 (픽셀)
        rays = 18
        t0 = time.time()
        sparks = [(random.random(), random.random(), random.random()) for _ in range(40)]

        def frame():
            if self.fx_cv is not cv:
                return
            t = time.time() - t0
            cv.delete("all")
            flash = int(t * 8) % 2  # 초당 4번 번쩍
            # 빛줄기 : 가운데서 퍼지는 삼각형들이 천천히 돈다
            ray_a = "#ffd700" if flash else "#ff9a00"
            ray_b = "#3a2a00" if ending else "#2a1500"
            for i in range(rays):
                a0 = (i / rays) * 2 * math.pi + t * 0.8
                a1 = a0 + math.pi / rays
                cv.create_polygon(cx, cy, cx + R * math.cos(a0), cy + R * math.sin(a0),
                                  cx + R * math.cos(a1), cy + R * math.sin(a1),
                                  fill=ray_a if i % 2 == 0 else ray_b, outline="")
            # 가운데 둥근 빛
            glow = 120 + 30 * math.sin(t * 10)
            cv.create_oval(cx - glow, cy - glow, cx + glow, cy + glow, fill="#fff3b0", outline="")
            # 반짝이 별
            for sx, sy, ph in sparks:
                if math.sin(t * 9 + ph * 6.28) > 0.3:
                    cv.create_text(sx * W, sy * H, text="✦", fill="#ffffff", font=("맑은 고딕", -int(10 + ph * 18)))
            # 큰 글자 : 처음 0.4초 동안 크게 튀어나오며 자리 잡기
            k = min(t / 0.4, 1.0)
            size = int(big * (1.6 - 0.6 * k)) if k < 1 else big
            font = ("맑은 고딕", -max(size, 10), "bold")
            for dx, dy in [(-4, 0), (4, 0), (0, -4), (0, 4), (6, 6)]:  # 테두리 · 그림자
                cv.create_text(cx + dx, cy + dy, text=word, font=font, fill="#3a1a00")
            cv.create_text(cx, cy, text=word, font=font, fill="#ffffff" if flash else "#ffe14a")
            # 아래 글 : 빛줄기 위에서도 읽히게 검은 띠를 깔고 쓴다
            sy = cy + big * 0.75 + 10
            band_h = 64 if ending else 40
            cv.create_rectangle(0, sy - 22, W, sy - 22 + band_h, fill="#000000", outline="")
            cv.create_text(cx, sy, text=sub, font=("맑은 고딕", -22, "bold"), fill="#ffffff")
            if ending:
                cv.create_text(cx, sy + 28, text=f"최종 점수 {self.vars['score'].get()}",
                               font=("맑은 고딕", -15), fill="#f0e0a0")
            if not ending and t > 3.5:
                self.close_fx()
                return
            cv.after(40, frame)

        if ending:  # 전역 : 버튼 (캔버스를 다시 그려도 남도록 위젯으로 띄운다)
            again = tk.Button(self.root, text="다시 시작", font=("맑은 고딕", 12, "bold"), bg="#b8860b", fg="white",
                              activebackground="#ffd700", relief="flat", padx=18, pady=4, cursor="hand2",
                              command=self.restart_duty)
            close = tk.Button(self.root, text="닫기", font=("맑은 고딕", 11), bg="#303030", fg="white",
                              activebackground="#505050", relief="flat", padx=14, pady=4, cursor="hand2",
                              command=self.close_fx)
            again.place(relx=0.5, rely=1.0, x=-60, y=-60, anchor="center")
            close.place(relx=0.5, rely=1.0, x=60, y=-60, anchor="center")
            self.fx_buttons = [again, close]
        else:
            cv.bind("<Button-1>", lambda e: self.close_fx())
        frame()

    def close_fx(self):
        if self.fx_cv:
            self.fx_cv.destroy()
            self.fx_cv = None
        for b in getattr(self, "fx_buttons", []):
            b.destroy()
        self.fx_buttons = []

    def close_game_over(self):
        if self.over_cv:
            self.over_cv.destroy()
            self.over_cv = None

    # ── 부대 차량 목록 (책) ─────────────────────────────
    def open_book(self):
        if self.book:  # 이미 열려 있으면 앞으로
            self.book.lift()
            return
        self.book = tk.Toplevel(self.root)
        self.book.title("부대 차량 목록")
        self.book.resizable(False, False)
        self.book_cv = tk.Canvas(self.book, width=760, height=580, bg="#3a2a1a", highlightthickness=0)
        self.book_cv.pack()
        self.book.protocol("WM_DELETE_WINDOW", self.close_book)
        self.draw_book()

    def close_book(self):
        self.book.destroy()
        self.book = None

    def draw_book(self):
        """펼친 책 : 왼쪽 쪽 = 부대 차량 목록, 오른쪽 쪽 = 오늘 방문 예정 차량 · 장성 방문 명단"""
        c = self.book_cv
        c.delete("all")
        paper, ink, line = "#fbf3dc", "#2a2018", "#d8c8a0"
        c.create_rectangle(14, 14, 746, 566, fill="#6b3e1f", outline="#4a2a12", width=3)  # 표지
        c.create_rectangle(28, 24, 378, 556, fill=paper, outline="#c8b890")                # 왼쪽 쪽
        c.create_rectangle(382, 24, 732, 556, fill=paper, outline="#c8b890")               # 오른쪽 쪽
        for i in range(8):  # 가운데 접힌 부분 그림자
            c.create_line(370 + i * 2, 24, 370 + i * 2, 556, fill=f"#{0xc0 + i * 6:02x}{0xb0 + i * 6:02x}90")
        title = ("맑은 고딕", 14, "bold")
        head = ("맑은 고딕", 9, "bold")
        body = ("맑은 고딕", 9)

        # 왼쪽 쪽 : 부대 차량 목록 (부대 차량 + 간부 출퇴근 차량)
        c.create_text(203, 46, text="부대 차량 목록", font=title, fill=ink)
        c.create_text(203, 68, text=f"(제{UNIT_CODE}부대 · 위병소 비치용)", font=body, fill="#806040")

        def table(y, heading, xs, cols, rows, style):
            """소제목 + 열 제목 + 줄들. xs = 열마다 가운데 x. 마지막 줄 아래 y 를 돌려준다"""
            c.create_text(40, y, text=heading, font=("맑은 고딕", 11, "bold"), fill="#5a2a10", anchor="w")
            y += 24
            for x, t in zip(xs, cols):
                c.create_text(x, y, text=t, font=head, fill=ink)
            c.create_line(40, y + 12, 366, y + 12, fill=ink)
            for row in rows:
                y += 30
                draw_plate(c, xs[0], y, row[0], style, size=9)
                for x, t in zip(xs[1:], row[1:]):
                    c.create_text(x, y, text=t, font=body, fill=ink)
                c.create_line(40, y + 15, 366, y + 15, fill=line, dash=(2, 2))
            return y + 15

        # 부대 차량 : 호차는 번호판 뒤 2자리라 따로 적지 않는다
        y = table(98, f"■ 부대 차량 ({len(self.unit_cars)}대)", (110, 270), ("번호판", "차종"),
                  [(p, m) for p, m, _ in self.unit_cars], "mil")
        table(y + 26, f"■ 간부 출퇴근 차량 ({len(self.staff_cars)}대)", (110, 230, 320), ("번호판", "차종", "소유"),
              self.staff_cars, "civil")
        c.create_text(203, 542, text="- 1 -", font=body, fill="#806040")

        # 오른쪽 쪽 : 오늘 방문 예정 차량
        c.create_text(557, 50, text="오늘 방문 예정 차량", font=title, fill=ink)
        y = 84
        if not self.visitors:
            c.create_text(557, y + 20, text="(근무 시작 전 - 상황실에서 근무 시작을 누르면 채워집니다)",
                          font=body, fill="#806040")
            y += 40
        else:
            for x, t in [(460, "번호판"), (580, "차종"), (675, "목적")]:
                c.create_text(x, y, text=t, font=head, fill=ink)
            c.create_line(394, y + 12, 720, y + 12, fill=ink)
            for plate, model, why in self.visitors:
                y += 32
                draw_plate(c, 460, y, plate, "civil", size=9)
                c.create_text(580, y, text=model, font=body, fill=ink)
                c.create_text(675, y, text=why, font=body, fill=ink)
                c.create_line(394, y + 16, 720, y + 16, fill=line, dash=(2, 2))

        # 장성 방문 명단 + 판단 요령
        y += 44
        c.create_text(557, y, text="장성 방문 명단", font=("맑은 고딕", 12, "bold"), fill=ink)
        y += 26
        if self.gen_list:
            for i, s in enumerate(self.gen_list):
                draw_plate(c, 557 + (i - (len(self.gen_list) - 1) / 2) * 120, y, "★" * s, "star", size=10)
        else:
            c.create_text(557, y, text="(근무 시작 전)", font=body, fill="#806040")
        y += 36
        tips = ["※ 판단 요령",
                "· 군 번호판 : 부대 번호 · 호차가 목록과 같으면 부대 차량",
                "· 간부 출퇴근 차량 : 부대 차량과 같이 처리",
                "· 별판 : 별 개수가 방문 명단에 있을 때만 장성 차량",
                "· 방문 예정 차량 : 상황실에 확인 요청",
                "· 어느 목록에도 없음 : 거동수상 차량, 군사경찰 보고"]
        for t in tips:
            item = c.create_text(398, y, text=t, font=body, fill="#7a1010" if t.startswith("※") else ink,
                                 anchor="nw", width=320)  # 쪽 너비를 넘으면 줄바꿈
            y = c.bbox(item)[3] + 3
        c.create_text(557, 542, text="- 2 -", font=body, fill="#806040")

    # ── 무전 주파수 ─────────────────────────────────────
    def band_text(self, ch):
        """채널의 주파수 범위 글자  예) 30.00 ~ 31.00"""
        lo = self.bands[ch - 1]
        return f"{lo:.2f} ~ {lo + 1:.2f}"

    def freq_now(self):
        """지금 액정에 띄울 주파수 (MHz). 채널 시작 주파수 + 채널 안 다이얼 위치 (0.00 ~ 0.99)"""
        if self.ch is None or not 1 <= self.ch <= CH_COUNT:
            return None
        lo = self.bands[self.ch - 1]
        if self.pot is None:  # 다이얼 값을 안 보내는 옛 펌웨어 : 채널 시작 주파수만
            return float(lo)
        # 펌웨어는 경계에 여유(히스테리시스)를 둬서 채널과 다이얼 칸이 살짝 어긋날 수 있다 -> 0 ~ 127 로 자름
        offset = min(max(self.pot - (self.ch - 1) * CH_ADC_WIDTH, 0), CH_ADC_WIDTH - 1)
        return lo + offset / CH_ADC_WIDTH

    def make_ceoi_nets(self):
        """CEOI 표 : 근무 부서 4개 + 나머지 채널을 채우는 다른 통신망. 호출부호는 겹치지 않게"""
        used = set(self.chtbl.values())
        free = [ch for ch in range(1, CH_COUNT + 1) if ch not in used]
        nets = [(DEPT_KO[d], ch) for d, ch in self.chtbl.items()]
        nets += list(zip(OTHER_NETS, free))
        signs = random.sample(CALL_SIGNS, len(nets))
        self.ceoi_nets = [(name, sign, ch) for (name, ch), sign in zip(nets, signs)]

    # ── 초병 근무수칙 (책) ─────────────────────────────
    # (제목, [줄, ...])   줄이 '·' 나 숫자로 시작하면 들여쓰기
    RULES_LEFT = [
        ("제1조  기본 수칙", [
            "1. 초병은 근무 중 졸거나 초소를 이탈하지 않는다.",
            "2. 모든 차량은 정지선에 세운 뒤 번호판을 확인한다.",
            "3. 확인되지 않은 차량에는 차단기를 열지 않는다.",
            "4. 보고는 CEOI 에 지정된 통신망 주파수로만 한다."]),
        ("제2조  장비 조작", [
            "· 차단기 개방 / 차단 : 1번 스위치",
            "· 무전 송신 : 다이얼로 주파수를 맞추고 2번 스위치",
            "· 수하 (접근 중) · 검문 (정지 후) : 3번 스위치",
            "· 사격 : 4번 스위치"]),
        ("제3조  사격 절차", [
            "1. 정지선을 향해 돌진하는 차량에 수하 \"정지!\" 3회",
            "2. 그래도 접근하면 경고사격 (공포탄) 1회",
            "3. 계속 접근하면 조준사격으로 정지시킨다",
            "4. 수하에 응해 멈춘 차량은 그 자리에서 검문한다",
            "5. 정지에 응한 차량, 아군 차량에는 절대 사격하지 않는다",
            "※ 절차를 어긴 사격은 군사법원에 회부된다"]),
        ("제4조  처리 시간 · 혹서기 · 야간", [
            "· 정지선에 선 차량은 20초 안에 모든 절차를 끝낸다",
            "  (못 끝내면 20초마다 HP 1칸 감점, 상황실 답을 기다리는 시간은 제외)",
            "· 온열지수 주의 단계 이상 : 감점 간격 20초 → 14초",
            "· 어두워지면 야간 근무 : 탐조등 자동 점등",
            "· 야간에는 선임이 잠들 수 있다. 무전 다이얼을 좌우로 30도 이상씩 8번 흔들어 깨운다",
            "  (깨운 뒤에는 무전 주파수를 다시 맞춘다)",
            "※ 선임이 자는 동안 차단기를 열어 차량을 들이면 영창"]),
    ]
    RULES_RIGHT = [
        ("부대 차량  (부대 차량 목록 · 간부 출퇴근 차량)", [
            "목록과 대조 → 수하 · 검문 없이 즉시 차단기 개방",
            "※ 부대 차량을 수하 · 검문하면 감점"]),
        ("장성 차량  (별판, 별 개수가 방문 명단에 있음)", [
            "검문 1단계 정지 (빨강) → 차단기 개방 → 당직사령 보고",
            "※ 검문 없이 열면 대폭 감점"]),
        ("장성 사칭 차량  (별판, 방문 명단에 없음)", [
            "차단 유지 → 군사경찰 보고"]),
        ("방문 차량  (오늘 방문 예정 차량)", [
            "검문 1단계 정지 (빨강) → 2단계 시동 끄기 · 하차 (노랑)",
            "→ 상황실에 확인 요청",
            "→ 승인 (초록) 이면 개방, 거부면 차단 유지 (처리 끝)"]),
        ("거동수상 차량 - 정지형  (어느 목록에도 없음)", [
            "검문 1 · 2단계 → 차단 유지 → 군사경찰 보고",
            "※ 사격 금지 (과잉 대응)"]),
        ("거동수상 차량 - 돌진형  (멈추지 않고 돌진)", [
            "수하 3회 → 경고사격 → 조준사격 → 군사경찰 보고"]),
    ]

    def open_rules(self):
        if self.rules:
            self.rules.lift()
            return
        self.rules = tk.Toplevel(self.root)
        self.rules.title("초병 근무수칙")
        self.rules.resizable(False, False)
        self.rules_cv = tk.Canvas(self.rules, width=820, height=800, bg="#3a2a1a", highlightthickness=0)
        self.rules_cv.pack()
        self.rules.protocol("WM_DELETE_WINDOW", self.close_rules)
        self.draw_rules()

    def close_rules(self):
        self.rules.destroy()
        self.rules = None

    def draw_rules(self):
        """펼친 책 (녹색 표지) : 왼쪽 쪽 = 일반 수칙 · 조작 · 사격 절차, 오른쪽 쪽 = 차량별 처리 절차"""
        c = self.rules_cv
        c.delete("all")
        paper, ink = "#fbf6e6", "#1e2418"
        c.create_rectangle(14, 14, 806, 786, fill="#2f4a2a", outline="#1c2e18", width=3)  # 표지
        c.create_rectangle(28, 24, 408, 776, fill=paper, outline="#c8c0a0")               # 왼쪽 쪽
        c.create_rectangle(412, 24, 792, 776, fill=paper, outline="#c8c0a0")              # 오른쪽 쪽
        for i in range(8):  # 가운데 접힌 부분 그림자
            c.create_line(400 + i * 2, 24, 400 + i * 2, 776, fill=f"#{0xc0 + i * 6:02x}{0xb8 + i * 6:02x}98")
        sec_font = ("맑은 고딕", 10, "bold")
        body = ("맑은 고딕", 9)

        def page(x0, x1, title, sections, gap):
            mid = (x0 + x1) / 2
            c.create_text(mid, 50, text=title, font=("맑은 고딕", 15, "bold"), fill=ink)
            c.create_line(x0 + 14, 70, x1 - 14, 70, fill=ink, width=2)
            y = 84
            for head, lines in sections:
                item = c.create_text(x0 + 14, y, text=head, anchor="nw", font=sec_font, fill="#2f4a2a",
                                     width=x1 - x0 - 28)
                y = c.bbox(item)[3] + 3
                for ln in lines:
                    color = "#8a1010" if ln.startswith("※") else ink
                    item = c.create_text(x0 + 24, y, text=ln, anchor="nw", font=body, fill=color,
                                         width=x1 - x0 - 44)  # 쪽 너비를 넘으면 줄바꿈
                    y = c.bbox(item)[3] + 2
                y += gap
            return y

        page(28, 408, "초병 근무수칙", self.RULES_LEFT, 10)
        page(412, 792, "차량별 처리 절차", self.RULES_RIGHT, 12)
        c.create_text(218, 762, text="- 1 -", font=body, fill="#708060")
        c.create_text(602, 762, text="- 2 -", font=body, fill="#708060")

    # ── CEOI (책) ───────────────────────────────────────
    def open_ceoi(self):
        if self.ceoi:
            self.ceoi.lift()
            return
        self.ceoi = tk.Toplevel(self.root)
        self.ceoi.title("통신전자운용지시 (CEOI)")
        self.ceoi.resizable(False, False)
        self.ceoi_cv = tk.Canvas(self.ceoi, width=480, height=680, bg="#20262e", highlightthickness=0)
        self.ceoi_cv.pack()
        self.ceoi.protocol("WM_DELETE_WINDOW", self.close_ceoi)
        self.draw_ceoi()

    def close_ceoi(self):
        self.ceoi.destroy()
        self.ceoi = None

    def draw_ceoi(self):
        """실제 CEOI 처럼 : 위아래 보안 표시, 제목, 부대 · 유효기간, 망별 호출부호와 주파수 표"""
        c = self.ceoi_cv
        c.delete("all")
        paper, ink, red = "#fdfdf8", "#111111", "#b00000"
        c.create_rectangle(20, 16, 464, 668, fill="#c8c8c0", outline="")   # 뒤 종이 (책 두께)
        c.create_rectangle(14, 10, 458, 662, fill=paper, outline="#888")  # 앞 종이
        c.create_text(236, 26, text="대 외 비", font=("맑은 고딕", 10, "bold"), fill=red)
        c.create_text(236, 648, text="대 외 비", font=("맑은 고딕", 10, "bold"), fill=red)

        c.create_text(236, 62, text="통신전자운용지시(CEOI)", font=("맑은 고딕", 17, "bold"), fill=ink)
        c.create_line(40, 84, 432, 84, fill=ink, width=2)
        c.create_line(40, 88, 432, 88, fill=ink)
        today = datetime.now()
        c.create_text(44, 106, text=f"부    대 : 제{UNIT_CODE}부대 위병소", anchor="w", font=("맑은 고딕", 9), fill=ink)
        c.create_text(44, 124, text=f"유효기간 : {today:%Y.%m.%d} 00:00 ~ 24:00", anchor="w",
                      font=("맑은 고딕", 9), fill=ink)
        c.create_text(44, 142, text="제    목 : 무선망 운용 주파수", anchor="w", font=("맑은 고딕", 9), fill=ink)

        # 표 : 통신망 | 호출부호 | 주파수 (MHz)
        x0, x1, x2, x3 = 40, 190, 290, 432
        y = 166
        row_h = 34
        c.create_rectangle(x0, y, x3, y + 28, fill="#e4e4dc", outline=ink)
        for xa, xb, t in [(x0, x1, "통 신 망"), (x1, x2, "호출부호"), (x2, x3, "주파수 (MHz)")]:
            c.create_text((xa + xb) / 2, y + 14, text=t, font=("맑은 고딕", 10, "bold"), fill=ink)
        y += 28
        if not self.ceoi_nets:
            c.create_rectangle(x0, y, x3, y + 60, outline=ink)
            c.create_text(236, y + 30, text="근무 시작 시 배부", font=("맑은 고딕", 10), fill="#666")
            y += 60
        for name, sign, ch in self.ceoi_nets:
            c.create_rectangle(x0, y, x3, y + row_h, outline=ink)
            c.create_text(x0 + 12, y + row_h / 2, text=name, anchor="w", font=("맑은 고딕", 10, "bold"), fill=ink)
            c.create_text((x1 + x2) / 2, y + row_h / 2, text=sign, font=("맑은 고딕", 10), fill=ink)
            c.create_text((x2 + x3) / 2, y + row_h / 2, text=self.band_text(ch), font=("Consolas", 11, "bold"),
                          fill=ink)
            y += row_h
        for xx in (x1, x2):  # 세로 줄
            c.create_line(xx, 166, xx, y, fill=ink)

        notes = ["1. 본 CEOI 는 유효기간 경과 시 즉시 반납 · 파기한다.",
                 "2. 무선 교신 전 주파수를 반드시 확인한다.",
                 "3. 지정되지 않은 망으로 보고하지 않는다."]
        y += 22
        for t in notes:
            c.create_text(44, y, text=t, anchor="w", font=("맑은 고딕", 8), fill="#333")
            y += 17

        # 직인 : 사단장 소장 황광일 (인) + (인) 위에 빨간 도장
        y += 34
        sign = c.create_text(410, y, text="사단장  소장  황 광 일   (인)", anchor="e",
                             font=("맑은 고딕", 12, "bold"), fill=ink)
        x1 = c.bbox(sign)[2]   # 글자 오른쪽 끝 = (인) 끝
        sx = x1 - 14           # (인) 가운데쯤
        self.draw_seal(c, sx, y - 2)

    def draw_seal(self, c, x, y, r=30):
        """빨간 원형 도장 : 테두리 2겹 + 가운데 4글자를 2 x 2 로 (오른쪽 줄부터 위에서 아래로 읽는다)"""
        red = "#d01818"
        c.create_oval(x - r, y - r, x + r, y + r, outline=red, width=3)
        c.create_oval(x - r + 4, y - r + 4, x + r - 4, y + r - 4, outline=red, width=1)
        f = ("맑은 고딕", -15, "bold")  # 픽셀 단위 : 도장 크기에 맞춤
        for ch, dx, dy in [("황", 10, -10), ("광", 10, 10), ("일", -10, -10), ("인", -10, 10)]:
            c.create_text(x + dx, y + dy, text=ch, font=f, fill=red)

    # ── CCTV 그림 ───────────────────────────────────
    def draw_scene(self):
        """옆에서 본 위병소 : 왼쪽에서 차가 초음파 거리만큼 다가온다"""
        c = self.scene
        c.delete("all")
        W = int(c.winfo_width()) or 520
        H = int(c.cget("height"))
        ground = H - 45  # 땅 높이

        # 하늘 · 길 (야간모드면 어둡게)
        c.create_rectangle(0, 0, W, ground, fill="#0c1430" if self.night else "#cfe6f7", width=0)
        c.create_rectangle(0, ground, W, H, fill="#5a5a5a", width=0)
        for x in range(0, W, 40):
            c.create_line(x, ground + 22, x + 20, ground + 22, fill="#e0e0e0", width=2)

        # 위병소 건물 (오른쪽)
        bx = W - 95
        c.create_rectangle(bx, ground - 85, W - 12, ground, fill="#c8b08a", outline="#6b5a3a", width=2)
        c.create_polygon(bx - 8, ground - 85, W - 4, ground - 85, W - 30, ground - 105, bx + 18, ground - 105,
                         fill="#7a3a2a", outline="#4a2010")
        c.create_rectangle(bx + 12, ground - 70, bx + 42, ground - 45,
                           fill="#ffe080" if self.night else "#a0d0f0", outline="#555")
        c.create_text((bx + W - 12) / 2 + 12, ground - 20, text="위병소", font=("맑은 고딕", 10, "bold"))
        if self.senior >= 0:  # 선임 수면 중 : 위병소 위에 Zzz (흔들리듯 깜박)
            zz = "Zzz" if int(time.time() * 2) % 2 else "Zz"
            c.create_text(W - 30, ground - 112, text=zz, fill="#4060ff", font=("맑은 고딕", 14, "bold italic"))

        # 탐조등 불빛 (야간)
        if self.night:
            c.create_polygon(bx, ground - 78, bx - 220, ground, bx - 60, ground, fill="#fff6b0", outline="",
                             stipple="gray50")

        # 차단기 : 기둥 + 막대 (닫힘 = 가로, 열림 = 세로)
        pivot_x = bx - 14
        arm_len = 70
        c.create_rectangle(pivot_x - 5, ground - 38, pivot_x + 5, ground, fill="#888", outline="#333")
        if self.gate_open:
            ends = (pivot_x, ground - 34, pivot_x, ground - 34 - arm_len)
        else:
            ends = (pivot_x, ground - 34, pivot_x - arm_len, ground - 34)
        c.create_line(*ends, fill="#d00000", width=7)
        c.create_line(*ends, fill="#ffffff", width=7, dash=(8, 8))

        # 정지선 : 차단기 막대 끝보다 조금 앞
        stop_x = pivot_x - arm_len - 12
        c.create_line(stop_x, ground + 2, stop_x, H, fill="white", width=4)
        c.create_text(stop_x, H - 6, text="정지선", fill="white", font=("맑은 고딕", 8))

        # 차 : 앞범퍼 x 위치 = 거리 (FAR_CM 이면 화면 왼쪽 끝, STOP_CM 이면 정지선)
        if self.car_visible():
            now = time.time()
            dt, self.t_frame = now - self.t_frame, now
            if self.car_target is None:
                self.car_target = self.scene_d = self.far_cm
            step = (self.car_target - self.scene_d) * 0.2           # 부드럽게 따라가기
            limit = CAR_MAX_SPEED * min(dt, 0.2)                     # ③ 속도 제한
            self.scene_d += max(-limit, min(limit, step))
            d = min(max(self.scene_d, 0), self.far_cm + 10)
            px_per_cm = (stop_x - 40) / (self.far_cm - STOP_CM)
            fx = stop_x - (d - STOP_CM) * px_per_cm  # 앞범퍼
            col = self.car["color"]
            c.create_rectangle(fx - 100, ground - 32, fx, ground - 10, fill=col, outline="#111", width=2)  # 몸통
            c.create_polygon(fx - 78, ground - 32, fx - 66, ground - 52, fx - 26, ground - 52, fx - 14, ground - 32,
                             fill=col, outline="#111", width=2)                                          # 지붕
            c.create_polygon(fx - 62, ground - 34, fx - 54, ground - 48, fx - 30, ground - 48, fx - 20, ground - 34,
                             fill="#9fc8e8", outline="#333")                                             # 창문
            for wx in (fx - 78, fx - 24):                                                                # 바퀴
                c.create_oval(wx - 11, ground - 20, wx + 11, ground + 2, fill="#222", outline="#000")
                c.create_oval(wx - 4, ground - 13, wx + 4, ground - 5, fill="#999", outline="")
            c.create_oval(fx - 6, ground - 28, fx, ground - 20, fill="#fff8a0", outline="")             # 전조등
            c.create_text(fx - 50, ground - 64, text=f"{self.dist} cm", font=("맑은 고딕", 10, "bold"),
                          fill="white" if self.night else "#003")

        # 번호판 판독 창 (왼쪽 위) : 가까이 와야 읽힌다
        c.create_rectangle(8, 8, 220, 62, fill="#101010", outline="#00c000", width=2)
        c.create_text(14, 16, text="번호판 판독", fill="#00e000", anchor="w", font=("맑은 고딕", 8))
        if not self.car_visible():
            c.create_text(114, 40, text="차량 없음", fill="#808080", font=("맑은 고딕", 11))
        elif self.state == "PASS":
            pass  # 처리 끝, 돌아가는 중 : 비워 둔다
        elif self.plate_readable():
            draw_plate(c, 114, 40, self.car["plate"], self.car["style"], size=13)
        else:
            c.create_text(114, 40, text=f"판독 불가 ({READ_CM}cm 안으로)", fill="#c0c0c0",
                          font=("맑은 고딕", 10))

        # CCTV 글자 칸의 '차량' 줄
        if not self.car_visible() or self.state == "PASS":
            self.vars["car"].set("-")
        elif self.plate_readable():
            self.vars["car"].set(f"#{self.car['id']} {self.car['plate']}")
        else:
            self.vars["car"].set(f"#{self.car['id']} 번호판 판독 중")

    # ── 신호등 · 무전기 ─────────────────────────────────
    def draw_panel(self):
        c = self.panel
        c.delete("all")
        W = int(c.winfo_width()) or 520

        # 신호등 : 가로형 함 + 등 3개. 점멸 모드는 PC 시계로 깜박인다
        r, y, g, blink, text = LIGHT_INFO.get(self.light_mode, LIGHT_INFO[0])
        if blink and int(time.time() * 1000 / blink) % 2:
            r = y = g = 0
        if time.time() < self.fire_until:  # 사격 번쩍임
            r = y = g = 1
        c.create_rectangle(10, 10, 160, 62, fill="#202020", outline="#000", width=2)
        for i, (on, lit, dark) in enumerate([(r, "#ff2a2a", "#4a1010"), (y, "#ffd21a", "#4a4010"),
                                             (g, "#22dd44", "#104a18")]):
            x = 35 + i * 50
            c.create_oval(x - 20, 16, x + 20, 56, fill=lit if on else dark, outline="#000")
        # 무전기 액정 위치를 먼저 정하고, 신호등 글은 그 왼쪽 빈칸 안에서 줄바꿈
        lx = W - 250
        c.create_text(170, 36, text=text, anchor="w", font=("맑은 고딕", -14, "bold"), width=lx - 180)

        # 무전기 액정 : 지금 주파수만 띄운다 (채널 번호 · 부서는 숨김 -> CEOI 에서 찾아야 한다)
        #   글자 크기는 음수 = 픽셀 단위 (화면 배율과 상관없이 액정 안에 맞게)
        c.create_rectangle(lx, 8, W - 8, 66, fill="#9bbc0f", outline="#333", width=3)
        c.create_text(lx + 8, 16, text="VHF", anchor="w", font=("Consolas", -11, "bold"), fill="#306230")
        f_now = self.freq_now()
        mid = (lx + W - 8) / 2
        if f_now is None:
            c.create_text(mid, 40, text="--.-- MHz", font=("Consolas", -26, "bold"), fill="#0f380f")
            return
        c.create_text(mid + 24, 40, text=f"{f_now:.2f}", anchor="e", font=("Consolas", -32, "bold"), fill="#0f380f")
        c.create_text(mid + 30, 46, text="MHz", anchor="w", font=("Consolas", -14, "bold"), fill="#0f380f")

    def draw_graph(self):
        c = self.graph
        c.delete("all")
        w = int(c.winfo_width()) or 520
        h = int(c.cget("height"))
        lo, hi = 15.0, 50.0  # 그래프 세로 범위 (℃)
        for th, color in [(27, "#e0c000"), (32, "#ff8000"), (41, "#ff0000")]:  # 단계 기준선
            y = h - (th - lo) / (hi - lo) * h
            c.create_line(0, y, w, y, fill=color, dash=(3, 3))
            c.create_text(4, y - 6, text=f"{th}", anchor="w", fill=color)
        if len(self.heat_hist) < 2:
            return
        pts = []
        for i, v in enumerate(self.heat_hist):
            x = i * w / (HEAT_POINTS - 1)
            y = h - (min(max(v, lo), hi) - lo) / (hi - lo) * h
            pts += [x, y]
        c.create_line(*pts, fill="#0060c0", width=2)

    # ── 주기 작업 ────────────────────────────────────
    def tick(self):
        failed = self.link.poll()
        for name in failed:
            self.write_log(f"[오류] {name} 응답 없음 (3번 재전송 실패)")
            self.link_lbl.config(text="연결 오류", foreground="red")
        if self.link.ser and time.time() - self.last_ping >= PING_SEC:
            self.last_ping = time.time()
            self.link.send("PING")
        self.draw_scene()  # 50ms 마다 CCTV 그림 갱신 (차가 부드럽게 움직이게)
        self.draw_panel()  # 신호등 점멸, 무전기 주파수
        self.root.after(50, self.tick)


def main():
    if serial is None:
        print("pyserial 이 필요합니다 :  py -m pip install pyserial")
        return
    os.chdir(os.path.dirname(os.path.abspath(__file__)))  # logs 폴더를 이 파일 옆에 만든다
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
