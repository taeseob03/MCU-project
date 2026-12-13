"""
위병소 근무 시뮬레이터 - PC 상황실 프로그램 (Python + tkinter + pyserial)

UNO 와 UART 9600bps 8N1 로 통신한다.
  패킷 : $<종류>[,필드...]*<체크섬>\\n   체크섬 = '$' 와 '*' 사이 바이트 XOR (16진 2자리)

하는 일 (정리 문서 7장)
  - CCTV 화면 : 차량 정보(별, 종류), 근무 상태, 거리, 현재 무전 채널, 온열지수 그래프, HP, 점수
  - 근무 시작 : 오늘의 채널표 무작위 생성 -> CHTBL, 장성 방문 명단 -> GEN, START
  - 방문 차량 승인 / 거부 (VISIT), 탐조등 원격 제어 (LIGHT)
  - 교관 모드 : 차량 강제 출현 (SPAWN), 가상 온습도 (SIM)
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
from tkinter import messagebox, ttk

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
CAR_KO = {"G": "장성 차량", "U": "부대 차량", "V": "방문 차량", "S": "거동수상 차량", "F": "장성 차량(?)"}
STATE_KO = {"STOP": "근무 전", "IDLE": "차량 대기", "APPR": "차량 접근", "HOLD": "정지선 대기",
            "PASS": "처리 완료", "PAUSE": "근무 중지", "LINK": "통신 두절", "OVER": "근무 종료"}
HEAT_KO = ["정상", "주의", "경고", "위험"]
JUDGE_KO = {"OK": "정상 처리", "LATE": "지연", "BLOCKGEN": "장성 차단", "NOSALUTE": "경례 누락",
            "NOREPORT": "보고 누락", "BADCH": "틀린 채널", "BREACH": "돌파 · 수상 차량 통과",
            "FAKE": "사칭 차량 통과", "EARLYFIRE": "절차 위반 사격", "OVERKILL": "과잉 대응",
            "CHECKSKIP": "검문 생략", "FRIENDLY": "아군 사격"}
ERR_KO = {"1": "체크섬", "2": "없는 명령", "3": "인자 오류", "4": "지금 상태에서 불가", "5": "패킷 너무 김"}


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
        rows = [("state", "근무 상태"), ("car", "차량"), ("dist", "거리"), ("ch", "무전 채널"),
                ("temp", "온도 / 습도"), ("heat", "열지수"), ("hp", "HP"), ("score", "점수")]
        for i, (key, text) in enumerate(rows):
            ttk.Label(cctv, text=text).grid(row=i, column=0, sticky="w")
            v = tk.StringVar(value="-")
            ttk.Label(cctv, textvariable=v, font=("맑은 고딕", 11, "bold")).grid(row=i, column=1, sticky="w", padx=6)
            self.vars[key] = v
        self.hp_bar = ttk.Progressbar(cctv, maximum=16, length=200)
        self.hp_bar.grid(row=len(rows), column=0, columnspan=2, pady=4, sticky="we")

        # 오늘의 채널표 · 방문 명단 (PC 화면에만 보인다)
        today = ttk.LabelFrame(left, text="오늘의 채널표 / 장성 방문 명단", padding=6)
        today.pack(fill="x", pady=6)
        self.today_lbl = ttk.Label(today, text="근무 시작 전", justify="left")
        self.today_lbl.pack(anchor="w")

        # 근무
        duty = ttk.LabelFrame(left, text="근무", padding=6)
        duty.pack(fill="x")
        ttk.Button(duty, text="근무 시작", command=self.start_duty).pack(side="left")
        ttk.Button(duty, text="근무 종료", command=lambda: self.send("STOP")).pack(side="left", padx=4)

        # 방문 승인
        visit = ttk.LabelFrame(left, text="방문 차량 확인 요청", padding=6)
        visit.pack(fill="x", pady=6)
        self.visit_lbl = ttk.Label(visit, text="요청 없음")
        self.visit_lbl.pack(anchor="w")
        vb = ttk.Frame(visit)
        vb.pack(anchor="w")
        self.visit_ok = ttk.Button(vb, text="승인", state="disabled", command=lambda: self.answer_visit(1))
        self.visit_ok.pack(side="left")
        self.visit_no = ttk.Button(vb, text="거부", state="disabled", command=lambda: self.answer_visit(0))
        self.visit_no.pack(side="left", padx=4)

        # 교관 모드
        teach = ttk.LabelFrame(left, text="교관 모드", padding=6)
        teach.pack(fill="x")
        sp = ttk.Frame(teach)
        sp.pack(anchor="w")
        ttk.Label(sp, text="다음 차량").pack(side="left")
        for k in ["G", "U", "V", "SC", "SR", "F"]:
            ttk.Button(sp, text=k, width=3, command=lambda k=k: self.send(f"SPAWN,{k}")).pack(side="left")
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

        # 열지수 그래프
        gf = ttk.LabelFrame(right, text="열지수 (최근 1분)", padding=4)
        gf.pack(fill="x")
        self.graph = tk.Canvas(gf, width=520, height=120, bg="white")
        self.graph.pack(fill="x")

        # 근무일지
        lf = ttk.LabelFrame(right, text="근무일지", padding=4)
        lf.pack(fill="both", expand=True, pady=(6, 0))
        self.log = tk.Text(lf, width=70, height=24, state="disabled", font=("맑은 고딕", 9))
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

    def send(self, body, track=True):
        if not self.link.send(body, track):
            self.write_log("[PC] 연결되지 않았습니다")

    # ── 근무 시작 : 채널표 · 명단 만들어 보내기 ───────────
    def start_duty(self):
        chans = random.sample(range(1, 9), 4)  # 1 ~ 8 중 서로 다른 4개
        self.chtbl = dict(zip(DEPTS, chans))
        self.gen_list = sorted(random.sample(range(1, 5), random.randint(1, 2)))
        self.today_lbl.config(text="\n".join(f"{DEPT_KO[d]} : CH{self.chtbl[d]}" for d in DEPTS)
                              + "\n장성 방문 명단 : " + ", ".join(f"별 {s}개" for s in self.gen_list))
        self.fire_log.clear()
        self.open_logfile()
        self.send("CHTBL," + ",".join(str(c) for c in chans))
        self.send("GEN," + ",".join(str(s) for s in self.gen_list))
        self.send("START")
        self.write_log("[PC] 근무 시작 : 채널표 " + str(self.chtbl) + " / 명단 " + str(self.gen_list))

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
        if kind == "STAT" and len(f) == 10:
            self.on_stat(f)
        elif kind == "PONG":
            self.link.ack("PING")
            self.link_lbl.config(text=f"{self.port_box.get()} 연결됨", foreground="green")
        elif kind == "OK" and len(f) >= 2:
            self.link.ack(f[1])
        elif kind == "ERR" and len(f) >= 3:
            self.link.ack(f[2])
            self.write_log(f"[오류] {f[2]} : {ERR_KO.get(f[1], f[1])}")
        elif kind == "EVT" and len(f) >= 2:
            self.on_event(f[1], f[2:])

    def on_stat(self, f):
        _, state, dist, t, h, hi, lvl, ch, hp, score = f
        self.vars["state"].set(STATE_KO.get(state, state))
        self.vars["dist"].set(f"{dist} cm" if dist != "-1" else "-")
        dept = next((DEPT_KO[d] for d, c in self.chtbl.items() if str(c) == ch), "")
        self.vars["ch"].set(f"CH{ch}  {dept}")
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
            self.car = {"id": cid, "kind": kind, "stars": stars, "challenges": [], "t0": time.time()}
            text = CAR_KO.get(kind, kind)
            if stars:
                listed = "명단 있음" if stars in self.gen_list else "명단 없음!"
                text += f"  별 {stars}개 ({listed})"
            self.vars["car"].set(f"#{cid} {text}")
            self.write_log(f"[차량] #{cid} {text} 출현")
        elif ev == "GATE":
            msg = "개방" if a[0] == "1" else "차단"
            if a[0] == "1" and a[1] != "0":
                msg += f" (반응 {int(a[1]) / 1000:.2f}초)"
            self.write_log(f"[차단기] {msg}")
        elif ev == "SALUTE":
            self.write_log(f"[경례] 출현 {int(a[0]) / 1000:.2f}초 뒤")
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
        elif ev == "RADIO":
            self.write_log(f"[무전] CH{a[0]} -> {DEPT_KO.get(a[1], a[1])}")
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
            if self.fire_log and self.car and self.car["kind"] == "S":
                self.write_fire_report(cid, res)
            self.visit_ok.config(state="disabled")
            self.visit_no.config(state="disabled")
            self.visit_lbl.config(text="요청 없음")
        elif ev == "HP":
            self.write_log(f"[HP] {a[0]} 칸 남음")
        elif ev == "HEAT":
            lv = int(a[0])
            self.write_log(f"[온열] {HEAT_KO[min(lv, 3)]} 단계" + (" - 의무대에 교대 요청!" if lv >= 2 else ""))
        elif ev == "NIGHT":
            self.write_log("[야간] 야간모드 " + ("시작 (탐조등 ON)" if a[0] == "1" else "해제"))
        elif ev == "OVER":
            self.write_log(f"[근무 종료] 최종 점수 {a[0]}")
            messagebox.showinfo("근무 종료", f"근무 종료\n최종 점수 : {a[0]}\n근무일지는 logs 폴더에 저장됩니다.")
            if self.log_file:
                self.log_file.close()
                self.log_file = None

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
