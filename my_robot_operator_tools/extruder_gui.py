"""압출기 수동 제어 GUI (펌웨어 v2 프로토콜).

v1(A/B/C 3채널 + INTERVAL_US)에서 완전히 갈아엎었다. v2는 1채널이고
속도 단위가 steps/s(RATE)이며, 정량 압출(MOVE)과 시리얼 워치독이 있다.
프로토콜 상세: cubemars_ros2_control/firmware/EXTRUDER_V2_NOTES.md

주의: 이 GUI가 보내는 명령은 실제로 모터를 돌린다. 압출기 전원이 들어와 있으면
재료가 나온다. 큰 STOP 버튼이 즉시정지(램프 없음)다.
"""

import time
import tkinter as tk
from tkinter import messagebox, ttk

import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String


COMMAND_TOPIC = "/extruder/command"
STATUS_TOPIC = "/extruder/status"

SPIN_PERIOD_MS = 50           # ROS 콜백 처리 주기
SPIN_BATCH = 20               # 한 틱에 처리할 콜백 최대 개수

# 스크류 압출은 저속이라 기본값을 낮게 잡는다. 마이크로스텝 8배 기준
# 1600 steps/s = 60rpm.
DEFAULT_RATE = 800
DEFAULT_MOVE_STEPS = 1600     # 8배 설정에서 정확히 1바퀴
DEFAULT_DIRECTION = 1         # 1 = 소재를 미는(압출) 방향 — 2026-08-05 실측
MAX_RATE = 20000              # 펌웨어 상한과 동일

# 상태 수신이 이보다 오래 끊기면 브릿지가 죽은 것으로 본다.
STATUS_TIMEOUT_SEC = 3.0


class ExtruderGui:
    def __init__(self, root, node):
        self.root = root
        self.node = node
        # 실행자를 한 번만 만들어 재사용 (rclpy.spin_once는 호출마다 새로 만든다)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(node)
        self.command_pub = node.create_publisher(String, COMMAND_TOPIC, 10)
        self.status_sub = node.create_subscription(
            String, STATUS_TOPIC, self._status_callback, 10
        )

        self.root.title("Extruder Control (v2)")
        self.root.geometry("560x520")
        self.root.minsize(520, 480)

        self.rate_var = tk.IntVar(value=DEFAULT_RATE)
        self.move_steps_var = tk.IntVar(value=DEFAULT_MOVE_STEPS)
        self.direction_var = tk.IntVar(value=DEFAULT_DIRECTION)

        self.link_var = tk.StringVar(value="브릿지: 응답 없음")
        self.run_var = tk.StringVar(value="정지")
        self.state_rate_var = tk.StringVar(value="-")
        self.pos_var = tk.StringVar(value="-")
        self.wd_var = tk.StringVar(value="-")
        self.last_tx_var = tk.StringVar(value="TX: -")
        self.last_rx_var = tk.StringVar(value="RX: -")

        self._last_status_time = 0.0
        self._running = False

        self._build_ui()
        self.root.after(300, self.request_status)
        self._spin_ros()
        self._tick_link()

    # ── UI ────────────────────────────────────────────────────────
    def _build_ui(self):
        frame = ttk.Frame(self.root, padding=16)
        frame.pack(fill="both", expand=True)

        title_row = ttk.Frame(frame)
        title_row.pack(fill="x")
        ttk.Label(
            title_row, text="Extruder Control", font=("Sans", 15, "bold")
        ).pack(side="left")
        stop_btn = tk.Button(
            title_row,
            text="STOP",
            command=self.emergency_stop,
            bg="#c62828",
            fg="white",
            font=("Sans", 12, "bold"),
            relief="raised",
        )
        stop_btn.pack(side="right", ipadx=18, ipady=6)

        ttk.Label(
            frame,
            text="Robot Launch(또는 extruder.launch.py)가 떠 있어야 명령이 전달됩니다. "
                 "STOP은 램프 없이 즉시 정지합니다.",
            foreground="#555555",
            wraplength=510,
        ).pack(anchor="w", pady=(8, 10))

        # ── 상태 ──
        state_box = ttk.LabelFrame(frame, text="상태", padding=10)
        state_box.pack(fill="x")

        row = ttk.Frame(state_box)
        row.pack(fill="x")
        self.link_label = ttk.Label(row, textvariable=self.link_var, width=22)
        self.link_label.pack(side="left")
        ttk.Label(row, text="  압출:").pack(side="left")
        self.run_label = ttk.Label(
            row, textvariable=self.run_var, font=("Sans", 11, "bold"), width=8
        )
        self.run_label.pack(side="left")

        row2 = ttk.Frame(state_box)
        row2.pack(fill="x", pady=(6, 0))
        ttk.Label(row2, text="현재 레이트:").pack(side="left")
        ttk.Label(row2, textvariable=self.state_rate_var, width=10).pack(side="left")
        ttk.Label(row2, text="스텝 위치:").pack(side="left")
        ttk.Label(row2, textvariable=self.pos_var, width=12).pack(side="left")
        ttk.Label(row2, text="워치독:").pack(side="left")
        ttk.Label(row2, textvariable=self.wd_var, width=10).pack(side="left")

        # ── 연속 압출 ──
        rate_box = ttk.LabelFrame(frame, text="연속 압출 (RATE)", padding=10)
        rate_box.pack(fill="x", pady=(12, 0))

        slider_row = ttk.Frame(rate_box)
        slider_row.pack(fill="x")
        ttk.Scale(
            slider_row,
            from_=0,
            to=4000,
            orient="horizontal",
            command=self._on_slider,
        ).pack(side="left", fill="x", expand=True)
        ttk.Spinbox(
            slider_row,
            from_=0,
            to=MAX_RATE,
            increment=50,
            textvariable=self.rate_var,
            width=8,
        ).pack(side="left", padx=(8, 0))
        ttk.Label(slider_row, text="steps/s").pack(side="left", padx=(4, 0))

        btn_row = ttk.Frame(rate_box)
        btn_row.pack(fill="x", pady=(8, 0))
        ttk.Button(btn_row, text="START", command=self.start_rate, width=10).pack(
            side="left"
        )
        ttk.Button(btn_row, text="정지", command=self.stop_rate, width=10).pack(
            side="left", padx=(6, 0)
        )
        ttk.Button(
            btn_row, text="적용 (회전 중 속도 변경)", command=self.apply_rate
        ).pack(side="left", padx=(6, 0))

        self.rpm_var = tk.StringVar(value="")
        ttk.Label(rate_box, textvariable=self.rpm_var, foreground="#555555").pack(
            anchor="w", pady=(6, 0)
        )
        self._update_rpm_hint()

        # ── 정량 압출 ──
        move_box = ttk.LabelFrame(frame, text="정량 압출 (MOVE) — prime / 퍼지", padding=10)
        move_box.pack(fill="x", pady=(12, 0))

        move_row = ttk.Frame(move_box)
        move_row.pack(fill="x")
        ttk.Label(move_row, text="스텝").pack(side="left")
        ttk.Spinbox(
            move_row,
            from_=1,
            to=1000000,
            increment=100,
            textvariable=self.move_steps_var,
            width=10,
        ).pack(side="left", padx=(4, 8))
        ttk.Button(move_row, text="MOVE", command=self.send_move, width=10).pack(
            side="left"
        )
        ttk.Button(
            move_row, text="1바퀴 (1600)", command=lambda: self.send_move(1600)
        ).pack(side="left", padx=(6, 0))
        ttk.Label(
            move_box,
            text="지정한 스텝만큼만 돌고 스스로 멈춥니다. 위 레이트 값으로 회전합니다.",
            foreground="#555555",
        ).pack(anchor="w", pady=(6, 0))

        # ── 방향 ──
        dir_box = ttk.LabelFrame(frame, text="방향", padding=10)
        dir_box.pack(fill="x", pady=(12, 0))
        ttk.Radiobutton(
            dir_box,
            text="1 = 압출 (미는 방향)",
            variable=self.direction_var,
            value=1,
            command=self.set_direction,
        ).pack(side="left")
        ttk.Radiobutton(
            dir_box,
            text="0 = 역방향",
            variable=self.direction_var,
            value=0,
            command=self.set_direction,
        ).pack(side="left", padx=(12, 0))
        ttk.Label(
            dir_box,
            text="회전 중에는 바꿀 수 없습니다 (먼저 정지).",
            foreground="#555555",
        ).pack(side="left", padx=(16, 0))

        # ── 시리얼 로그 ──
        log_box = ttk.LabelFrame(frame, text="시리얼", padding=10)
        log_box.pack(fill="x", pady=(12, 0))
        ttk.Button(log_box, text="STATUS 요청", command=self.request_status).pack(
            anchor="w"
        )
        ttk.Label(log_box, textvariable=self.last_tx_var).pack(anchor="w", pady=(6, 0))
        ttk.Label(log_box, textvariable=self.last_rx_var, wraplength=500).pack(
            anchor="w", pady=(2, 0)
        )

    # ── ROS ───────────────────────────────────────────────────────
    def _spin_ros(self):
        # spin_once는 콜백을 하나만 처리한다. 브릿지 재연결 직후처럼 STATE/응답이
        # 몰려 들어오면 50ms에 하나씩으로는 큐가 밀려 표시가 실제보다 뒤처진다.
        for _ in range(SPIN_BATCH):
            self.executor.spin_once(timeout_sec=0.0)
        self.root.after(SPIN_PERIOD_MS, self._spin_ros)

    def _publish(self, line):
        msg = String()
        msg.data = line
        self.command_pub.publish(msg)
        self.last_tx_var.set(f"TX: {line}")

    def _status_callback(self, msg):
        line = msg.data.strip()
        self._last_status_time = time.time()

        # STATE는 브릿지 하트비트라 초당 여러 번 온다 — 표시만 갱신하고 로그엔 안 남김.
        if line.startswith("STATE"):
            self._parse_state(line)
            return

        self.last_rx_var.set(f"RX: {time.strftime('%H:%M:%S')}  {line}")
        if line == "WD STOP":
            messagebox.showwarning(
                "워치독",
                "시리얼 두절로 압출이 자동 정지했습니다.\n"
                "브릿지 노드나 USB 연결을 확인하세요.",
            )

    def _parse_state(self, line):
        state = {}
        for part in line.split()[1:]:
            if "=" in part:
                key, value = part.split("=", 1)
                state[key] = value

        self._running = state.get("RUN") == "1"
        self.run_var.set("회전 중" if self._running else "정지")
        self.run_label.configure(foreground="#c62828" if self._running else "#000000")

        if "RATE" in state:
            self.state_rate_var.set(f"{state['RATE']} st/s")
        if "POS" in state:
            self.pos_var.set(state["POS"])
        if "WD" in state:
            wd = state["WD"]
            self.wd_var.set("꺼짐" if wd == "0" else f"{wd} ms")
        if "DIR" in state and not self._running:
            self.direction_var.set(1 if state["DIR"] == "1" else 0)

    def _tick_link(self):
        alive = (time.time() - self._last_status_time) < STATUS_TIMEOUT_SEC
        if alive:
            self.link_var.set("브릿지: 정상")
            self.link_label.configure(foreground="#2e7d32")
        else:
            self.link_var.set("브릿지: 응답 없음")
            self.link_label.configure(foreground="#c62828")
            self.run_var.set("불명")
            self.run_label.configure(foreground="#888888")
        self.root.after(500, self._tick_link)

    # ── 명령 ──────────────────────────────────────────────────────
    def _read_rate(self):
        try:
            rate = int(self.rate_var.get())
        except (tk.TclError, ValueError):
            messagebox.showwarning("레이트", "레이트는 정수여야 합니다.")
            return None
        if rate < 0 or rate > MAX_RATE:
            messagebox.showwarning("레이트", f"레이트는 0 ~ {MAX_RATE} 범위입니다.")
            return None
        return rate

    def _on_slider(self, value):
        self.rate_var.set(int(float(value)))
        self._update_rpm_hint()

    def _update_rpm_hint(self):
        try:
            rate = int(self.rate_var.get())
        except (tk.TclError, ValueError):
            return
        rpm = rate / 1600.0 * 60.0    # 마이크로스텝 8배 = 1600 pulse/rev
        self.rpm_var.set(f"≈ {rpm:.1f} rpm (마이크로스텝 8배 기준)")

    def start_rate(self):
        rate = self._read_rate()
        if rate is None:
            return
        if rate == 0:
            messagebox.showinfo("레이트", "레이트가 0이라 회전하지 않습니다.")
            return
        self._publish(f"RATE {rate}")

    def apply_rate(self):
        self.start_rate()

    def stop_rate(self):
        self._publish("RATE 0")

    def emergency_stop(self):
        self._publish("STOP")

    def send_move(self, steps=None):
        if steps is None:
            try:
                steps = int(self.move_steps_var.get())
            except (tk.TclError, ValueError):
                messagebox.showwarning("MOVE", "스텝 수는 정수여야 합니다.")
                return
        if steps <= 0:
            messagebox.showwarning("MOVE", "스텝 수는 1 이상이어야 합니다.")
            return
        rate = self._read_rate()
        if rate is None:
            return
        if rate == 0:
            messagebox.showwarning("MOVE", "레이트가 0이면 움직이지 않습니다.")
            return
        self._publish(f"MOVE {steps} {rate}")

    def set_direction(self):
        if self._running:
            messagebox.showwarning("방향", "회전 중에는 방향을 바꿀 수 없습니다. 먼저 정지하세요.")
            return
        self._publish(f"DIR {int(self.direction_var.get())}")

    def request_status(self):
        self._publish("STATUS")


def main():
    rclpy.init()
    node = rclpy.create_node("extruder_gui")
    root = tk.Tk()
    try:
        ExtruderGui(root, node)
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
