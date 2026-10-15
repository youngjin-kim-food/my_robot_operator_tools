#!/usr/bin/env python3
"""[Bed Free OFF] 홀드 먼저 + 장시간 가동 경고 시험 (로봇·화면·ROS 통신 불필요).

왜 (2026-10-15, experiment_records/20261015_can_uncommanded_motion/FINDINGS.md):
  Bed Free OFF 순간 팔이 이전 자세로 1.6~4.5 초 되돌아갔다 (46/46). 하드웨어의 cmd_=pos_
  동기화를 JTC 가 다음 주기에 덮어쓰기 때문이다. 그래서 OFF 전에 JTC 홀드 점을 지금 자세로
  바꾼다. 여기서 못 박는 것:
  1. 홀드 goal = 지금 자세 한 점, 관절 이름 6개, 0.3 초
  2. 순서: goal 수락 -> 궤적 끝(0.3 s) 뒤에 OFF 발행. 수락 전에는 절대 OFF 안 보냄
  3. 거부/응답 없음/관절 상태 없음 -> 사람에게 묻고(기본값 '아니오'), [아니오]면 OFF 안 보냄
  4. JTC 가 궤적을 내보내는 중이면 홀드 goal 을 안 보낸다 (돌던 궤적을 끊지 않게).
     예전엔 토픽 값을 기억해서 판단했는데 터미널 1회 발행 ON 을 런처가 ~8% 놓쳐 틀렸다
  5. 3초 타임아웃 뒤 늦게 온 수락은 무시 (OFF 두 번 안 보냄)
  6. OFF 직전 팔이 홀드 점에서 0.5° 넘게 움직였으면 홀드를 다시 맞춘다 (최대 2번)
  7. [Bed Free ON] 도 런처 퍼블리셔로 직접. 진행 중인 OFF 순서는 무효로 (늦은 OFF 로 팔이 굳지 않게)
  8. 하드웨어 한계(xacro min/max) 밖이면 OFF 보류, 0.5° 이하 걸침은 한계로 잘라 홀드
  9. 재시도 전 JTC reference 가 우리 홀드가 아니면(다른 궤적) 재시도 없이 OFF
  10. goal 전송 예외 -> 상태 정리 후 물어봄
  11. 가동 경고: 모터 전원 기준 48 h 주황, 60 h 빨강, 시간은 내림, 모르면 주황
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from my_robot_operator_tools import launcher_gui as L  # noqa: E402

OK = FAIL = 0


def check(name, cond, extra=""):
    global OK, FAIL
    if cond:
        OK += 1
        print(f"  [OK]   {name}" + (f"  {extra}" if extra else ""))
    else:
        FAIL += 1
        print(f"  [FAIL] {name}" + (f"  {extra}" if extra else ""))


print("1. 홀드 goal")
q = [0.1, -0.5, 1.0, 0.2, 0.3, -0.1]
g = L.build_hold_goal(q)
pts = g.trajectory.points
check("한 점", len(pts) == 1)
check("지금 자세 그대로", list(pts[0].positions) == q)
check("관절 이름 6개 순서대로", list(g.trajectory.joint_names) == L.JOINT_NAMES)
t = pts[0].time_from_start.sec + pts[0].time_from_start.nanosec * 1e-9
check("0.3 초", abs(t - 0.3) < 1e-9, f"{t}")


class Var:
    def __init__(self):
        self.v = ""

    def set(self, v):
        self.v = v

    def get(self):
        return self.v


class Root:
    """after() 를 기록만 하고, run() 이 시간 순서대로 실행한다."""

    def __init__(self):
        self.now = 0
        self.q = []

    def after(self, ms, fn):
        self.q.append((self.now + ms, len(self.q), fn))

    def run(self, until_ms):
        while True:
            due = sorted(x for x in self.q if x[0] <= until_ms)
            if not due:
                self.now = until_ms
                return
            item = due[0]
            self.q.remove(item)
            self.now = item[0]
            item[2]()


class Fut:
    def __init__(self):
        self.cbs = []
        self.value = None

    def add_done_callback(self, cb):
        self.cbs.append(cb)

    def resolve(self, value):
        self.value = value
        for cb in self.cbs:
            cb(self)

    def result(self):
        return self.value


class GH:
    def __init__(self, accepted):
        self.accepted = accepted


class Client:
    def __init__(self, ready=True):
        self.ready = ready
        self.sent = []

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal):
        f = Fut()
        self.sent.append((goal, f))
        return f


class Pub:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m.data)


class FakeLauncher:
    pass


for name in ("bed_free_off", "_bedfree_send_hold", "_bedfree_goal_response", "_bedfree_release",
             "_bedfree_timeout", "_bedfree_ask_force", "_publish_bed_free", "bed_free_on",
             "_on_jtc_state", "jtc_executing"):
    setattr(FakeLauncher, name, getattr(L.LauncherGui, name))


def make(ready=True, joints=True):
    f = FakeLauncher()
    f.root = Root()
    f.status_var = Var()
    f.trajectory_client = Client(ready)
    f.bed_free_pub = Pub()
    f.current_joint_positions = list(q) if joints else []
    f.joint_state_ready = (lambda: True) if joints else (lambda: False)
    f._jtc_ref = None
    f._jtc_ref_moved_t = -1e9
    f._bedfree_token = 0
    f._bedfree_state = None
    f._bedfree_goal_pos = None
    f._bedfree_retries = 0
    return f


answers = []
asked = []
ask_opts = []


def fake_ask(title, text, **opts):
    asked.append(text)
    ask_opts.append(opts)
    return answers.pop(0) if answers else False


L.messagebox.askyesno = fake_ask

print("2. 정상 순서")
f = make()
f.bed_free_off()
check("goal 하나 보냄", len(f.trajectory_client.sent) == 1)
check("수락 전엔 OFF 안 보냄", f.bed_free_pub.msgs == [])
goal, fut = f.trajectory_client.sent[0]
check("보낸 goal 이 지금 자세", list(goal.trajectory.points[0].positions) == q)
fut.resolve(GH(True))
f.root.run(0)
check("수락 직후에도 아직 OFF 안 보냄 (궤적 끝 기다림)", f.bed_free_pub.msgs == [])
f.root.run(549)
check("0.55 초 전엔 안 보냄", f.bed_free_pub.msgs == [])
f.root.run(600)
check("궤적 끝난 뒤 OFF 3번", f.bed_free_pub.msgs == [False, False, False])
check("상태 정리 + 완료 문구", f._bedfree_state is None and "완료" in f.status_var.get())
f.root.run(5000)
check("타임아웃이 와도 다시 안 물음/안 보냄", f.bed_free_pub.msgs == [False] * 3 and not asked)

print("3. 거부·응답 없음·상태 없음")
asked.clear()
answers[:] = [False]
f = make()
f.bed_free_off()
f.trajectory_client.sent[0][1].resolve(GH(False))
f.root.run(5000)
check("거부 -> 물어봄", len(asked) == 1 and "거부" in asked[0])
check("[아니오] -> OFF 안 보냄", f.bed_free_pub.msgs == [] and "켜져 있음" in f.status_var.get())

asked.clear()
answers[:] = [True]
f = make()
f.bed_free_off()
f.trajectory_client.sent[0][1].resolve(GH(False))
f.root.run(5000)
check("[예] -> 홀드 없이 OFF", f.bed_free_pub.msgs == [False] * 3)

asked.clear()
answers[:] = [False]
f = make()
f.bed_free_off()
f.root.run(3000)
check("3초 응답 없음 -> 물어봄", len(asked) == 1 and "3초" in asked[0])
f.trajectory_client.sent[0][1].resolve(GH(True))   # 늦게 온 수락
f.root.run(10000)
check("늦게 온 수락은 무시 (OFF 안 보냄)", f.bed_free_pub.msgs == [])

asked.clear()
answers[:] = [False]
f = make(joints=False)
f.bed_free_off()
check("관절 상태 없음 -> goal 없이 물어봄",
      not f.trajectory_client.sent and len(asked) == 1 and "joint_states" in asked[0])

asked.clear()
answers[:] = [False]
f = make(ready=False)
f.bed_free_off()
check("JTC 서버 없음 -> 물어봄", not f.trajectory_client.sent and "JTC" in asked[0])

check("확인창 기본값은 '아니오'", ask_opts and all(o.get("default") == "no" for o in ask_opts))

print("4. 궤적 실행 중 판단 (JTC reference)")


class P:
    def __init__(self, pos):
        self.positions = pos


class St:
    def __init__(self, pos):
        self.reference = P(pos)


f = make()
f._on_jtc_state(St([0.0] * 6))
f._on_jtc_state(St([0.0] * 6))
check("reference 그대로 -> 실행 중 아님", not f.jtc_executing())
f._on_jtc_state(St([0.001] + [0.0] * 5))
check("reference 변함 -> 실행 중", f.jtc_executing())
asked.clear()
f.bed_free_off()
check("실행 중이면 홀드 goal 없이 OFF 만 (돌던 궤적 안 끊음)",
      not f.trajectory_client.sent and f.bed_free_pub.msgs == [False] * 3 and not asked)
f = make()
f.bed_free_off()
check("실행 중 아님(정지·Bed Free 중) -> 홀드 먼저", len(f.trajectory_client.sent) == 1)

print("4b. 누르는 사이 팔이 움직임")
f = make()
f.bed_free_off()
f.trajectory_client.sent[0][1].resolve(GH(True))
f.current_joint_positions = [x + 0.02 for x in q]            # 1.1° 움직임
f.root.run(600)
check("움직였으면 OFF 대신 홀드 다시", f.bed_free_pub.msgs == [] and len(f.trajectory_client.sent) == 2
      and "다시" in f.status_var.get())
check("다시 보낸 goal 은 새 자세", list(f.trajectory_client.sent[1][0].trajectory.points[0].positions)
      == f.current_joint_positions)
f.trajectory_client.sent[1][1].resolve(GH(True))
f.root.run(1200)
check("멈췄으면 그때 OFF", f.bed_free_pub.msgs == [False] * 3)
f = make()
f.bed_free_off()
for k in range(3):
    f.current_joint_positions = [x + 0.02 * (k + 1) for x in q]
    f.trajectory_client.sent[-1][1].resolve(GH(True))
    f.root.run(600 * (k + 1))
check("계속 움직이면 2번 다시 맞춘 뒤 OFF + 경고", len(f.trajectory_client.sent) == 3
      and f.bed_free_pub.msgs == [False] * 3 and "되돌아갈 수 있음" in f.status_var.get(),
      f.status_var.get())

print("4c. Bed Free ON")
f = make()
f.bed_free_on()
check("ON 은 런처 퍼블리셔로 바로 3번", f.bed_free_pub.msgs == [True] * 3 and "받치세요" in f.status_var.get())
f = make()
f.bed_free_off()                                   # OFF 순서 시작 (goal 보냄)
f.bed_free_on()                                    # 그 사이 다시 ON
f.trajectory_client.sent[0][1].resolve(GH(True))   # 늦게 온 수락
f.root.run(5000)
check("OFF 진행 중 ON -> 늦은 OFF 안 나감 (팔이 흐물한 채 유지)", f.bed_free_pub.msgs == [True] * 3,
      str(f.bed_free_pub.msgs))

print("4d. 하드웨어 한계")
import math  # noqa: E402
warned = []
L.messagebox.showwarning = lambda title, text, **k: warned.append(text)
f = make()
f.current_joint_positions = [math.radians(95.0)] + list(q[1:])   # J1 한계 +90 을 5° 넘음
f.bed_free_off()
check("한계 밖 -> goal 없이 보류 + 경고", not f.trajectory_client.sent and warned and "J1" in warned[0]
      and f.bed_free_pub.msgs == [])
check("함수: 넘은 관절과 양", L.hw_clamp_violation([math.radians(95.0)] + [0.0] * 5)[0][0] == 1)
f = make()
f.current_joint_positions = [math.radians(90.3)] + list(q[1:])   # 0.3° 걸침
f.bed_free_off()
g = f.trajectory_client.sent[0][0].trajectory.points[0].positions[0]
check("0.5° 이하 걸침 -> 한계로 잘라서 홀드", abs(math.degrees(g) - 90.0) < 1e-6, f"{math.degrees(g):.2f}")

print("4e. 그사이 다른 궤적이 JTC 를 씀")
f = make()
f.bed_free_off()
f.trajectory_client.sent[0][1].resolve(GH(True))
f.current_joint_positions = [x + 0.02 for x in q]             # 움직인 것처럼 보이지만
f._jtc_ref = [x + 0.1 for x in q]                             # JTC 는 다른 궤적을 내보내는 중
f.root.run(600)
check("재시도 없이 OFF (다른 궤적 안 끊음)", len(f.trajectory_client.sent) == 1
      and f.bed_free_pub.msgs == [False] * 3 and "다른 궤적" in f.status_var.get())

print("4f. goal 전송 예외")


class BadClient(Client):
    def send_goal_async(self, goal):
        raise RuntimeError("client gone")


asked.clear()
answers[:] = [False]
f = make()
f.trajectory_client = BadClient()
f.bed_free_off()
check("예외 -> 상태 정리 + 물어봄", f._bedfree_state is None and asked and "못 보냈" in asked[0])

print("5. 진행 중 두 번 누름")
f = make()
f.bed_free_off()
f.bed_free_off()
check("두 번째는 무시", len(f.trajectory_client.sent) == 1 and "진행 중" in f.status_var.get())

print("6. 가동 경고 (모터 전원 기준)")
check("47 h 없음", L.uptime_banner(47.9) is None)
check("모름 없음", L.uptime_banner(None) is None)
w = L.uptime_banner(50.7)
check("50.7 h 주황, 내림 50", w is not None and w[1] == L.AMBER and "50시간" in w[0] and "모터 전원" in w[0])
check("59.9 h 는 아직 주황이고 '59시간'", L.uptime_banner(59.9)[1] == L.AMBER and "59시간" in L.uptime_banner(59.9)[0])
a = L.uptime_banner(61)
check("61 h 빨강", a is not None and a[1] == L.RED and "68시간" in a[0])
u = L.uptime_banner(0.2, "unknown")
check("모름 -> 짧게 나와도 주황 경고", u is not None and u[1] == L.AMBER and "모름" in u[0])
check("경고 글자는 Tk 안전", all(L.tk_safe_text(x[0]) == x[0] for x in (w, a)))
started = L.ros2_control_started_epoch()
check("기동 시각 조회가 안 죽음", started is None or started > 1.7e9, f"{started}")
h, why, cert = L.motor_power_hours()
check("모터 전원 시계 (cubemars 모듈) 불러짐", h is None or (h >= 0 and cert != "fallback"),
      f"{h} / {why} / {cert}")

print(f"\n{OK}개 통과, {FAIL}개 실패")
sys.exit(1 if FAIL else 0)
