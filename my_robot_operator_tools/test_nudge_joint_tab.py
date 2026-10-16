#!/usr/bin/env python3
"""Jog 창 '툭툭 관절' 탭 배선 시험 (로봇 불필요. 화면은 숨긴 채 쓰고, 화면이 없으면 건너뜀).

왜 (2026-10-16): 관절 버튼은 누르는 즉시 그 관절을 돌린다. 람다 바인딩이 틀리면 J2 를 눌렀는데
J6 이 도는 사고가 난다. 여기서 못 박는 것:
  1. J1~J6 의 [−]/[+] 가 정확히 (그 관절, -1/+1) 로 _nudge_joint 를 부른다
  2. 버튼 글자가 고른 각도를 따라간다 (−2°/+2° -> −5°/+5°)
  3. 옆 범위 글자 = MOTION_LIMITS_DEG (J1 -220° ~ 90°)
  4. 창 전체: 탭 순서 툭툭 관절 / 툭툭 노즐 / Joint / TCP, 처음 보이는 탭은 툭툭 관절
  5. 정지 버튼이 두 툭툭 탭에 다 있고 _nudge_stop 을 부른다
  6. Joint 탭 슬라이더·스텝도 MOTION_LIMITS_DEG, joint 상태가 없으면 관절 버튼은 아무것도 안 보낸다
  7. (리뷰 10-16) 버튼 -> 실제로 보내는 goal: 12개 버튼 x 1/2/5° 가 그 관절만 고른 각도만큼 움직이는
     goal 을 만든다, J1 89° +2° 는 안 보냄, J4 92° -1° 는 91°, 이동 중 두 번 눌러도 goal 1개,
     창을 닫으면 버튼 글자 trace 가 지워진다 (안 지우면 창을 열고 닫을 때마다 창 객체가 남음)
"""
import math
import os
import sys
import tkinter as tk
from tkinter import ttk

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


def walk(widget):
    for c in widget.winfo_children():
        yield c
        yield from walk(c)


try:
    root = tk.Tk()
except tk.TclError as e:
    print(f"  [건너뜀] 화면 없음: {e}")
    sys.exit(0)
root.withdraw()

print("1~3, 5. 툭툭 관절 탭 배선 (버튼 -> 호출)")
w = object.__new__(L.JointJogWindow)
calls = []
w.nudge_deg_var = tk.DoubleVar(master=root, value=2.0)
w._nudge_buttons = []
w._nudge_joint = lambda i, d: calls.append((i, d))      # 인스턴스 속성이 메서드보다 먼저 잡힌다
w._nudge_stop = lambda: calls.append("stop")
frame = tk.Frame(root)
w._build_nudge_joint_tab(frame)
check("관절 6줄 (버튼 쌍 6, 각도 글자 6)",
      len(w._nudge_joint_buttons) == 6 and len(w._nudge_joint_labels) == 6)
for i, (minus, plus) in enumerate(w._nudge_joint_buttons):
    calls.clear()
    minus.invoke()
    plus.invoke()
    check(f"J{i+1}: [−] -> ({i}, -1), [+] -> ({i}, +1)", calls == [(i, -1), (i, 1)], str(calls))
texts = [(m.cget("text"), p.cget("text")) for m, p in w._nudge_joint_buttons]
check("2° 고르면 버튼 글자 −2° / +2°", all(t == ("−2°", "+2°") for t in texts), str(texts[0]))
w.nudge_deg_var.set(5.0)
texts = [(m.cget("text"), p.cget("text")) for m, p in w._nudge_joint_buttons]
check("5° 로 바꾸면 −5° / +5°", all(t == ("−5°", "+5°") for t in texts), str(texts[0]))
w.nudge_deg_var.set(1.0)
check("1° 로 바꾸면 −1° / +1°", w._nudge_joint_buttons[3][1].cget("text") == "+1°")
ranges = [str(c.cget("text")) for c in walk(frame) if isinstance(c, tk.Label) and "~" in str(c.cget("text"))]
want = [f"{lo:.0f}° ~ {hi:.0f}°" for lo, hi in L.MOTION_LIMITS_DEG]
check("범위 글자 = MOTION_LIMITS_DEG", ranges == want, str(ranges[:2]))
check("J1 범위 글자 -220° ~ 90°", bool(ranges) and ranges[0] == "-220° ~ 90°")
radios = [c for c in walk(frame) if isinstance(c, tk.Radiobutton)]
check("각도 선택 1° 2° 5°", [r.cget("text") for r in radios] == ["1°", "2°", "5°"])
radios[2].invoke()
check("5° 선택 버튼이 변수를 바꿈", abs(w.nudge_deg_var.get() - 5.0) < 1e-9)
stops = [c for c in walk(frame) if isinstance(c, tk.Button) and "정지" in str(c.cget("text"))]
calls.clear()
for b in stops:
    b.invoke()
check("관절 탭 정지 버튼 1개, 누르면 _nudge_stop", len(stops) == 1 and calls == ["stop"], str(calls))


print("4~6. 창 전체")


class FakeTF:
    def lookup_transform(self, *a, **k):
        raise RuntimeError("TF 없음")


class FakeClient:
    def server_is_ready(self):
        return True

    def service_is_ready(self):
        return False

    def send_goal_async(self, *a, **k):
        sent.append(a)
        raise AssertionError("joint 상태 없이 goal 을 보내면 안 됨")


class FakeLauncher:
    node = None
    current_joint_positions = []
    tf_buffer = FakeTF()
    trajectory_client = FakeClient()
    ik_client = FakeClient()
    fk_client = FakeClient()

    def joint_state_ready(self):
        return False

    def emergency_stop(self):
        sent.append("estop")


sent = []
jw = L.JointJogWindow(root, FakeLauncher())
jw.win.withdraw()
nbs = [c for c in walk(jw.win) if isinstance(c, ttk.Notebook)]
tabs = [nbs[0].tab(t, "text") for t in nbs[0].tabs()] if nbs else []
check("탭 순서", tabs == ["툭툭 관절", "툭툭 노즐", "Joint (목표 지정)", "TCP"], str(tabs))
check("처음 보이는 탭 = 툭툭 관절", bool(nbs) and nbs[0].index(nbs[0].select()) == 0)
stops = [c for c in walk(jw.win) if isinstance(c, tk.Button) and str(c.cget("text")) == "■  정지"]
check("툭툭 정지 버튼 2개 (관절·노즐 탭)", len(stops) == 2, str(len(stops)))
scales = [c for c in walk(jw.win) if isinstance(c, ttk.Scale)]
rng = [(float(s.cget("from")), float(s.cget("to"))) for s in scales][:6]
check("Joint 탭 슬라이더 범위 = MOTION_LIMITS_DEG",
      rng == [(float(a), float(b)) for a, b in L.MOTION_LIMITS_DEG], str(rng[:1]))
jw.slider_vars[0].set(88.0)
jw.step_var.set(5.0)
jw._step(0, +1)
check("Joint 탭 J1 88° + 5° 스텝은 90° 에서 멈춤", abs(jw.slider_vars[0].get() - 90.0) < 1e-9,
      str(jw.slider_vars[0].get()))
jw._nudge_joint_buttons[1][1].invoke()          # 실제 _nudge_joint 경로
check("joint 상태 없으면 관절 버튼은 안 보내고 안내만", not sent and "Joint 상태 없음" in jw.status_var.get(),
      jw.status_var.get())
jw.win.destroy()
root.update()
check("창이 파괴되면 버튼 글자 trace 도 지워짐 (<Destroy>)", jw.nudge_deg_var.trace_info() == [],
      str(jw.nudge_deg_var.trace_info()))


print("7. 버튼 -> 실제로 보내는 goal (joint 상태 있음, 가짜 액션 클라이언트: 기록만 하고 아무 데도 안 보냄)")


class FakeFuture:
    def __init__(self):
        self.callbacks = []

    def add_done_callback(self, cb):
        self.callbacks.append(cb)        # 완료를 안 불러서 '이동 중' 이 유지된다


class RecClient:
    def __init__(self):
        self.goals = []

    def server_is_ready(self):
        return True

    def service_is_ready(self):
        return False

    def send_goal_async(self, goal):
        self.goals.append(goal)
        return FakeFuture()


class ReadyLauncher(FakeLauncher):
    def __init__(self, deg):
        self.current_joint_positions = [math.radians(d) for d in deg]
        self.trajectory_client = RecClient()

    def joint_state_ready(self):
        return True


rl = ReadyLauncher([10, -30, 60, 0, 30, 0])
jw2 = L.JointJogWindow(root, rl)
jw2.win.withdraw()
goals = rl.trajectory_client.goals
for step in (1.0, 2.0, 5.0):
    jw2.nudge_deg_var.set(step)
    bad = []
    for i, (minus, plus) in enumerate(jw2._nudge_joint_buttons):
        for btn, sign in ((minus, -1), (plus, +1)):
            jw2._nudge_busy = False
            n0 = len(goals)
            btn.invoke()
            if len(goals) != n0 + 1:
                bad.append(f"J{i+1}{sign:+d}: goal {len(goals) - n0}개")
                continue
            end = goals[-1].trajectory.points[-1].positions
            delta = [math.degrees(e - c) for e, c in zip(end, rl.current_joint_positions)]
            want = [sign * step if k == i else 0.0 for k in range(6)]
            if any(abs(d - w_) > 1e-6 for d, w_ in zip(delta, want)):
                bad.append(f"J{i+1}{sign:+d}: {['%.2f' % d for d in delta]}")
            if btn.cget("text") != f"{'+' if sign > 0 else '−'}{step:g}°":
                bad.append(f"J{i+1}{sign:+d}: 글자 {btn.cget('text')}")
    check(f"{step:g}°: 버튼 12개 모두 그 관절만 ±{step:g}° 인 goal 1개씩 (글자도 일치)", not bad, "; ".join(bad[:3]))

rl.current_joint_positions[0] = math.radians(89.0)
jw2.nudge_deg_var.set(2.0)
jw2._nudge_busy = False
n0 = len(goals)
jw2._nudge_joint_buttons[0][1].invoke()
check("J1 89° 에서 [+2°] 는 goal 안 보냄 + 리미트 안내", len(goals) == n0 and "J1 리미트" in jw2.status_var.get(),
      jw2.status_var.get())
rl.current_joint_positions[0] = math.radians(10.0)
rl.current_joint_positions[3] = math.radians(92.0)
jw2.nudge_deg_var.set(1.0)
jw2._nudge_busy = False
jw2._nudge_joint_buttons[3][0].invoke()
end_j4 = math.degrees(goals[-1].trajectory.points[-1].positions[3]) if len(goals) > n0 else None
check("J4 92° 에서 [−1°] 는 91° 로 보냄 (안쪽)", end_j4 is not None and abs(end_j4 - 91.0) < 1e-6, str(end_j4))
rl.current_joint_positions[3] = 0.0
jw2._nudge_busy = False
n0 = len(goals)
jw2._nudge_joint_buttons[1][1].invoke()
jw2._nudge_joint_buttons[1][1].invoke()          # 완료 전에 또 누름
check("이동 중 두 번 눌러도 goal 1개 + '아직 움직이는 중'", len(goals) == n0 + 1
      and "아직 움직이는 중" in jw2.status_var.get(), f"{len(goals) - n0}개, {jw2.status_var.get()}")
check("창이 열려 있는 동안은 trace 1개", len(jw2.nudge_deg_var.trace_info()) == 1)
jw2._on_close()
check("[닫기] 로 닫으면 trace 지워짐", jw2.nudge_deg_var.trace_info() == [])
root.destroy()

print(f"\n{OK}개 통과, {FAIL}개 실패")
sys.exit(1 if FAIL else 0)
