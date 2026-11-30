#!/usr/bin/env python3
"""대시보드(라벤더 개편, 2026-10-16) 배치 시험.

로봇 불필요: ROS 는 격리 도메인 87·localhost 전용, 창은 숨김, 버튼 명령과 프로세스 실행은 막는다.
화면이 없으면 건너뛴다.

왜: 대시보드 버튼은 누르면 바로 로봇·프로세스를 움직인다. 화면을 갈아엎으면서 버튼이 빠지거나
다른 명령에 붙으면 안 된다. 리뷰(10-16)에서 나온 사고도 여기서 막는다. 못 박는 것:
  1. DASH_STEPS 가 WORKFLOW 의 버튼을 빠짐없이 한 번씩 담는다. [Confirm J2+J4 Stopper] 는 1단계
     (Robot Launch 뒤 90초 안에 눌러야 하는 필수 단계라 '도구'에 숨으면 안 됨)
  2. 다음 단계 추천: 로봇 꺼짐·스토퍼 대기·관절 상태 없음 -> 켜기, MoveIt 꺼짐 -> MoveIt,
     교시가 이번 기동보다 오래됨 -> 베드, 아니면 실행. 대표(보라) 버튼은 지금 누를 차례일 때만
  3. 모든 버튼·정지 버튼이 자기 명령으로 launch / stop (툭툭 조그 단축 포함).
     [관제 카메라] 는 camera_web.py --open 만 띄운다 (launch 의 로봇 검사를 안 거치고, 로봇이 꺼져도 켜져 있다)
  4. 띠를 누르면 그 단계 카드만. 처음엔 상태에 맞는 단계를 열고, **그 뒤로는 상태가 바뀌어도 카드를
     저절로 안 바꾼다** (MoveIt Launch 자리에 확인 없는 Bed Free ON 이 오던 사고). 추천은 '다음' 글자로만
  5. 상태 카드: 켜짐 = 초록, 꺼짐 = 진한 회색 (빨강 아님). Logging 은 '창'이라 열림/닫힘
  6. 꺼진 버튼은 바탕색도 바뀐다, 대표 버튼은 상태 따라 보라 <-> 보통
  7. 둥근 카드가 내용 높이만큼 커진다, 노즐 좌표 표가 오른쪽 칸(카드 안 332 px)에 안 잘리고 들어간다
  8. 경보 배너 글자색(주황 위 검정, 빨강은 진한 바탕), U+FFFF 넘는 글자 없음, 글꼴, 요약줄
"""
import os
import sys

os.environ["ROS_DOMAIN_ID"] = "87"          # rclpy 를 import 하기 전에 격리
os.environ["ROS_LOCALHOST_ONLY"] = "1"
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import subprocess  # noqa: E402
import time  # noqa: E402
import tkinter as tk  # noqa: E402
import tkinter.font as tkfont  # noqa: E402

OK = FAIL = 0


def check(name, cond, extra=""):
    global OK, FAIL
    if cond:
        OK += 1
        print(f"  [OK]   {name}" + (f"  {extra}" if extra else ""))
    else:
        FAIL += 1
        print(f"  [FAIL] {name}" + (f"  {extra}" if extra else ""))


ran = []


def _blocked(*a, **k):
    ran.append(a[:1])
    raise RuntimeError("시험에서는 프로세스 실행 안 함")


import rclpy  # noqa: E402
from my_robot_operator_tools import launcher_gui as L  # noqa: E402

print("1. 단계 구성")
all_labels = [lb for st in L.DASH_STEPS for lb in L.dash_step_labels(st)]
wf_labels = [lb for g in L.WORKFLOW for lb in g["items"]]
check("WORKFLOW 버튼을 빠짐없이 한 번씩", sorted(all_labels) == sorted(wf_labels),
      f"빠짐 {sorted(set(wf_labels) - set(all_labels))}, 더 있음 {sorted(set(all_labels) - set(wf_labels))}")
check("중복 없음", len(all_labels) == len(set(all_labels)))
check("이름이 모두 COMMANDS 에 있음", all(lb in L.COMMAND_BY_LABEL for lb in all_labels))
by_key = {st["key"]: st for st in L.DASH_STEPS}
check("[Confirm J2+J4 Stopper] 는 1단계 자주 쓰는 버튼 (Robot Launch 바로 뒤)",
      by_key["bringup"]["main"][:2] == ["Robot Launch", "Confirm J2+J4 Stopper"], str(by_key["bringup"]["main"]))
check("[Extruder 키보드] 는 실행 단계에 (실행 중에 씀)", "Extruder 키보드" in L.dash_step_labels(by_key["run"]))
check("압출·기록, 도구는 번호 없는 곁가지", by_key["extrude"].get("aside") and by_key["tools"].get("aside"))
mains = {lb for st in L.DASH_STEPS for lb in st["main"]}
check("대표 버튼 후보는 모두 어느 단계의 자주 쓰는 버튼", set(L.PRIMARY_LABELS) <= mains)
check("단계 key 고유, 힌트 있음", len(by_key) == len(L.DASH_STEPS)
      and all(st["key"] in L.DASH_STEP_HINTS for st in L.DASH_STEPS))
check("1단계 설명: 영점은 Robot Launch 마다, 90초 안에 Confirm",
      "90초" in by_key["bringup"]["desc"] and "Robot Launch 를 할 때마다" in by_key["bringup"]["desc"])

print("2. 다음 단계 추천 / 대표 버튼")
R = L.recommended_step
check("로봇 꺼짐 -> 켜기", R(False, False) == "bringup" and R(False, True, "ready") == "bringup")
check("스토퍼 확인 대기 -> 켜기 (MoveIt 이 켜져 있어도)", R(True, True, "waiting") == "bringup")
check("관절 상태 없음 -> 켜기", R(True, True, "stale") == "bringup")
check("로봇 켜짐 + MoveIt 꺼짐 -> MoveIt", R(True, False, "ready") == "moveit")
check("둘 다 켜짐 + 교시 오래됨 -> 베드", R(True, True, "ready", True) == "teach")
check("둘 다 켜짐 + 교시 새것 -> 실행", R(True, True, "ready", False) == "run")
check("런처를 막 켬(unknown) 은 ready 처럼", R(True, False, "unknown") == "moveit")
P = L.primary_states
p = P(True, False, "waiting", False)
check("스토퍼 대기: Confirm 만 보라 (Robot Launch·MoveIt·조그 아님)",
      p["Confirm J2+J4 Stopper"] and not p["Robot Launch"] and not p["MoveIt Launch"] and not p["Joint Jog"], str(p))
p = P(False, False, "off", False)
check("로봇 꺼짐: Robot Launch 보라, 원 그리기 아님", p["Robot Launch"] and not p["원 그리기 (공중)"])
p = P(True, False, "ready", False)
check("MoveIt 꺼짐: MoveIt Launch 보라, 원 그리기 아님", p["MoveIt Launch"] and not p["원 그리기 (공중)"])
p = P(True, True, "ready", True)
check("다 켜짐: 원 그리기(공중) 보라, Extruder GUI 는 떠 있으면 아님",
      p["원 그리기 (공중)"] and not p["MoveIt Launch"] and not p["Extruder GUI"])

try:
    root = tk.Tk()
except tk.TclError as e:
    print(f"  [건너뜀] 화면 없음: {e}")
    print(f"\n{OK}개 통과, {FAIL}개 실패")
    sys.exit(1 if FAIL else 0)
root.withdraw()

calls = []
STATE = {"Robot Launch": True, "MoveIt Launch": False, "Logging GUI": False,
         "Extruder GUI": False, "Extruder Node": False}
HW = {"state": "ready"}
TEACH = {"stale": True}
L.LauncherGui.launch = lambda self, item: calls.append(("launch", item["label"]))
L.LauncherGui.stop = lambda self, item: calls.append(("stop", item["label"]))
L.LauncherGui.emergency_stop = lambda self: calls.append(("estop",))
L.LauncherGui.live_nodes = lambda self: []
L.LauncherGui.process_snapshot_cached = lambda self, max_age_sec=0.0: []
L.LauncherGui.ghost_labels = lambda self, nodes, procs: []
L.LauncherGui.node_up = lambda self, label, nodes, procs: STATE.get(label, False)
L.LauncherGui._hw_state = lambda self, robot_ok: HW["state"] if robot_ok else "off"
L.LauncherGui._teach_stale = lambda self: TEACH["stale"]
subprocess.Popen = subprocess.run = subprocess.call = _blocked
os.system = _blocked

rclpy.init()
node = rclpy.create_node("dashboard_layout_test")
errors = []
root.report_callback_exception = lambda exc, val, tb: errors.append(f"{exc.__name__}: {val}")
gui = L.LauncherGui(root, node)
root.update()


def refresh(**kw):
    for k, v in kw.items():
        if k == "hw":
            HW["state"] = v
        elif k == "stale":
            TEACH["stale"] = v
        else:
            STATE[{"robot": "Robot Launch", "moveit": "MoveIt Launch", "extgui": "Extruder GUI"}[k]] = v
    gui.refresh_state()
    root.update()


print("3. 버튼 -> 명령")
check("버튼이 모두 생김", set(gui.buttons) == set(all_labels),
      str(sorted(set(all_labels) - set(gui.buttons))[:3]))
check("정지 버튼 = STOPPABLE_LABELS", set(gui.stop_buttons) == set(L.STOPPABLE_LABELS) & set(all_labels))
bad = []
for lb in all_labels:
    b = gui.buttons[lb]
    b.configure(state="normal")
    calls.clear()
    b.invoke()
    if calls != [("launch", lb)]:
        bad.append(f"{lb}->{calls}")
check(f"버튼 {len(all_labels)}개 모두 자기 명령으로 launch", not bad, "; ".join(bad[:3]))
bad = []
for lb, sb in gui.stop_buttons.items():
    sb.configure(state="normal")
    calls.clear()
    sb.invoke()
    if calls != [("stop", lb)]:
        bad.append(f"{lb}->{calls}")
check("정지 버튼 모두 자기 명령으로 stop", not bad, "; ".join(bad))
gui._jog_quick.configure(state="normal")
calls.clear()
gui._jog_quick.invoke()
check("툭툭 조그 단축 = Joint Jog 와 같은 명령", calls == [("launch", "Joint Jog")], str(calls))

opened = []


class _FakePopen:
    def __init__(self, *a, **k):
        opened.append((a, k))


subprocess.Popen = _FakePopen
calls.clear()
gui._camera_btn.invoke()
subprocess.Popen = _blocked
check("관제 카메라: camera_web.py --open 을 한 번 띄운다",
      len(opened) == 1 and list(opened[0][0][0][1:]) == [L.CAMERA_WEB, "--open"]
      and opened[0][1].get("start_new_session") is True, str(opened)[:200])
check("관제 카메라: launch·stop·정지를 안 거친다", calls == [], str(calls))
check("관제 카메라: 상태글로 알린다", "관제 카메라" in gui.status_var.get(), gui.status_var.get())
check("관제 카메라 도구 파일이 있다", os.path.isfile(L.CAMERA_WEB), L.CAMERA_WEB)
n_ran = len(ran)
gui._camera_btn.invoke()                                    # 프로세스를 못 띄우는 경우
del ran[n_ran:]
check("관제 카메라: 못 띄우면 상태글로 알리고 창은 산다", "못 열었습니다" in gui.status_var.get() and not errors,
      gui.status_var.get())
refresh(robot=False)
check("관제 카메라: 로봇이 꺼져 있어도 누를 수 있다", str(gui._camera_btn.cget("state")) == "normal")
check("관제 카메라는 전체 정지 왼쪽 (정지 버튼이 맨 오른쪽)",
      gui._camera_btn.master.pack_slaves()[0] is gui._camera_btn and len(gui._camera_btn.master.pack_slaves()) == 3)
refresh(robot=True)

print("4. 단계 띠")
refresh(robot=True, moveit=False, hw="ready", stale=True)
check("처음 열린 단계 = 지금 상태의 다음 단계 (로봇 켜짐, MoveIt 꺼짐 -> MoveIt)",
      gui._current_step == "moveit", str(gui._current_step))
check("추천은 '다음' 글자로 (MoveIt 상자)", gui._band_state_vars["moveit"].get().startswith("다음"),
      gui._band_state_vars["moveit"].get())
check("띠 상자 테두리는 모두 같은 얇은 선 (강조는 보는 단계 하나만)",
      len({str(bx[0].cget("highlightthickness")) for bx in gui._band_boxes.values()}) == 1)


def shown():
    return [k for k, c in gui._step_cards.items() if c.winfo_manager()]


bad = []
for st in L.DASH_STEPS:
    widgets = gui._band_boxes[st["key"]]
    if not all(w.bind("<Button-1>") for w in widgets):
        bad.append(f"{st['title']}: 클릭 바인딩 없음")
    widgets[0].on_click()
    root.update()
    if shown() != [st["key"]]:
        bad.append(f"{st['title']} -> {shown()}")
check("띠 상자(글자 포함)를 누르면 그 단계 카드만 보임 (6단계)", not bad, "; ".join(bad))
gui._select_step("moveit")
refresh(moveit=True)
check("MoveIt 이 켜져도 카드는 그대로 (저절로 안 바뀜)", gui._current_step == "moveit", str(gui._current_step))
check("대신 '다음' 이 베드 맞추기로", gui._recommended == "teach"
      and gui._band_state_vars["teach"].get().startswith("다음"), gui._band_state_vars["teach"].get())
gui._select_step("bringup")
refresh(robot=False)
refresh(robot=True)
check("로봇이 껐다 켜져도 카드는 그대로", gui._current_step == "bringup")
refresh(stale=False)
check("교시가 이번 기동 뒤면 '다음' 은 실행", gui._recommended == "run")
refresh(hw="waiting")
check("스토퍼 확인 대기: '다음' 은 로봇 켜기 + 상자에 '스토퍼 확인 대기'",
      gui._recommended == "bringup" and "스토퍼 확인 대기" in gui._band_state_vars["bringup"].get(),
      gui._band_state_vars["bringup"].get())

print("5. 상태 카드")
refresh(robot=True, moveit=False, hw="ready")
rv, lv = gui.status_value_labels["Robot"], gui.status_value_labels["Logging"]
check("켜짐 = 초록 '켜짐'", rv.cget("text") == "켜짐" and rv.cget("fg").lower() == L.GREEN_TEXT.lower())
check("Logging 은 창이라 '닫힘' (진한 회색, 빨강 아님)",
      lv.cget("text") == "닫힘" and lv.cget("fg").lower() == L.OFF_TEXT.lower(), lv.cget("text"))
check("Robot/MoveIt 변수 값은 그대로 ON/OFF (배너 로직이 읽음)",
      gui.robot_ready_var.get() == "ON" and gui.moveit_ready_var.get() == "OFF")

print("6. 버튼 색")
B = gui.buttons
check("로봇 켜짐: Robot Launch 는 꺼진 보통 버튼 (보라 아님)",
      str(B["Robot Launch"].cget("state")) == "disabled"
      and B["Robot Launch"].cget("bg").lower() == L.CARD_FILL.lower(), B["Robot Launch"].cget("bg"))
check("MoveIt 꺼짐: MoveIt Launch 보라", B["MoveIt Launch"].cget("bg").lower() == L.PRIMARY_BG.lower())
check("MoveIt 꺼짐: 원 그리기(공중) 은 보통(흰색)", B["원 그리기 (공중)"].cget("bg").lower() == L.WHITE.lower())
refresh(moveit=True)
check("MoveIt 켜짐: 원 그리기(공중) 보라", B["원 그리기 (공중)"].cget("bg").lower() == L.PRIMARY_BG.lower())
refresh(hw="waiting")
check("스토퍼 대기: Confirm 보라", B["Confirm J2+J4 Stopper"].cget("bg").lower() == L.PRIMARY_BG.lower())
refresh(hw="ready")
check("하드웨어 준비: Confirm 은 보통(흰색)", B["Confirm J2+J4 Stopper"].cget("bg").lower() == L.WHITE.lower())
refresh(robot=False)
check("로봇 꺼짐: Robot Launch 보라 + 켜짐", str(B["Robot Launch"].cget("state")) == "normal"
      and B["Robot Launch"].cget("bg").lower() == L.PRIMARY_BG.lower())
n = B["Bed Free ON"]
check("일반 버튼이 꺼지면 카드색 바탕", str(n.cget("state")) == "disabled"
      and n.cget("bg").lower() == L.CARD_FILL.lower(), n.cget("bg"))
n["state"] = "normal"
check("btn['state'] = 'normal' 로 켜면 흰 바탕", n.cget("bg").lower() == L.WHITE.lower(), n.cget("bg"))
refresh(robot=True)
root.update_idletasks()
hdr_w = gui._camera_btn.master.winfo_reqwidth()
check("헤더 오른쪽 버튼 셋(관제 카메라·툭툭 조그·전체 정지)이 560 px 안", hdr_w <= 560, f"{hdr_w}px")
check("툭툭 조그 단축 상태 = Joint Jog 상태",
      str(gui._jog_quick.cget("state")) == str(B["Joint Jog"].cget("state")))

print("7. 카드·좌표 표 크기")
gui._select_step("teach")
root.update()
teach_h = gui._step_cards["teach"].winfo_reqheight()
check("베드 맞추기 카드가 내용만큼 큼 (> 400 px)", teach_h > 400, f"{teach_h}px")
kpi_h = gui.status_value_labels["Robot"].master.master.winfo_reqheight()
check("상태 카드 높이 > 50 px", kpi_h > 50, f"{kpi_h}px")
for v in gui.tcp_base_vars + gui.tcp_bed_vars:
    v.set("-123.45")
root.update_idletasks()
w_xyz = gui._tcp_xyz_frame.winfo_reqwidth()
check("노즐 좌표 표(긴 음수 6개)가 카드 안 332 px 에 들어감 (부호 안 잘림)", w_xyz <= 332, f"{w_xyz}px")
check("베드 그림이 남는 공간을 받고 모자라면 줄어듦 (expand)",
      str(gui.bed_canvas.pack_info().get("expand")) in ("1", "True", "true"))

print("8. 배너·글자·글꼴·요약")
gui._show_health_banner("주황 경고", L.AMBER)
check("주황 배너는 검은 글자", gui.health_banner_label.cget("fg").lower() == L.INK.lower())
gui._show_health_banner("빨강 경보", L.RED)
check("빨강 배너는 진한 빨강 바탕 + 흰 글자",
      gui.health_banner_label.cget("bg").lower() == L.RED_BANNER.lower()
      and gui.health_banner_label.cget("fg").lower() == L.WHITE.lower())
gui._hide_health_banner()


def walk(w):
    for c in w.winfo_children():
        yield c
        yield from walk(c)


texts = []
for w in walk(root):
    try:
        texts.append(str(w.cget("text")))
    except tk.TclError:
        pass
texts += [st["title"] + st["desc"] for st in L.DASH_STEPS] + list(L.DASH_STEP_HINTS.values())
nonbmp = [t for t in texts if any(ord(ch) > 0xFFFF for ch in t)]
check("화면 글자에 U+FFFF 넘는 글자 없음", not nonbmp, str(nonbmp[:2]))
if "Pretendard" in tkfont.families(root):
    check("Pretendard 가 있으면 본문은 Pretendard", L.FONT == "Pretendard")
    check("제목은 Pretendard SemiBold (Bold 아님)", L.FB(12) == ("Pretendard SemiBold", 12), str(L.FB(12)))
else:
    print("  [건너뜀] Pretendard 없음")
refresh(robot=False)
check("로봇 꺼짐 요약", "로봇 꺼짐" in gui.summary_var.get(), gui.summary_var.get())
gui.last_health = {"lost": [False] * 6, "frozen": [False] * 6}
gui.last_health_time = time.time()
refresh(robot=True)
check("로봇 켜짐 + 헬스 정상 요약에 'CAN 정상'", "CAN 정상" in gui.summary_var.get(), gui.summary_var.get())
gui.last_health = {"lost": [False, False, True, False, False, False], "frozen": [False] * 6}
refresh()
check("관절 두절이면 'CAN 이상'", "CAN 이상" in gui.summary_var.get())

check("만드는 동안 프로세스 실행 0번", not ran, str(ran[:2]))
check("Tk 콜백 오류 0개", not errors, str(errors[:2]))
root.destroy()
node.destroy_node()
rclpy.shutdown()
print(f"\n{OK}개 통과, {FAIL}개 실패")
sys.exit(1 if FAIL else 0)
