#!/usr/bin/env python3
"""런처 실행 판정 시험 — 유령 노드 대응 (ROS·하드웨어 불필요).

    python3 my_robot_operator_tools/test_launcher_process_check.py

비정상 종료한 노드는 ROS2 데몬 캐시에 남아 `ros2 node list`에 계속 뜬다. 런처가
그걸 "실행 중"으로 읽어 버튼을 막았고, 사용자에게는 "눌러도 아무 일도 안 일어남"으로
보였다 (2026-08-10에만 두 번). 여기서 못 박는 것:

  1. 그래프에 있어도 **프로세스가 없으면 꺼진 것**이다
  2. 터미널 껍데기는 프로세스로 세지 않는다 (프로그램이 죽어도 껍데기는 남는다)
  3. 그 상황을 **유령으로 이름 붙여 알려준다** — 조용히 넘어가지 않는다
"""

import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from my_robot_operator_tools.launcher_gui import (  # noqa: E402
    COMMANDS, NODE_CHECKS, PROCESS_CHECKS, PROCESS_WRAPPER_HINTS,
    TERMINAL_COMMANDS, WORKFLOW,
    active_bed_config_path, active_bed_name,
    find_ghost_labels, process_snapshot, snapshot_has,
)

OK = FAIL = 0


def check(name, cond, extra=""):
    global OK, FAIL
    if cond:
        OK += 1
        print(f"  [OK]   {name}" + (f"  {extra}" if extra else ""))
    else:
        FAIL += 1
        print(f"  [FAIL] {name}" + (f"  {extra}" if extra else ""))


REAL = [
    "/opt/ros/humble/lib/controller_manager/ros2_control_node --ros-args -r __ns:=/",
    "/opt/ros/humble/lib/moveit_ros_move_group/move_group --ros-args",
    "/usr/bin/python3 /home/x/ros2_ws/install/.../extruder_serial_node",
]
WRAPPERS = [
    'gnome-terminal -- bash -c "ros2 launch my_robot_ros2_control my_robot.launch.py"',
    'bash -c ros2 run my_robot_operator_tools logging_gui; exec bash',
    'xterm -e ros2 run my_robot_operator_tools extruder_gui',
]


def test_real_process_counts():
    print("[기본] 진짜 프로세스는 실행 중으로 센다")
    check("ros2_control_node", snapshot_has(REAL, "ros2_control_node"))
    check("move_group", snapshot_has(REAL, "move_group"))
    check("extruder_serial_node", snapshot_has(REAL, "extruder_serial_node"))
    check("없는 것은 False", not snapshot_has(REAL, "logging_gui"))
    check("빈 스냅샷", not snapshot_has([], "move_group"))
    check("None 스냅샷", not snapshot_has(None, "move_group"))
    check("빈 패턴", not snapshot_has(REAL, ""))


def test_terminal_wrapper_is_not_the_program():
    print("[껍데기] 터미널이 그 명령을 들고 있어도 프로그램은 아니다")
    for w in WRAPPERS:
        for pat in ("my_robot.launch.py", "logging_gui", "extruder_gui"):
            if pat in w:
                check(f"{pat} in 껍데기 → False", not snapshot_has([w], pat),
                      w[:44] + "...")
    check("껍데기만 있으면 전부 False",
          not any(snapshot_has(WRAPPERS, p) for p in PROCESS_CHECKS.values()))
    check("껍데기 + 진짜가 섞이면 True",
          snapshot_has(WRAPPERS + REAL, "ros2_control_node"))


def test_ghost_detection():
    print("[유령] 그래프에만 있고 프로세스가 없으면 유령")
    all_nodes = set(NODE_CHECKS.values())
    ghosts = find_ghost_labels(all_nodes, [])
    check("프로세스가 하나도 없으면 전 라벨이 유령",
          set(ghosts) == set(PROCESS_CHECKS), f"{len(ghosts)}개")
    ghosts = find_ghost_labels(all_nodes, REAL)
    check("Robot/MoveIt/Extruder가 진짜면 유령 아님",
          "Robot Launch" not in ghosts and "MoveIt Launch" not in ghosts
          and "Extruder Node" not in ghosts, str(ghosts))
    check("Logging GUI는 프로세스가 없으니 유령", "Logging GUI" in ghosts)
    check("그래프가 비면 유령 없음", find_ghost_labels(set(), REAL) == [])
    check("그래프 조회 실패면 판정 보류", find_ghost_labels(None, REAL) == [])
    check("ps 실패면 판정 보류", find_ghost_labels(all_nodes, None) == [])


def test_ghost_case_that_actually_happened():
    print("[재현] 8/10에 실제로 겪은 상황")
    # extruder_serial_node 가 비정상 종료 → 그래프에는 남고 프로세스는 없다
    nodes = {"/extruder_serial_node"}
    procs = ["/usr/bin/python3 /opt/ros/humble/bin/ros2 topic echo /extruder/status"]
    check("예전 방식(그래프)이라면 '실행 중'으로 읽었을 상황",
          "/extruder_serial_node" in nodes)
    check("프로세스 판정은 꺼짐", not snapshot_has(procs, "extruder_serial_node"))
    ghosts = find_ghost_labels(nodes, procs)
    check("유령으로 이름 붙는다",
          "Extruder Node" in ghosts and "Extruder Launch" in ghosts, str(ghosts))


def test_every_node_check_has_a_process_pattern():
    print("[누락] 그래프로만 판정되는 라벨이 남아 있지 않은지")
    missing = [k for k in NODE_CHECKS if k not in PROCESS_CHECKS]
    check("NODE_CHECKS 전 항목에 프로세스 패턴이 있다", not missing, str(missing))
    for label, pat in PROCESS_CHECKS.items():
        check(f"{label}: 패턴이 껍데기 힌트와 안 겹친다",
              not any(h in pat for h in PROCESS_WRAPPER_HINTS), pat)


def test_snapshot_excludes_self():
    print("[자기 자신] 스냅샷에 런처 자신의 PID는 없다")
    snap = process_snapshot()
    check("ps 가 돌긴 한다", snap is not None and len(snap) > 0,
          f"{len(snap or [])}개")
    if snap:
        # 부모 셸의 커맨드라인에는 이 스크립트 이름이 들어 있다(정상). 걸러내는 것은
        # **자기 PID 한 줄**이므로, 자기 커맨드라인과 완전히 같은 항목이 없는지를 본다.
        with open("/proc/self/cmdline", "rb") as f:
            me = f.read().decode(errors="replace").rstrip("\x00").replace("\x00", " ")
        check("자기 PID 줄이 빠져 있다", me not in snap, me[:56])


def test_button_wiring():
    """워크플로에 올린 버튼이 실제로 존재하는지. 오타는 조용히 사라진다."""
    print("[배선] 버튼 라벨이 서로 맞는지")
    labels = [c["label"] for c in COMMANDS]
    dup = {x for x in labels if labels.count(x) > 1}
    check("COMMANDS에 중복 라벨 없음", not dup, str(dup))
    known = set(labels)
    missing = [(sec["section"], it) for sec in WORKFLOW
               for it in sec["items"] if it not in known]
    check("WORKFLOW의 항목이 전부 COMMANDS에 있다", not missing, str(missing))
    orphan = sorted(TERMINAL_COMMANDS - known)
    check("TERMINAL_COMMANDS가 전부 실재하는 버튼", not orphan, str(orphan))


def test_plane_calibration_button():
    """종이 프로브 평면 교정 — 로봇 앞에서 터미널을 못 치니 버튼이어야 한다."""
    print("[평면 교정 버튼] 있고, 플래그가 붙어 있고, 터미널로 뜬다")
    item = next((c for c in COMMANDS if c["label"] == "베드 평면 교정"), None)
    check("버튼이 있다", item is not None)
    if item is None:
        return
    check("--fit-plane 이 붙어 있다", "--fit-plane" in item["command"],
          item["command"][-46:])
    check("verify_bed_z.py 를 부른다", "verify_bed_z.py" in item["command"])
    check("터미널 창으로 뜬다 (키 입력을 받는다)",
          "베드 평면 교정" in TERMINAL_COMMANDS)
    check("Teaching 절에 있다",
          any("베드 평면 교정" in sec["items"] for sec in WORKFLOW
              if sec["section"].startswith("3.")))
    verify = next(c for c in COMMANDS if c["label"] == "Bed Z 검증")
    check("[Bed Z 검증]은 여전히 플래그 없음 (확인 전용)",
          "--fit-plane" not in verify["command"])


def test_active_bed_wiring():
    """런처가 **활성 베드**를 따라야 한다. 경로를 박아두면 펠티어로 전환해도
    Z 보정·압출 설정을 경사 베드에 저장한다."""
    print("[베드] 런처가 활성 베드를 따라간다")
    src = open(os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            "launcher_gui.py"), encoding="utf-8").read()
    check("설정 경로를 박아두지 않았다",
          'config", "bed_config.yaml")' not in src.replace(
              'BED_CONFIG_FALLBACK = os.path.join(HOME, "cubemars_ros2_control", '
              '"config", "bed_config.yaml")', ""))
    path = active_bed_config_path()
    check("경로를 실제로 찾는다", path and os.path.exists(path), os.path.basename(path))
    name, label = active_bed_name()
    check("활성 베드 이름을 안다", bool(label), f"{name} = {label}")
    check("창들이 _bed_config_path 로 활성 베드를 쓴다",
          "return active_bed_config_path()" in src)
    check("화면에 어느 베드인지 표시한다", "self.bed_var" in src)

    print("[베드] 버튼")
    labels = {c["label"] for c in COMMANDS}
    check("[베드 전환] 있다", "베드 전환" in labels)
    check("[펠티어 교시] 있다", "펠티어 교시" in labels)
    sw = next(c for c in COMMANDS if c["label"] == "베드 전환")
    check("switch_bed.py --toggle 을 부른다",
          "switch_bed.py --toggle" in sw["command"])
    pe = next(c for c in COMMANDS if c["label"] == "펠티어 교시")
    check("--bed peltier 로 교시한다", "--bed peltier" in pe["command"])


def test_peltier_section():
    """펠티어 버튼은 **자기 절**에 모여 있고, 활성 베드와 무관하게 동작해야 한다."""
    print("[펠티어 절] 버튼이 한 곳에 모여 있다")
    sec = next((x for x in WORKFLOW if x["section"].startswith("3b.")), None)
    check("3b 절이 있다", sec is not None, sec["section"] if sec else "")
    if not sec:
        return
    labels = {c["label"] for c in COMMANDS}
    for it in sec["items"]:
        check(f"'{it}' 버튼 실재", it in labels)
    teach = next(x for x in WORKFLOW if x["section"].startswith("3. "))
    check("Teaching 절에 펠티어 항목이 안 섞여 있다",
          not any("펠티어" in i for i in teach["items"]), str(teach["items"][:3]))

    print("[펠티어 절] 활성 베드와 무관하게 펠티어를 쓴다")
    for lbl in ("펠티어 교시", "펠티어 중간 위치",
                "펠티어 원 그리기", "펠티어 원 그리기 (공중)"):
        cmd = next(c for c in COMMANDS if c["label"] == lbl)["command"]
        check(f"'{lbl}' 에 --bed peltier", "--bed peltier" in cmd)
    air = next(c for c in COMMANDS if c["label"] == "펠티어 원 그리기 (공중)")["command"]
    # 값을 박아두면 높이를 조정할 때마다 시험이 깨진다. **판에 안 붙을 만큼
    # 띄우는지**만 본다 (교시 높이가 조금 틀려도 노즐이 판을 안 치는 여유).
    m = re.search(r"--hover\s+(\d+(?:\.\d+)?)", air)
    check("공중 버튼에 --hover 가 있다", m is not None)
    if m:
        check("판에 안 붙을 만큼 띄운다 (>=10mm)", float(m.group(1)) >= 10.0,
              f"{m.group(1)}mm")
    ground = next(c for c in COMMANDS if c["label"] == "펠티어 원 그리기")["command"]
    check("판 버튼은 hover 지정 없음(기본 0)", "--hover" not in ground)


def main():
    for fn in (test_real_process_counts,
               test_terminal_wrapper_is_not_the_program,
               test_ghost_detection,
               test_ghost_case_that_actually_happened,
               test_every_node_check_has_a_process_pattern,
               test_snapshot_excludes_self,
               test_button_wiring,
               test_plane_calibration_button,
               test_active_bed_wiring,
               test_peltier_section):
        fn()
        print()
    print(f"{OK}개 통과, {FAIL}개 실패")
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
