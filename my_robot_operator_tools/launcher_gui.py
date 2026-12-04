import argparse
import glob
import importlib.util
import json
import os
import signal
import math
import shlex
import shutil
import statistics
import subprocess
import sys
import time
import tkinter as tk
from tkinter import messagebox, ttk
import tkinter.font as tkfont
import yaml

import rclpy
import tf2_ros
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from builtin_interfaces.msg import Duration as RosDuration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance, JointTrajectoryControllerState
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetPositionFK, GetPositionIK
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32MultiArray, Int32MultiArray, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


HOME = os.path.expanduser("~")
HOME_ZERO_LOCK = "/tmp/robot_home_zero_active"
EXTRUDER_COMMAND_TOPIC = "/extruder/command"
EXTRUDER_STATUS_TOPIC = "/extruder/status"
# (펌웨어 v2부터 압출기는 1채널 — 모터 이름 인자가 없어졌다)
# ⚠️ 베드가 둘이다 (경사/펠티어, 2026-09-06). 경로를 박아두면 펠티어로 전환해도
#    런처만 경사 설정을 읽고 쓴다 — Z 보정을 엉뚱한 베드에 저장하게 된다.
#    cubemars 의 bed_config_io.resolve_config() 가 활성 베드를 알고 있으므로 그걸 쓴다.
CUBEMARS_SCRIPTS = os.path.join(HOME, "cubemars_ros2_control", "scripts")
BED_CONFIG_FALLBACK = os.path.join(HOME, "cubemars_ros2_control", "config", "bed_config.yaml")


def bed_config_io_module():
    """cubemars 의 bed_config_io. 없으면 None (구버전 체크아웃 등)."""
    if CUBEMARS_SCRIPTS not in sys.path:
        sys.path.insert(0, CUBEMARS_SCRIPTS)
    try:
        import bed_config_io
        return bed_config_io
    except Exception:                                             # noqa: BLE001
        return None


def active_bed_config_path():
    """지금 활성인 베드의 설정 경로. 알 수 없으면 경사 베드."""
    mod = bed_config_io_module()
    if mod is None or not hasattr(mod, "resolve_config"):
        return BED_CONFIG_FALLBACK
    try:
        return mod.resolve_config()[0]
    except Exception:                                             # noqa: BLE001
        return BED_CONFIG_FALLBACK


def active_bed_name():
    """활성 베드 이름과 라벨. 알 수 없으면 (None, "")."""
    mod = bed_config_io_module()
    if mod is None or not hasattr(mod, "active_bed"):
        return None, ""
    try:
        name = mod.active_bed()
        return name, mod.bed_label(name)
    except Exception:                                             # noqa: BLE001
        return None, ""
REPORT_ARCHIVER = os.path.join(HOME, "experiment_records", "archive_run_outputs.sh")
# 인쇄할 때 자동으로 찍기: 런 앞뒤로 관제 카메라 서버에 알리는 도구 (camera_run.py, 2026-12-04)
CAMERA_RUN = os.path.join(os.path.dirname(os.path.abspath(__file__)), "camera_run.py")

# ── Lavender 테마 (2026-10-16, 사용자 디자인 시스템 "Lavender Research Presentation") ──
# 흰 바탕 + 연보라 카드 + Pretendard. 색은 뜻으로만 쓴다: 초록 = 켜짐·정상, 회색 = 꺼짐(문제 아님),
# 주황 = 주의, 코랄 = 문제·정지. 보라는 구조(단계 띠, 선택)와 아주 적은 강조에만.
# 옛 이름(BG_DARK, MINT ...)은 다른 창들이 그대로 쓰므로 이름은 두고 값만 바꿨다.
WHITE = "#FFFFFF"
LAVENDER_50 = "#F3EFF8"     # 주요 묶음 바탕 (단계 띠, 펠티어 묶음)
LAVENDER_100 = "#E8E2F3"
LAVENDER_200 = "#D7CAE9"
LAVENDER_300 = "#C2B1DF"
CARD_FILL = "#F4F2F7"       # 기본 카드
PURPLE_600 = "#9558B2"
PURPLE_800 = "#69328A"
GRAY_050 = "#F7F7F8"
GRAY_100 = "#EEEEF1"
GRAY_300 = "#D5D7DB"
GRAY_500 = "#9AA0A8"
GRAY_700 = "#4A515A"
INK = "#171717"

BG_DARK = WHITE             # 창 바탕
BG_PANEL = GRAY_050         # 패널 안
BG_CARD = CARD_FILL
BORDER = GRAY_300
TEXT = INK
TEXT_DIM = GRAY_700
MINT = PURPLE_600           # 옛 민트 강조 자리 (제목·값)
GREEN = "#43B66F"           # 점·채움용
GREEN_TEXT = "#237A4B"      # 글자용 (흰 바탕 5.3:1)
RED = "#EB5548"             # 코랄
RED_DARK = "#D23F33"
AMBER = "#EF9231"           # 채움·점
AMBER_TEXT = "#9A3412"      # 글자용 (회색 버튼 위 6.3:1)
OFF_GRAY = GRAY_500         # 꺼짐 (빨강 아님) — 장식용, 글자에는 OFF_TEXT
OFF_TEXT = GRAY_700         # 꺼짐 글자 (카드 위 7:1)
OFF_DOT = "#7A818A"         # 꺼짐 점 (카드 위 3.5:1)
RED_TEXT = "#B83226"        # 작은 빨강 글자 (흰·회색 바탕 5:1 이상)
RED_BANNER = "#B83226"      # 빨강 경보 배너 바탕 (흰 글자 6:1)
PRIMARY_BG = PURPLE_600     # 단계의 대표 버튼 하나만
PRIMARY_HOVER = PURPLE_800

# 작업 흐름 버튼 격자의 열 수. 창이 좁으면 2로, 넓으면 4로 올리면 된다.
GRID_COLUMNS = 3

BTN_BG = GRAY_100
BTN_HOVER = LAVENDER_100
BTN_DIS_BG = GRAY_050
BTN_DIS_FG = "#B4B8BF"
STOP_BG = "#FCE8E6"
STOP_HOVER = "#F9D3CF"
STOP_FG = "#B8382D"
STOP_FG_HOVER = "#9F2E24"
STOP_BORDER = "#F2C4BF"
STOP_DIS_BG = "#FBF3F2"
STOP_DIS_FG = "#D9A39D"

# ── 글꼴 ── 디자인 시스템은 Pretendard 하나. 없으면 Noto Sans CJK KR, 그것도 없으면 Sans.
# 실제 고르기는 _resolve_fonts(root) (Tk 창이 생긴 뒤라야 글꼴 목록을 볼 수 있다).
# 실시간 숫자(관절각·전류·XYZ)만 자리가 흔들리지 않게 고정폭(MONO)을 쓴다.
FONT = "Sans"
FONT_MED = None             # Medium 글꼴 이름 (없으면 FONT)
FONT_SEMI = None            # SemiBold 글꼴 이름 (없으면 FONT bold)
MONO = "Monospace"


def F(size):
    """본문 글꼴."""
    return (FONT, size)


def FM(size):
    """소제목·보조 강조 (Medium)."""
    return (FONT_MED, size) if FONT_MED else (FONT, size)


def FB(size):
    """제목·핵심 수치 (SemiBold, 없으면 bold)."""
    return (FONT_SEMI, size) if FONT_SEMI else (FONT, size, "bold")


def _font_variant(root, fam, base):
    """fam 이 base 와 같은 글꼴 계열의 다른 굵기로 실제로 풀리면 True.

    fontconfig 는 Pretendard-SemiBold.otf 를 'Pretendard' + 보조 이름 'Pretendard SemiBold' 로 등록하는데,
    Tk families() 에는 첫 이름만 보여서 목록 검사로는 못 찾는다. 같은 계열로 풀리는지와 폭이 다른지로 본다.
    """
    try:
        f = tkfont.Font(root=root, family=fam, size=24)
        b = tkfont.Font(root=root, family=base, size=24)
        if f.actual("family") != b.actual("family"):
            return False
        sample = "가나다라 ABCD 1234"
        return f.measure(sample) != b.measure(sample)
    except tk.TclError:
        return False


def _resolve_fonts(root):
    global FONT, FONT_MED, FONT_SEMI
    try:
        fams = set(tkfont.families(root))
    except tk.TclError:
        return
    if "Pretendard" in fams:
        FONT = "Pretendard"
        FONT_MED = "Pretendard Medium" if _font_variant(root, "Pretendard Medium", FONT) else None
        FONT_SEMI = "Pretendard SemiBold" if _font_variant(root, "Pretendard SemiBold", FONT) else None
    elif "Noto Sans CJK KR" in fams:
        FONT = "Noto Sans CJK KR"
        FONT_MED = "Noto Sans CJK KR Medium" if "Noto Sans CJK KR Medium" in fams else None
        FONT_SEMI = None
    else:
        return
    # ttk 위젯·메시지 상자처럼 글꼴을 따로 안 준 곳도 같은 글꼴로
    for name in ("TkDefaultFont", "TkTextFont", "TkMenuFont", "TkHeadingFont",
                 "TkCaptionFont", "TkTooltipFont", "TkIconFont"):
        try:
            tkfont.nametofont(name, root).configure(family=FONT)
        except (tk.TclError, TypeError):
            pass


def _mix(a, b, k):
    """색 a -> b 사이 k(0~1) 지점."""
    pa = [int(a[i:i + 2], 16) for i in (1, 3, 5)]
    pb = [int(b[i:i + 2], 16) for i in (1, 3, 5)]
    return "#%02x%02x%02x" % tuple(round(x + (y - x) * k) for x, y in zip(pa, pb))


GRADIENT_STOPS = [(0.0, LAVENDER_300), (0.35, "#DDD3ED"), (0.70, LAVENDER_50), (1.0, WHITE)]


def _gradient_strip(parent, height=6):
    """창 맨 위 얇은 라벤더 그라데이션 띠 (디자인 시스템의 시그니처, 장식 전용)."""
    c = tk.Canvas(parent, height=height, bg=WHITE, highlightthickness=0, bd=0)
    c.pack(fill="x", side="top")

    def redraw(_e=None):
        c.delete("all")
        w = max(c.winfo_width(), 1)
        for x in range(0, w, 4):
            t = x / w
            col = GRADIENT_STOPS[-1][1]
            for (t0, c0), (t1, c1) in zip(GRADIENT_STOPS, GRADIENT_STOPS[1:]):
                if t0 <= t <= t1:
                    col = _mix(c0, c1, (t - t0) / (t1 - t0))
                    break
            c.create_rectangle(x, 0, x + 4, height, fill=col, outline=col)
    c.bind("<Configure>", redraw)
    return c


class RoundedCard(tk.Frame):
    """둥근 모서리 카드. 뒤에 깐 캔버스가 둥근 사각형을 그리고, 내용은 self.body 에 넣는다.

    크기는 보통 프레임처럼 내용(body)이 정한다. 캔버스 안에 창으로 넣는 방식은 처음에 카드가
    작으면 내용이 보이는 영역 밖이라 Tk 가 크기 계산을 안 해서 카드가 납작하게 굳었다 (10-16 미리보기).
    """

    def __init__(self, master, fill=CARD_FILL, radius=18, pad=16, bg=None, **kw):
        if bg is None:
            try:
                bg = master.cget("bg")
            except tk.TclError:
                bg = WHITE
        super().__init__(master, bg=bg, **kw)
        self.fill, self.radius = fill, radius
        self._cv = tk.Canvas(self, bg=bg, highlightthickness=0, bd=0)
        self._cv.place(x=0, y=0, relwidth=1, relheight=1)
        self.tk.call("lower", self._cv._w)          # Canvas.lower 는 아이템용이라 위젯은 이렇게
        self.body = tk.Frame(self, bg=fill)
        self.body.pack(fill="both", expand=True, padx=pad, pady=pad)
        self._cv.bind("<Configure>", lambda e: self._draw(e.width, e.height))

    def _draw(self, w, h):
        c = self._cv
        c.delete("card")
        r = max(2, min(self.radius, w // 2, h // 2))
        x1, y1, x2, y2 = 0, 0, w - 1, h - 1
        pts = [x1 + r, y1, x1 + r, y1, x2 - r, y1, x2 - r, y1, x2, y1, x2, y1 + r, x2, y1 + r,
               x2, y2 - r, x2, y2 - r, x2, y2, x2 - r, y2, x2 - r, y2, x1 + r, y2, x1 + r, y2,
               x1, y2, x1, y2 - r, x1, y2 - r, x1, y1 + r, x1, y1 + r, x1, y1]
        c.create_polygon(pts, smooth=True, fill=self.fill, outline=self.fill, tags="card")

SETUP_LINES = [
    "source /opt/ros/humble/setup.bash",
    f'if [ -f "{HOME}/ros2_ws/install/setup.bash" ]; then source "{HOME}/ros2_ws/install/setup.bash"; fi',
    f'if [ -f "{HOME}/cubemars_ros2_control/install/setup.bash" ]; then source "{HOME}/cubemars_ros2_control/install/setup.bash"; fi',
]

JOINT_NAMES = [
    "link1_1_joint",
    "link2_1_joint",
    "link3_1_joint",
    "link4_1_joint",
    "link5_1_joint",
    "link6_1_joint",
]

# ⚠️ cubemars 의 URDF / ros2_control / scripts/probe_joint.py 와 **같이** 유지할 것.
# J5는 2026-08-25에 -20~+310 -> -180~+180 으로 넓혔다. 경사 기판에서 노즐을 판
# 법선에 세우면 J5가 음수로 내려가는데, 하한 -20°가 20° 판에서 이미 걸렸다
# (실측: 26° 판은 5지점 전부 IK 거부, 20°는 여유 0.5°). 옛 범위는 원래 -200~+120을
# 영점만 옮겨 적은 것이라 -20°에 물리적 근거가 없었고 기계적 스토퍼도 없다.
JOINT_LIMITS_DEG = [
    (-315.0, 315.0),
    ( -90.0,  90.0),
    ( -20.0, 270.0),
    ( -90.0,  90.0),
    (-180.0, 180.0),
    ( -95.0,  95.0),
]

SAFE_POSES_DEG = {
    "Home":  [ 0.0,   0.0,  0.0, 0.0,  0.0, 0.0],
    "Ready": [ 0.0, -45.0, 90.0, 0.0, 45.0, 0.0],
    "Work":  [11.5, -28.6, 68.8, 0.0, 28.6, 0.0],
}


def _camera_hook(run_type, log_prefix):
    """인쇄 앞뒤로 관제 카메라 서버에 '시작·끝' 을 알리는 셸 조각 셋 (시작, 종료 코드 챙기기, 끝).

    서버는 그 사이에 사진·빨리 감기 영상을 찍어 이 런의 기록 폴더(auto/<런 번호>/camera)에 넣는다.
    ⚠️ 로봇 쪽을 막거나 바꾸지 않는다:
       - 시작 알림은 뒤에서 돈다 (기다리지 않는다). 입력·출력을 끊어, 인쇄 스크립트가 터미널에서
         묻는 것(높이 등)을 가로채지 않는다. 서버가 죽어 있어도 인쇄는 그대로 시작한다.
       - 끝 알림은 인쇄와 보관이 다 끝난 뒤, 10초 제한으로. 실패해도 종료 코드($rc)는 그대로다.
       - 작은따옴표를 쓰지 않는다 (build_shell_script 가 명령 전체를 echo '...' 로 한 번 찍는다).
    """
    hook = shlex.quote(CAMERA_RUN)
    start = (f'( timeout 30 python3 {hook} start --id "$run_stamp" --type {shlex.quote(run_type)} '
             f'--name {shlex.quote(log_prefix)} --log "$run_log" --pid $$ '
             '</dev/null >/dev/null 2>&1 & ); ')
    keep_rc = 'cam_rc=$rc; '        # 보관 단계가 $rc 를 바꾸기 전의, 인쇄 명령 자체의 종료 코드
    stop = (f'timeout 10 python3 {hook} stop --id "$run_stamp" --rc "$cam_rc" --log "$run_log" '
            '</dev/null || true; ')
    return start, keep_rc, stop


def _report_run_command(
        run_type, log_prefix, motion_command, source_scripts, input_file=None,
        requested_layers=None, perimeter_only=False, camera=True):
    """Wrap a motion command with a unique log and report-artifact archive step.

    camera=True 면 인쇄 앞뒤로 관제 카메라에 알린다 (_camera_hook). 로봇이 안 움직이는 검사 실행은 False.
    """
    cam_start, cam_keep_rc, cam_stop = _camera_hook(run_type, log_prefix) if camera else ("", "", "")
    archive_parts = [
        shlex.quote(REPORT_ARCHIVER),
        '--run-id "$run_stamp"',
        f"--run-type {shlex.quote(run_type)}",
        '--exit-code "$rc"',
        '--started-at "$run_started"',
        '--log "$run_log"',
    ]
    for source_script in source_scripts:
        archive_parts.append(f"--source-script {shlex.quote(source_script)}")
    if input_file:
        archive_parts.append(f"--input-file {shlex.quote(input_file)}")
    if requested_layers is not None:
        archive_parts.append(f"--requested-layers {int(requested_layers)}")
    if perimeter_only:
        archive_parts.append("--perimeter-only")
    archive_command = " ".join(archive_parts)

    return (
        "set -o pipefail; "
        'run_stamp=$(date +%Y%m%d_%H%M%S); '
        'run_started=$(date +%s.%N); '
        f'mkdir -p {shlex.quote(os.path.join(HOME, "run_logs"))}; '
        f'run_log={shlex.quote(os.path.join(HOME, "run_logs"))}/'
        f'{shlex.quote(log_prefix)}_$run_stamp.txt; '
        + cam_start +
        "{ " + motion_command + '; } 2>&1 | tee "$run_log"; '
        'rc=$?; '
        + cam_keep_rc
        + archive_command
        + '; archive_rc=$?; '
        'if [ "$archive_rc" -ne 0 ]; then '
        'echo "[archive] report archive failed with status $archive_rc"; '
        'if [ "$rc" -eq 0 ]; then rc=$archive_rc; fi; '
        'fi; '
        + cam_stop +
        'exit "$rc"'
    )

COMMANDS = [
    {
        "label": "Home Zero",
        "description": "확인 후 모든 Joint를 [0,0,0,0,0,0]으로 천천히 이동.",
        "title": "Home Zero",
        "command": f'cd "{HOME}/cubemars_ros2_control" && python3 scripts/move_home_zero.py --duration 60 --max-speed-deg-s 1.0 --segment-deg 2.0',
    },
    {
        "label": "Confirm J2+J4 Stopper",
        "description": "Robot Launch 중 J2/J4 스토퍼 위치 확인 → 자동 이동 후 set_origin.\n"
                       "J2·J4 모두 반대쪽 스토퍼(−95°, 2026-08-06 베드 충돌 회피).",
        "title": "Confirm J2+J4 Stopper",
        "command": 'ros2 topic pub --once /j2j4_origin/confirm_stopper std_msgs/msg/Empty "{}"',
    },
    {
        "label": "J2+J4 Free",
        "description": "J2/J4 전류 OFF → 손으로 스토퍼까지 이동 가능.\n"
                       "J2·J4 모두 반대쪽 스토퍼(시계방향 끝)까지 미세요.",
        "title": "J2+J4 Free",
        "command": 'ros2 topic pub --once /j2j4_origin/free std_msgs/msg/Bool "{data: true}"',
    },
    {
        "label": "Set J2+J4 Origin",
        "description": "스토퍼에서 자동 이동(J2·J4 각 −95°) 후 write_set_origin.\n"
                       "누르기 전에 두 관절 모두 반대쪽 스토퍼에 밀어둘 것.",
        "title": "Set J2+J4 Origin",
        "command": 'ros2 topic pub --once /manual_origin/set_origin_joints std_msgs/msg/Int32MultiArray "{data: [2, 4]}"',
    },
    {
        "label": "Robot Launch",
        "description": "로봇 Bringup 시작. 홀센서 제거됨(2026-07-15) — 호밍 없이 바로 READY.\n"
                       "RViz는 안 뜬다(gui:=false). 필요하면 gui:=true로 직접 실행.",
        "title": "Robot Launch",
        "command": ("ros2 launch my_robot_ros2_control my_robot.launch.py "
                    "use_hall_homing:=false gui:=false"),
    },
    {
        "label": "Robot Launch 50Hz",
        "description": "Homing 없음. CubeMars CAN 명령 속도: 50Hz.",
        "title": "Robot Launch 50Hz",
        "command": (
            "ros2 launch my_robot_ros2_control my_robot.launch.py "
            "use_hall_homing:=false gui:=false "
            "trajectory_command_rate_hz:=50.0"
        ),
    },
    {
        "label": "Robot Launch 20Hz",
        "description": "Homing 없음. CubeMars CAN 명령 속도: 20Hz.",
        "title": "Robot Launch 20Hz",
        "command": (
            "ros2 launch my_robot_ros2_control my_robot.launch.py "
            "use_hall_homing:=false gui:=false "
            "trajectory_command_rate_hz:=20.0"
        ),
    },
    {
        "label": "MoveIt Launch",
        "description": "Homing 완료 후 MoveIt 시작.",
        "title": "MoveIt Launch",
        "command": "ros2 launch my_robot_ros2_control moveit.launch.py",
    },
    {
        "label": "Bed Free ON",
        "description": "손교시용. 6축 duty 0% — 팔이 흐물해진다 (받치고 누를 것).\n"
                       "런처가 직접 보낸다 (터미널 1회 발행은 로봇이 가끔 못 받았다).",
        "title": "Bed Free ON",
        "command": "__bedfree_on__",
    },
    {
        "label": "Bed Free OFF",
        "description": "손교시 종료. 먼저 JTC 홀드 점을 지금 자세로 맞춘 뒤 끈다.\n"
                       "(예전엔 끄는 순간 팔이 Bed Free 전 자세로 2~4초 되돌아갔다)",
        "title": "Bed Free OFF",
        "command": "__bedfree_off__",
    },
    {
        "label": "베드 전환",
        "description": "경사 베드 ↔ 펠티어 판 전환. 두 베드는 **서로 독립**이라\n"
                       "설정 파일이 따로 있고, 교시가 서로를 안 덮어쓴다.\n"
                       "지금 어느 것이 활성인지와 각 베드의 교시 상태를 보여준다.\n"
                       "⚠️ 교시가 없는 베드로는 전환하지 않는다 — 그 좌표로 인쇄하면\n"
                       "   노즐이 엉뚱한 곳을 친다.\n"
                       "새 베드 교시: [Teach Bed 4-Point] 전에 여기서 전환할 수 없으므로\n"
                       "터미널에서 `teach_bed_four_points.py --bed peltier` 로 첫 교시.",
        "title": "베드 전환 (경사 ↔ 펠티어)",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/switch_bed.py --toggle'
        ),
    },
    {
        "label": "펠티어 교시",
        "description": "펠티어 판을 4점 교시한다 (경사 베드 설정을 안 건드림).\n"
                       "첫 교시면 설정 파일을 새로 만든다 — 충돌·압출 설정은\n"
                       "경사 베드에서 물려받고 교시값만 비운 상태로 시작한다.\n"
                       "교시 후 [베드 전환]으로 활성화하면 모든 도구가 이걸 쓴다.",
        "title": "펠티어 판 4점 교시",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/teach_bed_four_points.py --bed peltier'
        ),
    },
    {
        "label": "펠티어 2점 교시",
        "description": "펠티어 판을 **앞쪽 두 점**(좌앞·우앞)만 짚어서 교시한다.\n"
                       "위치·방향·가로폭이 실측에서 나온다 (세로는 기존 값).\n"
                       "펠티어는 0° 평면이므로 각도 물으면 **0**을 넣으면 된다.\n"
                       "경사 베드 설정은 안 건드린다.\n"
                       "⚠️ 판을 처음 교시하는 것이면 [펠티어 교시](4점)로 세로까지 잡을 것.",
        "title": "펠티어 판 2점 교시 (앞 변)",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/teach_bed_two_points.py --edge front --bed peltier'
        ),
    },
    {
        "label": "펠티어 중간 위치",
        "description": "펠티어 판 기준 경유 자세를 **계산**해서 저장한다.\n"
                       "판 중앙 위 40mm, 노즐은 판에 수직. 로봇은 안 움직인다.\n"
                       "⚠️ 펠티어 교시 뒤에 반드시 한 번. 안 하면 경사 베드 시드로\n"
                       "   IK가 가드에 걸려 원 그리기가 막힌다.",
        "title": "펠티어 중간 위치 자동 계산",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/teach_approach_pose.py --auto --bed peltier'
        ),
    },
    {
        "label": "펠티어 원 그리기 (공중)",
        "description": "펠티어 판 위 공중에서 원 궤적만 확인 (재료 안 나옴).\n"
                       "**높이를 터미널에서 물어본다** (엔터 = 15mm).\n"
                       "활성 베드와 무관하게 **펠티어 설정**으로 그린다.\n"
                       "처음엔 항상 이걸 먼저 — 판에 붙이기 전에 경로를 눈으로 본다.",
        "title": "펠티어 원 그리기 (공중 10mm)",
        "command": _report_run_command(
            "peltier_circle_air",
            "peltier_circle_air",
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/draw_circle.py --bed peltier --hover 15 --ask-hover',
            [f"{HOME}/cubemars_ros2_control/scripts/draw_circle.py"],
        ),
    },
    {
        "label": "펠티어 원 그리기",
        "description": "펠티어 판에 붙여서 원을 그린다 (시작 높이 0).\n"
                       "활성 베드와 무관하게 **펠티어 설정**으로 그린다.\n"
                       "⚠️ [펠티어 원 그리기 (공중)]으로 먼저 확인할 것.",
        "title": "펠티어 원 그리기",
        "command": _report_run_command(
            "peltier_circle",
            "peltier_circle",
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/draw_circle.py --bed peltier',
            [f"{HOME}/cubemars_ros2_control/scripts/draw_circle.py"],
        ),
    },
    {
        "label": "Teach Bed 4-Point",
        "description": "베드 4개 홈에서 TCP 좌표를 저장하고 베드 평면/축을 보정.",
        "title": "Teach Bed 4-Point",
        "command": f'cd "{HOME}/cubemars_ros2_control" && python3 scripts/teach_bed_four_points.py',
    },
    {
        "label": "Bed Z 검증",
        "description": "교시된 평면이 진짜 그 높이인지 종이 테스트로 확인 (5지점).\n"
                       "↓로 0.1mm씩 내려서 종이가 끌리면 t. 평균오차·기울기를 계산해준다.\n"
                       "⚠️ 1점 교시 뒤에는 꼭 돌릴 것 — 나머지 3점은 계산값이다.",
        "title": "Bed Z 검증",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/verify_bed_z.py'
        ),
    },
    {
        "label": "베드 평면 교정",
        "description": "종이 테스트 5지점으로 **평면을 다시 재서 교시값을 고친다**.\n"
                       "손으로 짚은 평면은 각도 오차가 4°인데(누르는 힘 편차 ~1mm /\n"
                       "판 55mm), 로봇이 0.1mm씩 내려가며 재면 0.2°가 된다.\n"
                       "[Bed Z 검증]과 조작은 같다 — ↓로 내리다 종이가 끌리면 t.\n"
                       "차이는 결과를 저장하느냐다 (확인 후 y/N).\n"
                       "⚠️ 전제: **교시 평면이 실제 판에서 5mm 안쪽**이어야 한다.\n"
                       "   이건 보정이지 재구성이 아니다 — 출발 높이가 교시 평면 +5mm라,\n"
                       "   실제 판이 그보다 위에 있으면 내려가기 전에 박는다.\n"
                       "   경사 판을 flatten_z=Y로 교시했으면(기울기 삭제) 여기 해당한다.\n"
                       "   → 그때는 이 버튼이 아니라 **재교시**가 답이다.\n"
                       "⚠️ 법선·축·원점·노즐 자세를 같이 갱신하고 Z 보정은 0으로 돌린다.\n"
                       "   경사 베드에서 특히 필요 — 5° 같은 낮은 각도는 이걸 거쳐야 유효.",
        "title": "베드 평면 교정 (종이 프로브)",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/verify_bed_z.py --fit-plane'
        ),
    },
    {
        "label": "중간 위치 자동",
        "description": "손으로 잡지 말고 **교시된 판에서 계산**해서 저장한다.\n"
                       "판 중앙 위 40mm, 노즐은 판 법선에 수직 — 판을 알면 도출되는 값이다.\n"
                       "5지점까지 이탈이 가드(34°) 안에 드는지 검증하고 저장한다.\n"
                       "⚠️ 로봇은 안 움직인다 (IK 조회 + 설정 저장만).\n"
                       "⚠️ 4점 교시를 다시 하면 이것도 다시 눌러야 한다.",
        "title": "중간 위치 자동 계산",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/teach_approach_pose.py --auto'
        ),
    },
    {
        "label": "중간 위치 교시",
        "description": "판으로 가는 길목 자세를 저장한다. 로봇을 안 움직인다.\n"
                       "[Bed Free ON]으로 흐물하게 만들고 손으로 자세를 잡은 뒤 Enter.\n"
                       "⚠️ 영점에서 판까지는 80~90°라 IK 가드(34°)에 막힌다. 그래서\n"
                       "   도구들이 여기를 먼저 거쳐 간다. 이게 없으면 판 근처에서만 돌아간다.\n"
                       "베드 교시하러 팔을 끌고 갈 때 지나가는 자세를 그대로 저장하면 된다.",
        "title": "중간 위치 교시",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/teach_approach_pose.py'
        ),
    },
    {
        "label": "베드 코너 순회",
        "description": "네 모서리 + 중앙을 5mm 띄운 채로 돌며 눈으로 확인한다 (판에 안 닿음).\n"
                       "노즐 끝이 진짜 모서리를 가리키는지만 보면 된다.\n"
                       "Enter 다음, b 이전, d 2mm 더 내려서 자세히, q 종료.\n"
                       "⚠️ 1점 교시 직후 이것부터. 축·크기가 맞는지 보는 유일한 검사다\n"
                       "   ([Bed Z 검증]·[긋기]는 높이만 본다 — 축이 틀린 건 못 잡는다).",
        "title": "베드 코너 순회",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/verify_bed_z.py --tour'
        ),
    },
    {
        "label": "스탠바이 이동",
        "description": "교시된 중간 위치로만 이동하고 끝낸다 (판은 안 건드림).\n"
                       "그리기 전에 여기 나와서 압출을 미리 걸어 안정시키는 용도.\n"
                       "그래야 첫 층 시작부에 재료가 안 나오는 구간이 안 생긴다.\n"
                       "⚠️ [중간 위치 교시]가 안 돼 있으면 베드 교시 자세로 간다 —\n"
                       "   그건 노즐이 판에 붙어 있어서 압출하면 판에 쏟는다.",
        "title": "스탠바이 이동",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/verify_bed_z.py --standby'
        ),
    },
    {
        "label": "Bed Z 긋기",
        "description": "판 위 일정 높이를 유지하며 베드 u축·v축으로 한 줄씩 긋는다 (십자).\n"
                       "종이를 깔고 보면 어디가 뜨고 어디가 닿는지 구간이 다 보인다.\n"
                       "Enter로 한 패스, ↓↑로 0.1mm 조절, m으로 그 자리 기록.\n"
                       "⚠️ +2mm에서 시작한다. [Bed Z 검증]으로 편차를 먼저 알고 오면 빠르다.",
        "title": "Bed Z 긋기",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/verify_bed_z.py --sweep both'
        ),
    },
    {
        "label": "Teach Bed 1-Point",
        "description": "한 모서리(기본 우뒤)만 짚는다. 축·크기는 기존 교시값을 물려받는다.\n"
                       "짚는 횟수가 절반이라 플레이트에 부딪힐 위험이 적다.\n"
                       "⚠️ 방향은 안 정해진다 — 베드를 돌렸으면 2-Point를 써야 한다.",
        "title": "Teach Bed 1-Point",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/teach_bed_one_point.py --corner back_right'
        ),
    },
    {
        "label": "경사 2점 교시",
        "description": "기울인 판을 **앞쪽 두 점**(좌앞·우앞)만 짚어서 교시한다.\n"
                       "앞 변은 같은 높이의 수평선이라 둘 다 짚기 쉽고,\n"
                       "**그 변이 곧 기울기 회전축**이라 각도만 주면 평면이 정해진다.\n"
                       "위치·방향·가로폭이 실측에서 나온다 (세로는 기존 값).\n"
                       "⚠️ 1점(중앙)은 방향을 모른다 — 판을 옮겼으면 이걸 쓴다.\n"
                       "⚠️ 판 뒤쪽이 **높으면** 터미널에서 --back-high 를 붙여 다시.",
        "title": "경사 판 2점 교시 (앞 변 + 각도)",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/teach_bed_two_points.py --edge front'
        ),
    },
    {
        "label": "경사 1점 교시",
        "description": "기울인 판을 **한 점만 짚어서** 교시한다.\n"
                       "각도는 어댑터 설계값을 입력하고, 축·크기는 기존 교시를 물려받는다.\n"
                       "4점은 뒤쪽 귀퉁이가 벌어져 '사각형이 아님'으로 거부되기 쉽다 —\n"
                       "각도를 입력으로 받는 이상 네 점은 위치·크기만 정하므로 한 점이면 된다.\n"
                       "⚠️ 판을 회전시켰거나 크기가 달라졌으면 4점을 써야 한다\n"
                       "   (축·크기를 물려받기 때문).\n"
                       "각도는 터미널에서 물어본다 (엔터=기존 값 유지).\n"
                       "**판 한가운데**를 짚는다 — 기울인 판에서 모서리보다 닿기 쉽고,\n"
                       "짚기 오차가 판 전체에 대칭으로 퍼진다.",
        "title": "경사 판 1점 교시 (각도 입력)",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/teach_bed_one_point.py --corner center'
        ),
    },
    {
        "label": "Teach Bed 2-Point",
        "description": "우앞·우뒤 2점만 실측하고 가로폭은 입력값으로 합성.\n"
                       "플레이트가 높아 4점을 못 짚을 때. 폭·오프셋은 창에서 입력.\n"
                       "로봇을 안 움직이므로 Bed Free로 손교시 가능.",
        "title": "Teach Bed 2-Point",
        "command": "__teach2p__",
    },
    {
        "label": "Teach Bed (Joints)",
        "description": "bed_config.yaml의 조인트 각도로 이동 후 TCP 위치 자동 저장.",
        "title": "Teach Bed (Joints)",
        "command": f'cd "{HOME}/cubemars_ros2_control" && python3 scripts/teach_bed_by_joints.py',
    },
    {
        "label": "Run Stacking",
        "description": "평면 레이어 모션 실행. CSV·PNG·로그·설정을 보고서 폴더에 자동 보관.",
        "title": "Run Stacking",
        "command": _report_run_command(
            "stacking",
            "stacking",
            f'cd "{HOME}/cubemars_ros2_control" && python3 scripts/planar_layer_motion.py',
            [f"{HOME}/cubemars_ros2_control/scripts/planar_layer_motion.py"],
        ),
    },
    {
        "label": "STL 궤적(테스트)",
        "description": "별 도형 슬라이스 후 1층 외곽선만 로봇으로 궤적 실행 (익스트루더 X). 처음 확인용. 로그: ~/run_logs/",
        "title": "STL 궤적 테스트 (별/1층 외곽선)",
        "command": _report_run_command(
            "stl_test",
            "stl_test",
            f'cd "{HOME}/robot_mini_slicer" && python3 slice_cli.py --shape star --fit 45 '
            f'-o output/star_fit45.json && cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/toolpath_layer_motion.py '
            f'--toolpath "{HOME}/robot_mini_slicer/output/star_fit45.json" '
            f'--max-layers 1 --perimeter-only',
            [
                f"{HOME}/cubemars_ros2_control/scripts/toolpath_layer_motion.py",
                f"{HOME}/cubemars_ros2_control/scripts/planar_layer_motion.py",
            ],
            input_file=f"{HOME}/robot_mini_slicer/output/star_fit45.json",
            requested_layers=1,
            perimeter_only=True,
        ),
    },
    {
        "label": "STL 궤적(전체)",
        "description": "별 도형 슬라이스 후 전체 층(외곽선+인필) 로봇으로 궤적 실행 (익스트루더 X). 로그: ~/run_logs/",
        "title": "STL 궤적 전체 (별/전층 인필포함)",
        "command": _report_run_command(
            "stl_full",
            "stl_full",
            f'cd "{HOME}/robot_mini_slicer" && python3 slice_cli.py --shape star --fit 45 '
            f'-o output/star_fit45.json && cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/toolpath_layer_motion.py '
            f'--toolpath "{HOME}/robot_mini_slicer/output/star_fit45.json"',
            [
                f"{HOME}/cubemars_ros2_control/scripts/toolpath_layer_motion.py",
                f"{HOME}/cubemars_ros2_control/scripts/planar_layer_motion.py",
            ],
            input_file=f"{HOME}/robot_mini_slicer/output/star_fit45.json",
        ),
    },
    {
        "label": "Joint Jog",
        "description": "툭툭 관절: 버튼 한 번에 관절 하나를 1~5° 바로 돌림 (창을 열면 이 탭).\n"
                       "툭툭 노즐: 노즐 1~10mm.  Joint·TCP 탭: 예전 방식(목표 지정).",
        "title": "Joint Jog",
        "command": "__jog__",
    },
    {
        "label": "Extruder 키보드",
        "description": "터미널에서 키보드로 압출 모터 조작 (프린팅 중 손으로).\n"
                       "→ 압출   스페이스 정지   ← 역방향   ↑↓ 속도±50   q 종료\n"
                       "Run Stacking과 같이 쓰려면 bed_config의 extruder.enabled=false.",
        "title": "Extruder 키보드",
        "command": f'cd "{HOME}/cubemars_ros2_control" && python3 scripts/extruder_keyboard.py',
    },
    {
        "label": "경로 녹화",
        "description": "손으로 그린 경로를 그대로 녹화 (Bed Free 자동 ON/OFF).\n"
                       "스페이스 시작/정지   q 저장하고 종료   x 버리고 종료\n"
                       "베드 교시가 필요 없다 — 손으로 놓은 자리가 곧 경로다.",
        "title": "경로 녹화",
        "command": f'cd "{HOME}/cubemars_ros2_control" && python3 scripts/teach_replay_path.py record',
    },
    {
        "label": "원 그리기 (공중)",
        "description": "교시된 베드 한가운데에 원을 그린다 — 1cm 띄워서 허공에.\n"
                       "먼저 원 전체가 닿는지 검사하고, 안 닿으면 아무것도 안 보낸다.\n"
                       "손교시와 달리 높이가 일정하다. 이음매도 한 군데뿐.",
        "title": "원 그리기 (공중 10mm)",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/draw_circle.py --hover 10'
        ),
    },
    {
        "label": "원 그리기",
        "description": "창에서 반지름·층수·층높이·시작높이를 고르고 누른다.\n"
                       "층이 2 이상이면 나선으로 올라간다 — 이미 나온 비드와 안 부딪힌다.\n"
                       "[닿는지만 검사]는 로봇을 안 움직이고 도달 여부만 본다.\n"
                       "압출은 [Extruder 키보드]로 따로 잡는다.",
        "title": "원 그리기",
        "command": "__circle__",
    },
    {
        "label": "경로 재생 (공중)",
        "description": "⚠️ 녹화 후 **이것부터**. 1cm 띄워서 허공에 그린다 — 판에 안 닿는다.\n"
                       "모양이 맞는지, 속도가 적당한지만 본다. 이상하면 [경로 녹화] 다시.\n"
                       "이름을 물어보면 녹화할 때 쓴 이름을 입력하면 된다.",
        "title": "경로 재생 (공중 10mm)",
        "command": (
            f'cd "{HOME}/cubemars_ros2_control" && '
            f'python3 scripts/teach_replay_path.py replay --hover 10'
        ),
    },
    {
        "label": "경로 재생",
        "description": "높이를 맞춰가며 재생한다. 압출은 [Extruder 키보드]로 따로 잡는다.\n"
                       "패스가 끝날 때마다 멈춘다 — ↑↓ 0.1mm, Enter 한 번 더, s 저장, q 종료.\n"
                       "노즐이 판에 살짝 스칠 때 s 를 누르면 다음부터 그 높이로 나온다.\n"
                       "⚠️ [경로 재생 (공중)]으로 모양을 먼저 확인하고 오세요.",
        "title": "경로 재생",
        "command": f'cd "{HOME}/cubemars_ros2_control" && python3 scripts/teach_replay_path.py replay --interactive',
    },
    {
        "label": "Extruder Launch",
        "description": "압출기 브릿지 노드만 단독 실행 (로봇 없이 압출 시험할 때).\n"
                       "Robot Launch를 하면 어차피 같이 뜨므로 그때는 필요 없다.\n"
                       "포트는 udev 고정이름 /dev/extruder — 뽑았다 꽂아도 따라간다.",
        "title": "Extruder Launch",
        "command": "ros2 launch my_robot_ros2_control extruder.launch.py",
    },
    {
        "label": "압출 캘리브레이션",
        "description": "rate(steps/s) ↔ 실제 유량(g/min)을 저울로 실측하고 회귀한다.\n"
                       "정량 MOVE 라 보드가 스스로 멈춘다 — 스톱워치 오차 없음.\n"
                       "비드 형상(속도·선폭·층높이·밀도)에서 필요한 rate 도 역산한다.\n"
                       "⚠️ [Extruder Launch] 를 먼저 실행해야 한다.",
        "title": "압출 캘리브레이션",
        "command": "__excalib__",
    },
    {
        "label": "Logging GUI",
        "description": "CAN CSV 로깅 ON/OFF 패널 열기.",
        "title": "Logging GUI",
        "command": "ros2 run my_robot_operator_tools logging_gui",
    },
    {
        "label": "Extruder GUI",
        "description": "Arduino Extruder A/B/C 제어 패널 열기.",
        "title": "Extruder GUI",
        "command": "ros2 run my_robot_operator_tools extruder_gui",
    },
    {
        "label": "CAN Logging Status",
        "description": "현재 CAN CSV 로깅 상태 조회.",
        "title": "CAN Logging Status",
        "command": "ros2 run my_robot_operator_tools logging_cli status",
    },
]

# 상태 판정에 쓰는 ROS 노드 이름 (네임스페이스 포함, 절대경로).
# 예전에는 항목마다 `bash -lc "source ...; ros2 node list | grep"`를 동기로 돌렸는데,
# 한 번에 0.6~1.0초가 걸려 2.5초 주기 안에서 GUI가 계속 얼어붙었다 (2026-08-06).
# 지금은 런처 자신의 rclpy 노드로 그래프를 직접 조회한다 — 프로세스 생성 없음, 즉시.
REFRESH_PERIOD_MS = 2500     # 상태 폴링 주기
SPIN_PERIOD_MS = 50          # ROS 콜백 처리 주기
SPIN_BATCH = 20              # 한 틱에 처리할 콜백 최대 개수 (joint_states 밀림 방지)

NODE_CHECKS = {
    "Robot Launch": "/controller_manager",
    "MoveIt Launch": "/move_group",
    "Logging GUI": "/logging_gui",
    "Extruder GUI": "/extruder_gui",
    "Extruder Node": "/extruder_serial_node",
    "Extruder Launch": "/extruder_serial_node",   # 두 번 누르면 "이미 실행 중"
}

# ⚠️ 실행 여부는 **프로세스**로 판정한다 (2026-08-24).
#
# 예전에는 NODE_CHECKS만 보고 ROS 그래프에 노드가 있으면 "실행 중"으로 판정했다.
# 그런데 비정상 종료한 노드는 ROS2 데몬 캐시에 **유령**으로 남아 `ros2 node list`에
# 계속 뜬다. 그래서 실제로는 안 떠 있는데 런처가 "이미 실행 중"이라며 버튼을 막았고,
# 증상은 "눌러도 아무 일도 안 일어남"이었다 (2026-08-10에만 두 번).
#
# 패턴은 런치 파일이 아니라 **실행 파일 이름**으로 잡는다. 런치 파일 문자열은 그걸
# 띄운 터미널 창의 커맨드라인에도 들어 있어서, GUI가 죽고 터미널만 남아도 살아 있는
# 것으로 보인다. 같은 이유로 터미널 껍데기(bash -c 등)는 아래에서 걸러낸다.
PROCESS_CHECKS = {
    "Robot Launch": "ros2_control_node",
    "MoveIt Launch": "move_group",
    "Logging GUI": "logging_gui",
    "Extruder GUI": "extruder_gui",
    "Extruder Node": "extruder_serial_node",
    "Extruder Launch": "extruder_serial_node",
}

# 이 문자열이 들어간 커맨드라인은 "그 명령을 시키는 껍데기"지 그 프로그램 자체가
# 아니다. 프로그램이 죽어도 껍데기는 남아 있을 수 있어서 살아 있는 것처럼 보인다.
PROCESS_WRAPPER_HINTS = (
    "bash -c", "sh -c", "gnome-terminal", "x-terminal-emulator", "konsole",
    "xfce4-terminal", "mate-terminal", "tilix", "xterm",
)

TERMINAL_COMMANDS = {"Robot Launch", "MoveIt Launch", "Logging GUI", "Extruder GUI",
                     "Extruder 키보드", "Extruder Launch", "Teach Bed 1-Point", "경사 2점 교시", "경사 1점 교시", "베드 전환", "펠티어 교시", "펠티어 2점 교시", "펠티어 중간 위치", "펠티어 원 그리기", "펠티어 원 그리기 (공중)", "중간 위치 자동", "Bed Z 검증", "베드 평면 교정", "베드 코너 순회", "중간 위치 교시", "스탠바이 이동",
                     "Bed Z 긋기", "경로 녹화", "경로 재생", "경로 재생 (공중)", "원 그리기", "원 그리기 (공중)"}

STOP_PATTERNS = {
    "Robot Launch": "ros2 launch my_robot_ros2_control my_robot.launch.py",
    "Robot Launch 50Hz": "ros2 launch my_robot_ros2_control my_robot.launch.py",
    "Robot Launch 20Hz": "ros2 launch my_robot_ros2_control my_robot.launch.py",
    "MoveIt Launch": "ros2 launch my_robot_ros2_control moveit.launch.py",
    "Logging GUI": "ros2 run my_robot_operator_tools logging_gui",
    "Extruder GUI": "ros2 run my_robot_operator_tools extruder_gui",
    "Extruder Launch": "ros2 launch my_robot_ros2_control extruder.launch.py",
}

STOPPABLE_LABELS = {"Robot Launch", "MoveIt Launch", "Logging GUI",
                    "Extruder GUI", "Extruder Launch"}

RESET_PROCESS_PATTERNS = [
    "ros2 launch my_robot_ros2_control my_robot.launch.py",
    "ros2 launch my_robot_ros2_control moveit.launch.py",
    "ros2 topic echo /joint_states",
    "ros2 run my_robot_operator_tools logging_gui",
    "ros2 run my_robot_operator_tools extruder_gui",
    "python3 scripts/planar_layer_motion.py",
    "python3 scripts/monitor_motor_status.py",
    "python3 scripts/joint_tracking_probe.py",
    "python3 scripts/quick_joint_shape_print.py",
    "my_robot_hall_bridge/hall_bridge_node",
    "my_robot_ros2_control/extruder_serial_node",
    "controller_manager/ros2_control_node",
    "robot_state_publisher/robot_state_publisher",
    "moveit_ros_move_group/move_group",
    "rviz2/rviz2",
]

LAUNCHER_PROCESS_PATTERNS = [
    "ros2 run my_robot_operator_tools launcher_gui",
    "my_robot_operator_tools/launcher_gui",
    "start_robot_launcher.sh",
]


def process_snapshot(timeout_sec=1.5):
    """지금 돌고 있는 프로세스의 커맨드라인 목록. 실패하면 None.

    한 번의 `ps`로 전부 받아서 파이썬에서 맞춘다. 라벨마다 pgrep을 돌리면 상태
    갱신(2.5초)마다 서브프로세스를 6개씩 띄우게 되고, 그 사이에 프로세스가
    떴다 지는 경우 판정이 서로 어긋난다.

    ⚠️ 런처 자신은 뺀다. 자기 커맨드라인을 자기가 매칭하는 사고는 실제로 있었다.
    """
    try:
        result = subprocess.run(
            ["ps", "-eo", "pid=,args="],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            text=True, timeout=timeout_sec, check=False,
        )
    except (subprocess.TimeoutExpired, OSError):
        return None
    if result.returncode != 0:
        return None
    self_pid = os.getpid()
    out = []
    for line in result.stdout.splitlines():
        line = line.strip()
        if not line:
            continue
        pid_str, _, args = line.partition(" ")
        try:
            pid = int(pid_str)
        except ValueError:
            continue
        if pid == self_pid:
            continue
        out.append(args.strip())
    return out


def find_ghost_labels(nodes, procs):
    """그래프에는 있는데 프로세스가 없는 라벨 — 유령 노드.

    이걸 찾아서 알려주는 것이 요점이다. 예전에는 유령을 "실행 중"으로 읽고 버튼만
    막아서, 사용자에게는 "눌러도 아무 일도 안 일어남"으로 보였다.
    """
    if nodes is None or procs is None:
        return []
    out = []
    for label, target in NODE_CHECKS.items():
        pattern = PROCESS_CHECKS.get(label)
        if pattern is None:
            continue
        if target in nodes and not snapshot_has(procs, pattern):
            out.append(label)
    return out


def snapshot_has(snapshot, pattern):
    """스냅샷에 그 프로그램이 **실제로** 돌고 있는가.

    터미널 껍데기(bash -c "... ros2 run ...")는 세지 않는다 — 프로그램이 죽어도
    껍데기는 남아서 살아 있는 것처럼 보이기 때문이다.
    """
    if not snapshot or not pattern:
        return False
    for args in snapshot:
        if pattern not in args:
            continue
        if any(hint in args for hint in PROCESS_WRAPPER_HINTS):
            continue
        return True
    return False


def pids_for_pattern(pattern, timeout_sec=1.0):
    try:
        result = subprocess.run(
            ["pgrep", "-f", pattern],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            text=True, timeout=timeout_sec, check=False,
        )
    except subprocess.TimeoutExpired:
        return []
    if result.returncode != 0:
        return []
    self_pid = os.getpid()
    parent_pid = os.getppid()
    pids = []
    for line in result.stdout.splitlines():
        try:
            pid = int(line.strip())
        except ValueError:
            continue
        if pid not in {self_pid, parent_pid}:
            pids.append(pid)
    return pids


def terminate_pids(pids, sig=signal.SIGINT):
    for pid in sorted(set(pids)):
        try:
            os.kill(pid, sig)
        except ProcessLookupError:
            pass
        except PermissionError:
            pass


def home_zero_active(max_age_sec=900.0):
    try:
        age = time.time() - os.path.getmtime(HOME_ZERO_LOCK)
    except FileNotFoundError:
        return False
    return age < max_age_sec


WORKFLOW = [
    {
        "section": "1. Bringup",
        "items": [
            "Home Zero",
            "Robot Launch", "Robot Launch 50Hz", "Robot Launch 20Hz",
        ],
    },
    {"section": "2. Planning", "items": ["MoveIt Launch"]},
    # 베드가 둘이라(경사/펠티어) 절을 나눈다. 3절은 **활성 베드**를 교시하고,
    # 3b절은 펠티어 전용이다 — 섞여 있으면 어느 베드를 만지는지 헷갈린다.
    {"section": "3. Teaching (활성 베드)", "items": ["Bed Free ON", "Bed Free OFF", "중간 위치 교시", "Teach Bed 1-Point", "경사 2점 교시", "경사 1점 교시", "Teach Bed 2-Point", "Teach Bed 4-Point", "Teach Bed (Joints)", "중간 위치 자동", "베드 코너 순회", "Bed Z 검증", "베드 평면 교정", "Bed Z 긋기", "경로 녹화"]},
    {"section": "3b. 펠티어 판", "items": ["베드 전환", "펠티어 교시", "펠티어 2점 교시", "펠티어 중간 위치", "펠티어 원 그리기 (공중)", "펠티어 원 그리기"]},
    {"section": "4. 실행", "items": ["스탠바이 이동", "원 그리기 (공중)", "원 그리기", "Run Stacking", "경로 재생 (공중)", "경로 재생", "STL 궤적(테스트)", "STL 궤적(전체)"]},
    {"section": "5. Jog", "items": ["Joint Jog", "Confirm J2+J4 Stopper", "J2+J4 Free", "Set J2+J4 Origin"]},
    {"section": "6. Logging", "items": ["Extruder Launch", "Extruder GUI", "Extruder 키보드", "압출 캘리브레이션", "Logging GUI", "CAN Logging Status"]},
]

# ── 대시보드 단계 (2026-10-16 라벤더 개편) ──
# 예전엔 WORKFLOW 의 버튼 45개를 한 목록에 깔아서 "다음에 뭘 누르나"가 안 보였다. 이제 위쪽 단계 띠에서
# 단계를 고르면 그 단계 버튼만 카드로 보인다. 버튼은 숨기지 않는다: main = 자주 쓰는 것(크게),
# more = 그 밖(작게), sub = 펠티어 판 묶음. WORKFLOW 의 버튼을 빠짐없이 한 번씩 담아야 한다
# (test_dashboard_layout.py). primary = 그 단계의 대표 버튼 하나 (보라색).
DASH_STEPS = [
    {"key": "bringup", "title": "로봇 켜기",
     "desc": "켜는 순간의 팔 자세가 J1·J3·J5·J6 영점이 되므로, 켜기 전에 팔을 영점 자세에 둡니다. "
             "켠 뒤 90초 안에 J2·J4 를 손으로 스토퍼까지 밀고 [Confirm J2+J4 Stopper] "
             "(누르면 J2·J4 가 −95° 로 움직임, 90초가 지나면 기동 실패라 다시 Robot Launch). "
             "Robot Launch 를 할 때마다 베드 교시는 다시 합니다.",
     "main": ["Robot Launch", "Confirm J2+J4 Stopper", "Home Zero"],
     "more": ["Robot Launch 50Hz", "Robot Launch 20Hz"]},
    {"key": "moveit", "title": "MoveIt",
     "desc": "원 그리기, 경유 자세, 노즐 이동, Run Stacking 처럼 IK 를 쓰는 기능 전에 켭니다. "
             "관절 툭툭과 Bed Free 는 없어도 됩니다.",
     "main": ["MoveIt Launch"], "more": []},
    {"key": "teach", "title": "베드 맞추기",
     "desc": "Bed Free ON 으로 팔을 풀고, 손으로 노즐을 판 모서리에 대 교시한 뒤 Bed Free OFF. "
             "아래 교시 버튼은 지금 활성 베드(제목줄)에 저장합니다.",
     "main": ["Bed Free ON", "Bed Free OFF", "경사 2점 교시", "경사 1점 교시", "중간 위치 교시"],
     "more": ["Teach Bed 1-Point", "Teach Bed 2-Point", "Teach Bed 4-Point", "Teach Bed (Joints)",
              "중간 위치 자동", "베드 코너 순회", "Bed Z 검증", "베드 평면 교정", "Bed Z 긋기", "경로 녹화"],
     "sub": {"title": "펠티어 판",
             "desc": "펠티어 버튼은 활성 베드와 상관없이 펠티어 설정을 씁니다. 처음이면 [펠티어 교시] → "
                     "[펠티어 중간 위치]. 원 그리기·Run Stacking 같은 다른 도구를 펠티어로 쓸 때만 "
                     "교시 뒤 [베드 전환].",
             "items": ["베드 전환", "펠티어 교시", "펠티어 2점 교시", "펠티어 중간 위치",
                       "펠티어 원 그리기 (공중)", "펠티어 원 그리기"]}},
    {"key": "run", "title": "실행",
     "desc": "항상 공중에서 먼저 확인하고 판에 그립니다 (MoveIt 필요). 압출을 손으로 잡을 땐 [Extruder 키보드].",
     "main": ["원 그리기 (공중)", "원 그리기", "스탠바이 이동"],
     "more": ["Extruder 키보드", "Run Stacking", "경로 재생 (공중)", "경로 재생",
              "STL 궤적(테스트)", "STL 궤적(전체)"]},
    {"key": "extrude", "title": "압출·기록", "aside": True,
     "desc": "압출기 제어와 CAN 기록. CAN 기록은 Robot Launch 전에 아래 줄 [CAN 로깅] 을 켜거나, "
             "실행 전에 Logging GUI 에서 켭니다. 압출 캘리브레이션은 저울로 rate 와 g/min 관계를 잽니다.",
     "main": ["Extruder GUI", "Extruder Launch"],
     "more": ["압출 캘리브레이션", "Logging GUI", "CAN Logging Status"]},
    {"key": "tools", "title": "도구", "aside": True,
     "desc": "조그(툭툭 관절·노즐)와 J2/J4 정비 (스토퍼 확인은 1단계).",
     "main": ["Joint Jog"],
     "more": ["J2+J4 Free", "Set J2+J4 Origin"]},
]
DASH_STEP_HINTS = {"bringup": "Robot Launch", "moveit": "IK 기능 전에", "teach": "", "run": "공중 먼저",
                   "extrude": "압출기", "tools": "조그·J2/J4"}
# 단계의 대표(보라) 버튼 후보. 지금 누를 수 있을 때만 보라로 칠한다 (_primary_states).
PRIMARY_LABELS = ("Robot Launch", "Confirm J2+J4 Stopper", "MoveIt Launch", "원 그리기 (공중)",
                  "Extruder GUI", "Joint Jog")
# Robot Launch 뒤 하드웨어가 J2/J4 스토퍼 확인을 기다리는 시간 (my_robot.cpp on_activate, 90 s) + 여유
STOPPER_WAIT_SEC = 95.0


def dash_step_labels(step):
    """한 단계에 들어 있는 버튼 이름 전부 (main, more, sub 순)."""
    return list(step["main"]) + list(step.get("more", [])) + list(step.get("sub", {}).get("items", []))


def recommended_step(robot_ok, moveit_ok, hw="ready", teach_stale=True):
    """다음에 할 단계 (띠에 '다음' 글자로만 표시한다. 카드를 저절로 바꾸지 않는다).

    hw: 'off' | 'waiting'(스토퍼 확인 대기) | 'stale'(관절 상태 끊김) | 'ready' | 'unknown'(런처를 막 켬)
    로봇 꺼짐·스토퍼 대기·관절 상태 없음 -> 켜기, MoveIt 꺼짐 -> MoveIt,
    교시가 이번 Robot Launch 보다 오래됨(모르면 오래된 것으로) -> 베드 맞추기, 아니면 실행.
    """
    if not robot_ok or hw in ("waiting", "stale"):
        return "bringup"
    if not moveit_ok:
        return "moveit"
    return "teach" if teach_stale else "run"


def primary_states(robot_ok, moveit_ok, hw, ext_gui_ok):
    """대표 버튼마다 지금 보라로 칠할지 (= 지금 누를 차례이고 누를 수 있음)."""
    hw_ok = robot_ok and hw in ("ready", "unknown")
    return {"Robot Launch": not robot_ok,
            "Confirm J2+J4 Stopper": robot_ok and hw == "waiting",
            "MoveIt Launch": hw_ok and not moveit_ok,
            "원 그리기 (공중)": hw_ok and moveit_ok,
            "Extruder GUI": not ext_gui_ok,
            "Joint Jog": hw_ok}

COMMAND_BY_LABEL = {item["label"]: item for item in COMMANDS}

# 관제 카메라 웹 (camera_web.py): 로봇·ROS 와 무관한 도구라 COMMANDS 에 넣지 않는다 (launch 의 로봇 검사를 안 거친다).
CAMERA_WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "camera_web.py")
JOINT_NAME_TO_IDX = {name: i for i, name in enumerate(JOINT_NAMES)}
PLANNING_GROUP = "arm"
BASE_LINK = "base_link"
TCP_LINK = "tcp"
# 베드 뷰에 팔을 그릴 때 쓰는 링크들. FK의 fk_link_names가 리스트를 받아서
# 서비스 호출은 그대로 1번이다 — 링크를 더 넣어도 통신 비용이 안 는다.
ARM_LINKS = ["link1_1", "link2_1", "link3_1", "link4_1", "link5_1", "link6_1", TCP_LINK]


def ros_duration(seconds):
    seconds = max(0.0, float(seconds))
    return RosDuration(sec=int(seconds), nanosec=int((seconds - int(seconds)) * 1e9))


def _unit_vec(values, fallback):
    try:
        vec = [float(values[0]), float(values[1]), float(values[2])]
    except (TypeError, ValueError, IndexError):
        return list(fallback)
    norm = math.sqrt(sum(v * v for v in vec))
    if norm < 1e-9:
        return list(fallback)
    return [v / norm for v in vec]


# ── Bed Free OFF 전 홀드 맞추기 / 장시간 가동 경고 ─────────────────────
# 2026-10-15 조사 (experiment_records/20261015_can_uncommanded_motion/FINDINGS.md):
#  - Bed Free OFF 때 하드웨어가 cmd_=pos_ 로 맞춰도 cmd_ 는 JTC 명령 인터페이스라 다음 10 ms
#    JTC 가 마지막 홀드 점으로 덮어쓴다 -> 손으로 옮긴 팔이 OFF 순간 이전 자세로 1.6~4.5 초,
#    관절마다 최대 ~30°/s 로 되돌아갔다 (46/46). Bed Free 가 켜진 동안은 하드웨어가 duty 0 만
#    보내고 JTC 명령을 안 쓰므로, 그때 "지금 자세" 궤적을 줘서 홀드 점을 바꿔 두고 끈다.
#  - 로봇이 혼자 움직인 3건이 모두 모터 전원을 켠 지 ~68.2 시간에 났다.
BEDFREE_HOLD_SEC = 0.3          # 홀드 궤적 길이. 끝나면 JTC 가 그 점을 홀드한다
BEDFREE_RESPONSE_TIMEOUT_MS = 3000
BEDFREE_MATCH_DEG = 0.5         # OFF 직전 팔이 홀드 점에서 이만큼 넘게 움직였으면 다시 맞춘다
BEDFREE_MAX_RETRIES = 2
JTC_STATE_TOPIC = "/my_robot_arm_controller/controller_state"
# 하드웨어가 명령을 자르는 범위 (ros2_control_my_robot.xacro 의 min/max, 도). URDF/JOINT_LIMITS_DEG 와
# 다르다 (J1 ±315 vs -220..90). 손으로 이 밖까지 옮기고 OFF 하면 하드웨어가 한계까지 끌고 간다.
HW_CLAMP_DEG = [(-220.0, 90.0), (-90.0, 90.0), (-20.0, 270.0),
                (-95.0, 95.0), (-180.0, 180.0), (-95.0, 95.0)]
HW_CLAMP_TOL_DEG = 0.5
MOTOR_CLOCK_PATH = os.path.join(HOME, "cubemars_ros2_control", "scripts", "motor_power_clock.py")
UPTIME_WARN_H = 48.0
UPTIME_ALERT_H = 60.0


def build_hold_goal(positions, hold_sec=BEDFREE_HOLD_SEC):
    """지금 자세 한 점짜리 JTC goal (Bed Free 가 켜진 동안 보내므로 팔은 안 움직인다)."""
    traj = JointTrajectory()
    traj.joint_names = list(JOINT_NAMES)
    pt = JointTrajectoryPoint()
    pt.positions = [float(x) for x in positions]
    pt.time_from_start = ros_duration(hold_sec)
    traj.points.append(pt)
    goal = FollowJointTrajectory.Goal()
    goal.trajectory = traj
    return goal


def hw_clamp_violation(positions_rad, limits_deg=HW_CLAMP_DEG, tol_deg=HW_CLAMP_TOL_DEG):
    """하드웨어 한계 밖 관절 [(관절 번호, 각도, 넘은 양)] — 비었으면 괜찮음."""
    out = []
    for i, (q, (lo, hi)) in enumerate(zip(positions_rad, limits_deg)):
        d = math.degrees(q)
        over = (lo - d) if d < lo else (d - hi) if d > hi else 0.0
        if over > tol_deg:
            out.append((i + 1, d, over))
    return out


def clamp_to_hw(positions_rad, limits_deg=HW_CLAMP_DEG):
    return [min(max(q, math.radians(lo)), math.radians(hi))
            for q, (lo, hi) in zip(positions_rad, limits_deg)]


def effective_limits(*tables):
    """관절마다 가장 좁은 범위 [(lo, hi)] (여러 한계표의 교집합)."""
    return [(max(t[i][0] for t in tables), min(t[i][1] for t in tables))
            for i in range(len(tables[0]))]


# 조그(툭툭·Joint·TCP 탭)가 보내도 되는 범위 = 런처 한계 ∩ 하드웨어 클램프. JOINT_LIMITS_DEG 만 보면
# J1 을 90° 넘게 보내고 하드웨어가 90° 에서 잘라, 팔은 한계에서 서고 goal 은 '중단됨' 으로 끝난다
# (2026-10-16).
MOTION_LIMITS_DEG = effective_limits(JOINT_LIMITS_DEG, HW_CLAMP_DEG)


def uptime_banner(hours, certainty="known"):
    """모터 가동 시간 경고 (글자, 색) 또는 None. 시간은 내림해서 보인다 (59.9 -> 59)."""
    if certainty == "unknown":
        return ("● 모터 전원을 언제 켰는지 모름 (로그 부족) — 확실히 하려면 모터 전원과 "
                "Robot Launch 를 끄고 다시 켜세요 (~68시간 무명령 움직임 이력)", AMBER)
    if hours is None or hours < UPTIME_WARN_H:
        return None
    if hours >= UPTIME_ALERT_H:
        return (f"● 모터 전원 켠 지 {int(hours)}시간 — ~68시간에 로봇이 혼자 움직인 일이 "
                "3번 있었음. 지금 모터 전원과 Robot Launch 를 끄고 다시 켜세요", RED)
    return (f"● 모터 전원 켠 지 {int(hours)}시간 — 60시간 전에 모터 전원과 Robot Launch 를 "
            "끄세요 (Robot Launch 재시작만으로는 초기화 안 됨)", AMBER)


def motor_power_hours():
    """(모터 전원 켠 지 몇 시간 또는 None, 근거, 확실도).

    cubemars scripts/motor_power_clock.py 로 런치 로그의 J2/J4 스토퍼 영점을 거슬러 추정한다
    (Robot Launch 재시작만 하고 모터를 안 끈 세션을 이어서 센다). sys.path 를 건드리지 않으려고
    파일에서 직접 불러온다. 못 쓰면 ros2_control_node 기동 시각으로 물러선다.
    """
    try:
        spec = importlib.util.spec_from_file_location("motor_power_clock", MOTOR_CLOCK_PATH)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        hours, why, certainty = mod.motor_power_hours()
        if hours is not None:
            return hours, why, certainty
    except Exception:
        pass
    started = ros2_control_started_epoch()
    if started is None:
        return None, "기동 시각 모름", "none"
    return max(0.0, (time.time() - started) / 3600.0), "Robot Launch 기동 기준", "fallback"


def ros2_control_started_epoch():
    """돌고 있는 ros2_control_node 의 기동 시각(epoch 초). 못 찾으면 None."""
    try:
        with open("/proc/uptime") as f:
            boot = time.time() - float(f.read().split()[0])
        clk = os.sysconf("SC_CLK_TCK")
    except Exception:
        return None
    best = None
    for path in glob.glob("/proc/[0-9]*/cmdline"):
        try:
            with open(path, "rb") as f:
                cmd = f.read().decode("utf-8", "ignore")
            if "ros2_control_node" not in cmd.split("\0")[0]:
                continue
            with open(path[:-len("cmdline")] + "stat") as f:
                fields = f.read().rsplit(") ", 1)[1].split()
            started = boot + float(fields[19]) / clk
            best = started if best is None else min(best, started)
        except Exception:
            continue
    return best


# ⚠️ Tk 8.6.12 + libXft 2.3.4 (Ubuntu 22.04) 는 BMP 밖 글자(🔴 같은 이모지)를 그리다
# 컬러 이모지 폰트(NotoColorEmoji, CBDT)에서 힙을 깨고 Tcl_Panic -> SIGABRT 로 죽는다.
# 2026-10-15 확인: CAN 두절 배너(🔴/🟠)가 처음 그려지는 순간 런처가 4번 죽었다
# (08-07, 08-25, 09-08, 09-09; journal 'Tcl_Release couldn't find reference' + apport signal 6).
# 경보가 떠야 할 때 전체 정지 버튼째 사라지므로, Tk 로 가는 글자는 BMP 안으로 거른다.
# 소스 문자열 검사는 test_tk_text_safety.py.
def tk_safe_text(text):
    return "".join(c for c in str(text) if ord(c) <= 0xFFFF and c != "\ufe0f")


def _dot3(a, b):
    return float(a[0] * b[0] + a[1] * b[1] + a[2] * b[2])


def _to_bed(xyz, frame):
    """base_link 좌표 -> 베드 좌표 (u, v, n)."""
    rel = [xyz[i] - frame["origin"][i] for i in range(3)]
    return (_dot3(rel, frame["axis_u"]),
            _dot3(rel, frame["axis_v"]),
            _dot3(rel, frame["normal"]))


def build_shell_script(command):
    lines = [
        f'cd "{HOME}"', *SETUP_LINES, "",
        f"echo '[launcher] {command}'", command, "",
        "status=$?", "echo",
        "echo \"[launcher] command exited with status ${status}\"",
        "echo '[launcher] press Ctrl-D or close this terminal when done'",
        "exec bash",
    ]
    return "\n".join(lines)


def terminal_command(title, command):
    script = build_shell_script(command)
    terminal_override = os.environ.get("ROBOT_LAUNCHER_TERMINAL", "").strip()
    if terminal_override:
        return [terminal_override, "-e", "bash", "-lc", script]
    if shutil.which("gnome-terminal"):
        return ["gnome-terminal", "--title", title, "--", "bash", "-lc", script]
    if shutil.which("konsole"):
        return ["konsole", "--new-tab", "-p", f"tabtitle={title}", "-e", "bash", "-lc", script]
    if shutil.which("xfce4-terminal"):
        return ["xfce4-terminal", "--title", title, "--command", f"bash -lc {shlex.quote(script)}"]
    if shutil.which("xterm"):
        return ["xterm", "-T", title, "-e", "bash", "-lc", script]
    if shutil.which("x-terminal-emulator"):
        return ["x-terminal-emulator", "-e", "bash", "-lc", script]
    return None


# (삭제됨) run_sourced_probe — `bash -lc "source ...; ros2 node list"`를 동기로 돌리던 상태 조회.
# 한 번에 0.6~1.0초가 걸려 GUI가 계속 멈췄다. 이제 live_nodes()가 그래프를 직접 본다.


# ── 툴팁 ──
# 버튼 설명을 한 줄씩 옆에 깔면 세로로 3~4화면이 된다. 격자로 바꾸면서
# 설명을 여기로 내렸다 — 정보는 그대로 있고 평소엔 자리를 안 차지한다.

TOOLTIP_DELAY_MS = 450
TOOLTIP_BG = WHITE


class Tooltip:
    def __init__(self, widget, text, delay=TOOLTIP_DELAY_MS):
        self.widget = widget
        self.text = text
        self.delay = delay
        self._after = None
        self._win = None
        widget.bind("<Enter>", self._schedule, add="+")
        widget.bind("<Leave>", self._hide, add="+")
        # 버튼을 누르면 창이 뜨고 포인터가 그쪽으로 가서 <Leave>를 못 받는다.
        widget.bind("<ButtonPress>", self._hide, add="+")

    def _schedule(self, _event=None):
        self._cancel()
        self._after = self.widget.after(self.delay, self._show)

    def _cancel(self):
        if self._after is not None:
            try:
                self.widget.after_cancel(self._after)
            except Exception:
                pass
            self._after = None

    def _show(self):
        if self._win is not None or not self.text:
            return
        try:
            x = self.widget.winfo_rootx() + 12
            y = self.widget.winfo_rooty() + self.widget.winfo_height() + 4
        except Exception:
            return
        self._win = tk.Toplevel(self.widget)
        self._win.wm_overrideredirect(True)
        self._win.wm_geometry(f"+{x}+{y}")
        self._win.configure(bg=BORDER)
        tk.Label(self._win, text=tk_safe_text(self.text), justify="left", anchor="w",
                 bg=TOOLTIP_BG, fg=TEXT, font=F(10),
                 padx=12, pady=8, wraplength=460).pack(padx=1, pady=1)

    def _hide(self, _event=None):
        self._cancel()
        if self._win is not None:
            try:
                self._win.destroy()
            except Exception:
                pass
            self._win = None


# ── Styled tk.Button factory ──

class _StyledButton(tk.Button):
    """꺼지면 바탕색도 바뀌는 버튼.

    tk.Button 에는 disabledbackground 가 없어서, 꺼진 버튼이 글자색만 흐려지고 켜진 것처럼 보였다.
    state 를 바꾸는 모든 경로(configure, config, btn["state"] = ...)에서 색을 다시 칠한다.
    """

    def __init__(self, master, normal, hover, disabled, **kw):
        self._normal, self._hover, self._disabled = normal, hover, disabled   # 각 (bg, fg)
        super().__init__(master, **kw)
        self._apply()

    def _apply(self, hover=False):
        try:
            if str(super().cget("state")) == "disabled":
                bg, fg = self._disabled
                super().configure(bg=bg, disabledforeground=fg)
            else:
                bg, fg = self._hover if hover else self._normal
                super().configure(bg=bg, fg=fg)
        except tk.TclError:
            pass

    def configure(self, cnf=None, **kw):
        r = super().configure(cnf, **kw)
        if "state" in kw or (isinstance(cnf, dict) and "state" in cnf):
            self._apply()
        return r

    config = configure

    def set_colors(self, normal, hover, disabled):
        self._normal, self._hover, self._disabled = normal, hover, disabled
        try:
            super().configure(activebackground=hover[0], activeforeground=hover[1])
        except tk.TclError:
            pass
        self._apply()


def _btn(parent, text, command, width=None, bg=None, fg=None, hover_bg=None, hover_fg=None,
         font=None, dis_fg=None, dis_bg=None, padx=12, pady=6, **kw):
    bg = bg or BTN_BG
    fg = fg or TEXT
    hover_bg = hover_bg or BTN_HOVER
    hover_fg = hover_fg or PURPLE_800
    dis_bg = dis_bg or BTN_DIS_BG
    dis_fg = dis_fg or BTN_DIS_FG
    btn = _StyledButton(
        parent, (bg, fg), (hover_bg, hover_fg), (dis_bg, dis_fg),
        text=text, command=command, bg=bg, fg=fg,
        activebackground=hover_bg, activeforeground=hover_fg,
        font=font or F(10), bd=0, relief="flat", cursor="hand2",
        highlightthickness=1, highlightbackground=BORDER, highlightcolor=BORDER,
        disabledforeground=dis_fg, padx=padx, pady=pady, **kw,
    )
    if width:
        btn.configure(width=width)
    _hover_bind(btn, bg, fg, hover_bg, hover_fg)
    return btn


def _stop_btn(parent, text, command, width=None):
    btn = _StyledButton(
        parent, (STOP_BG, STOP_FG), (STOP_HOVER, STOP_FG_HOVER), (STOP_DIS_BG, STOP_DIS_FG),
        text=text, command=command,
        bg=STOP_BG, fg=STOP_FG, activebackground=STOP_HOVER,
        activeforeground=STOP_FG_HOVER, font=FB(9),
        bd=0, relief="flat", cursor="hand2",
        highlightthickness=1, highlightbackground=STOP_BORDER, highlightcolor=STOP_BORDER,
        # 비활성이어도 "■"가 보여야 한다 (안 보이면 빈 상자로 보인다).
        disabledforeground=STOP_DIS_FG, padx=8, pady=4,
    )
    if width:
        btn.configure(width=width)
    _hover_bind(btn, STOP_BG, STOP_FG, STOP_HOVER, STOP_FG_HOVER)
    return btn


def _hover_bind(btn, normal_bg, normal_fg, hover_bg, hover_fg):
    if isinstance(btn, _StyledButton):
        def s_enter(e):
            if str(btn.cget("state")) != "disabled":
                btn._apply(hover=True)

        def s_leave(e):
            btn._apply(hover=False)
        btn.bind("<Enter>", s_enter)
        btn.bind("<Leave>", s_leave)
        return

    def enter(e):
        if str(btn.cget("state")) != "disabled":
            btn.configure(bg=hover_bg, fg=hover_fg)
    def leave(e):
        if str(btn.cget("state")) != "disabled":
            btn.configure(bg=normal_bg, fg=normal_fg)
    btn.bind("<Enter>", enter)
    btn.bind("<Leave>", leave)


def _setup_ttk_styles(root):
    _resolve_fonts(root)
    style = ttk.Style(root)
    try:
        style.theme_use("clam")
    except tk.TclError:
        pass
    style.configure(".", font=F(10))
    style.configure("Vertical.TScrollbar",
                    background=GRAY_100, bordercolor=GRAY_100, lightcolor=GRAY_100,
                    darkcolor=GRAY_100, arrowcolor=GRAY_700, troughcolor=WHITE)
    style.configure("TScale", background=LAVENDER_200, troughcolor=GRAY_100,
                    bordercolor=GRAY_300, lightcolor=LAVENDER_200, darkcolor=LAVENDER_200)
    style.configure("TSpinbox", fieldbackground=WHITE, foreground=TEXT, background=GRAY_100,
                    bordercolor=BORDER, arrowcolor=GRAY_700)
    for w in ("TRadiobutton", "TCheckbutton"):
        style.configure(w, background=BG_DARK, foreground=TEXT, focuscolor=BG_DARK,
                        indicatorcolor=WHITE, font=F(10))
        style.map(w, background=[("active", BG_DARK)],
                  indicatorcolor=[("selected", PURPLE_600)])
    style.configure("TNotebook", background=BG_DARK, borderwidth=0)
    style.configure("TNotebook.Tab", background=GRAY_100, foreground=TEXT_DIM,
                    padding=(14, 6), font=FM(10), bordercolor=GRAY_300)
    style.map("TNotebook.Tab", background=[("selected", LAVENDER_100)],
              foreground=[("selected", PURPLE_800)])


# ─────────────────────────────────────────────────────────────
#  2점 베드 교시 창
#
#  우앞·우뒤 두 점만 손으로 짚어 저장하고, 가로폭은 여기서 숫자로 준다.
#  좌표 읽기(TF)는 여기서 하고, 기하 계산·저장은 cubemars 쪽
#  scripts/teach_bed_two_points.py 를 비대화 모드로 불러서 맡긴다
#  (계산식을 GUI에 복제하지 않기 위해서다).
# ─────────────────────────────────────────────────────────────

TEACH_2P_SCRIPT = os.path.join(HOME, "cubemars_ros2_control", "scripts",
                               "teach_bed_two_points.py")
TEACH_2P_POINTS = [("front_right", "우앞"), ("back_right", "우뒤")]


# ─── 원 그리기: 창과 분리한 순수 함수 (시험: test_circle_args.py) ───
# ⚠️ 재료 태그는 셸 명령으로 넘어간다. 공백·따옴표·세미콜론이 들어가면 명령이 깨지거나
#    다른 명령이 끼어든다. 영문·숫자·_ . - 만 허용한다 (예 potato_2to8, seaweed_p15_s2).
MATERIAL_TAG_CHARS = set("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-")
MATERIAL_TAG_MAX = 40
LAST_MATERIAL_FILE = os.path.expanduser("~/.config/my_robot_operator_tools/circle_material")


def validate_material_tag(text):
    """재료 칸 -> (괜찮나, 정리된 값). 비어 있으면 (True, "") = 미기록."""
    t = (text or "").strip()
    if not t:
        return True, ""
    if len(t) > MATERIAL_TAG_MAX or any(c not in MATERIAL_TAG_CHARS for c in t):
        return False, t
    return True, t


def load_last_material():
    try:
        with open(LAST_MATERIAL_FILE, encoding="utf-8") as f:
            ok, t = validate_material_tag(f.read())
            return t if ok else ""
    except OSError:
        return ""


def save_last_material(tag):
    try:
        os.makedirs(os.path.dirname(LAST_MATERIAL_FILE), exist_ok=True)
        with open(LAST_MATERIAL_FILE, "w", encoding="utf-8") as f:
            f.write(tag)
    except OSError:
        pass


def build_circle_args(o, dry):
    """원 그리기 창 값(dict) -> draw_circle.py 명령 조각 목록.

    o: shape, fill, line_width, turns, radius, layers, layer_height, hover, speed,
       auto_extrude, rate, lead_in, material
    """
    sh, fill = o["shape"], o["fill"]
    n = max(1, int(o["layers"]))
    parts = ['python3 scripts/draw_circle.py', f'--shape {sh}',
             f'--hover {float(o["hover"]):g}', f'--speed {float(o["speed"]):g}']
    if float(o["radius"]) > 0:
        parts.append(f'--radius {float(o["radius"]):g}')
    if fill != "none":
        parts += [f'--fill {fill}', f'--line-width {float(o["line_width"]):g}']
        if n > 1:
            parts += [f'--layers {n}', f'--layer-height {float(o["layer_height"]):g}']
    elif sh == "spiral":
        parts.append(f'--spiral-turns {int(o["turns"])}')
    elif n > 1:
        parts += [f'--layers {n}', f'--layer-height {float(o["layer_height"]):g}']
    # ⚠️ 검사(dry-run)에서는 압출을 절대 켜지 않는다 — 로봇이 안 움직이는데
    #    재료만 나오면 노즐 밑에 그대로 쌓인다.
    if o["auto_extrude"] and not dry:
        parts += ['--extrude', f'--rate {int(o["rate"])}',
                  f'--lead-in {float(o["lead_in"]):g}']
    else:
        parts.append('--no-extrude')
    ok, tag = validate_material_tag(o.get("material", ""))
    if not ok:
        raise ValueError(f"재료 태그에 쓸 수 없는 문자가 있습니다: {tag!r}")
    if tag:
        # info.txt 의 "재료" 줄 -> angle_sweep_report 가 재료별로 묶는다.
        parts.append(f'--material {shlex.quote(tag)}')
    if dry:
        parts.append('--dry-run')
    return parts


class DrawCircleWindow:
    """원 그리기 설정 창.

    왜 (2026-08-09): 층 쌓기가 --layers / --layer-height 라 터미널을 쳐야 했다.
    사용자는 런처 버튼만 쓴다. 여기서 값만 고르고 누르면 된다.

    실행은 launcher.launch()에 합성 item을 넘겨서 한다 — 그래야 Home Zero 중
    차단, MoveIt 필요 검사 같은 기존 안전 검사를 그대로 탄다.
    """

    def __init__(self, parent_tk, launcher):
        self.launcher = launcher
        self.win = tk.Toplevel(parent_tk)
        self.win.title("원 그리기")
        self.win.geometry("560x470")
        self.win.configure(bg=BG_DARK)

        self.shape_var = tk.StringVar(value="circle")
        self.fill_var = tk.StringVar(value="none")
        self.linew_var = tk.DoubleVar(value=2.0)      # 비드 선폭 = 채우기 선 간격
        self.turns_var = tk.IntVar(value=5)
        self.radius_var = tk.DoubleVar(value=0.0)      # 0 = 판에 맞춰 자동
        self.layers_var = tk.IntVar(value=1)
        self.lh_var = tk.DoubleVar(value=3.0)          # mm
        self.hover_var = tk.DoubleVar(value=10.0)      # mm
        self.speed_var = tk.DoubleVar(value=5.0)       # mm/s
        self.summary_var = tk.StringVar(value="")
        self.zcorr_var = tk.DoubleVar(value=0.0)
        self.zcorr_status_var = tk.StringVar(value="")
        self.autoex_var = tk.BooleanVar(value=False)
        self.exrate_var = tk.IntVar(value=2800)
        self.leadin_var = tk.DoubleVar(value=0.0)
        # 재료 태그 (2026-10-05). 마지막에 쓴 값을 기억한다 — 실험 중엔 거의 안 바뀐다.
        self.material_var = tk.StringVar(value=load_last_material())
        self._load_zcorr()
        self._load_extruder()
        self._build_ui()
        self._refresh()

    def _row(self, parent, label, var, frm, to, inc, unit, hint=""):
        r = tk.Frame(parent, bg=BG_DARK)
        r.pack(fill="x", pady=3)
        tk.Label(r, text=label, width=10, anchor="w",
                 fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        sb = ttk.Spinbox(r, from_=frm, to=to, increment=inc,
                         textvariable=var, width=8, command=self._refresh)
        sb.pack(side="left", padx=4)
        sb.bind("<KeyRelease>", lambda e: self._refresh())
        tk.Label(r, text=unit, fg=TEXT, bg=BG_DARK,
                 font=F(10)).pack(side="left")
        if hint:
            tk.Label(r, text=hint, fg=TEXT_DIM, bg=BG_DARK,
                     font=F(8)).pack(side="left", padx=(10, 0))

    def _build_ui(self):
        f = tk.Frame(self.win, bg=BG_DARK, padx=18, pady=14)
        f.pack(fill="both", expand=True)
        tk.Label(f, text="원 그리기", font=FB(14),
                 fg=TEXT, bg=BG_DARK).pack(anchor="w")
        tk.Label(f, text="교시된 베드 한가운데에 원을 그립니다. 압출은 [Extruder 키보드]로 따로.\n"
                         "층이 2 이상이면 나선으로 올라갑니다 — 이미 나온 비드와 안 부딪힙니다.",
                 fg=TEXT_DIM, bg=BG_DARK, font=F(9),
                 justify="left").pack(anchor="w", pady=(4, 10))

        srow = tk.Frame(f, bg=BG_DARK)
        srow.pack(fill="x", pady=3)
        tk.Label(srow, text="모양", width=10, anchor="w",
                 fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        for name, kr in (("circle", "원"), ("square", "사각"), ("triangle", "삼각"),
                         ("hexagon", "육각"), ("star", "별"), ("spiral", "나선")):
            ttk.Radiobutton(srow, text=kr, value=name,
                            variable=self.shape_var,
                            command=self._refresh).pack(side="left", padx=(0, 6))
        frow = tk.Frame(f, bg=BG_DARK)
        frow.pack(fill="x", pady=3)
        tk.Label(frow, text="채우기", width=10, anchor="w",
                 fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        # 동심원은 뺐다 — 링이 닫히는 지점에서 노즐이 그 링의 시작 비드를 정확히
        # 다시 밟는다 (자기겹침 실측 0.000mm). 연속 나선은 그 지점이 아예 없다.
        for name, kr in (("none", "없음(외곽선)"), ("spiral", "나선 채우기")):
            ttk.Radiobutton(frow, text=kr, value=name, variable=self.fill_var,
                            command=self._refresh).pack(side="left", padx=(0, 8))
        self._row(f, "선폭", self.linew_var, 0.2, 20.0, 0.1, "mm",
                  "채우기 선 간격 = 비드 굵기")
        self._row(f, "나선 바퀴", self.turns_var, 2, 30, 1, "바퀴",
                  "모양=나선 일 때만")
        self._row(f, "반지름", self.radius_var, 0.0, 200.0, 1.0, "mm",
                  "0 = 판에 맞춰 자동")
        self._row(f, "층수", self.layers_var, 1, 50, 1, "층")
        self._row(f, "층 높이", self.lh_var, 0.1, 20.0, 0.5, "mm",
                  "압출 비드 굵기와 비슷하게")
        self._row(f, "시작 높이", self.hover_var, -2.0, 50.0, 1.0, "mm",
                  "판 평면 기준. 10 = 공중 확인")
        self._row(f, "속도", self.speed_var, 0.5, 30.0, 0.5, "mm/s")
        mr = tk.Frame(f, bg=BG_DARK)
        mr.pack(fill="x", pady=3)
        tk.Label(mr, text="재료", width=10, anchor="w",
                 fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        me = ttk.Entry(mr, textvariable=self.material_var, width=18)
        me.pack(side="left", padx=4)
        me.bind("<KeyRelease>", lambda e: self._refresh())
        tk.Label(mr, text="예 potato_2to8 — info.txt·각도 집계에 들어감 (영문·숫자·_.-)",
                 fg=TEXT_DIM, bg=BG_DARK, font=F(8)).pack(side="left", padx=(10, 0))

        # ── 자동 압출 ──
        tk.Frame(f, bg=BORDER, height=1).pack(fill="x", pady=(10, 6))
        ar = tk.Frame(f, bg=BG_DARK)
        ar.pack(fill="x", pady=2)
        tk.Label(ar, text="자동 압출", width=10, anchor="w",
                 fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        ttk.Checkbutton(ar, text="경로 시작에 켜고 끝나면 끔",
                        variable=self.autoex_var,
                        command=self._refresh).pack(side="left")
        self._row(f, "압출 속도", self.exrate_var, 0, 20000, 50, "steps/s",
                  "2600~2950이 적당 (2026-08-10 실측)")
        self._row(f, "lead-in", self.leadin_var, 0.0, 20.0, 0.5, "초",
                  "경로 시작 전 미리 압출 — 선 앞부분 비는 것 방지")
        tk.Label(f, text="⚠️ 체크를 끄면 예전처럼 [Extruder 키보드]로 사람이 잡습니다.\n"
                         "   켜면 실패·중단·예외 어느 쪽이든 스크립트가 반드시 끕니다.",
                 fg=TEXT_DIM, bg=BG_DARK, font=F(8),
                 justify="left").pack(anchor="w")

        # ── Z 보정 (판 전체) ──
        # 시작 높이와 다른 값이다. 시작 높이는 이번 실행에만 쓰는 띄움이고,
        # 이건 "교시된 평면 자체가 몇 mm 틀렸나"라 저장되고 모든 도구가 같이 따라온다.
        tk.Frame(f, bg=BORDER, height=1).pack(fill="x", pady=(10, 6))
        zr = tk.Frame(f, bg=BG_DARK)
        zr.pack(fill="x", pady=2)
        tk.Label(zr, text="Z 보정", width=10, anchor="w",
                 fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        ttk.Spinbox(zr, from_=-10.0, to=10.0, increment=0.1,
                    textvariable=self.zcorr_var, width=8).pack(side="left", padx=4)
        tk.Label(zr, text="mm", fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        _btn(zr, "저장", self._save_zcorr).pack(side="left", padx=8)
        tk.Label(zr, textvariable=self.zcorr_status_var, fg=TEXT_DIM, bg=BG_DARK,
                 font=F(8)).pack(side="left", padx=(8, 0))
        tk.Label(f, text="판 전체를 올리는(+) / 내리는(−) 값. 저장하면 Run Stacking·STL도 같이 따라옵니다.\n"
                         "위의 [시작 높이]는 이번 실행에만 쓰는 띄움이고, 이건 교시 평면 자체의 보정입니다.",
                 fg=TEXT_DIM, bg=BG_DARK, font=F(8),
                 justify="left").pack(anchor="w")

        tk.Label(f, textvariable=self.summary_var, fg=GREEN_TEXT, bg=BG_DARK,
                 font=F(10), justify="left").pack(anchor="w", pady=(12, 4))

        tk.Label(f, text="⚠️ 시작 높이 0 이하면 판에 닿습니다. 처음엔 10으로 모양부터 보세요.",
                 fg=TEXT_DIM, bg=BG_DARK, font=F(8),
                 justify="left").pack(anchor="w")

        b = tk.Frame(f, bg=BG_DARK)
        b.pack(fill="x", pady=(14, 0))
        _btn(b, "닿는지만 검사", lambda: self._run(dry=True)).pack(side="left")
        _btn(b, "그리기", lambda: self._run(dry=False)).pack(side="left", padx=8)
        _btn(b, "닫기", self.win.destroy).pack(side="right")

    # ⚠️ 읽기·쓰기 모두 cubemars의 bed_config_io를 쓴다. 여기서 yaml을 직접 다루면
    #    bed_config.yaml의 주석(안전 설명)이 통째로 날아간다.
    def _bed_config_path(self):
        # 활성 베드를 따라간다 — 경사/펠티어를 전환하면 여기도 같이 바뀐다.
        return active_bed_config_path()

    def _bed_io(self):
        mod = bed_config_io_module()
        if mod is None:
            raise RuntimeError("cubemars bed_config_io 를 못 불러왔습니다")
        return mod

    def _load_extruder(self):
        """bed_config의 extruder 값을 창 기본값으로 가져온다 (여기서 저장은 안 한다)."""
        try:
            io = self._bed_io()
            ex = (io.load_config(self._bed_config_path()).get("extruder", {}) or {})
            self.exrate_var.set(int(ex.get("rate", 2800) or 2800))
            self.leadin_var.set(float(ex.get("lead_in_sec", 0.0) or 0.0))
            self.autoex_var.set(bool(ex.get("enabled", False)))
        except Exception:                              # noqa: BLE001 - 기본값으로 진행
            pass

    def _load_zcorr(self):
        try:
            io = self._bed_io()
            self.zcorr_var.set(io.get_z_correction_mm(io.load_config(self._bed_config_path())))
            self.zcorr_status_var.set("(저장된 값)")
        except Exception as exc:                      # noqa: BLE001
            self.zcorr_status_var.set(f"읽기 실패: {exc}")

    def _save_zcorr(self):
        try:
            mm = float(self.zcorr_var.get())
        except (tk.TclError, ValueError):
            messagebox.showerror("값 오류", "숫자를 확인하세요."); return
        try:
            io = self._bed_io()
            path = self._bed_config_path()
            cfg = io.load_config(path)
            saved = io.set_z_correction_mm(cfg, mm)
            io.save_config(path, cfg)
        except ValueError as exc:
            messagebox.showerror("범위 초과", str(exc)); return
        except Exception as exc:                      # noqa: BLE001
            messagebox.showerror("저장 실패", str(exc)); return
        self.zcorr_status_var.set(f"저장됨 {saved:+.2f}mm")
        messagebox.showinfo(
            "Z 보정 저장",
            f"bed_config.yaml 에 {saved:+.3f} mm 로 저장했습니다.\n\n"
            "원 그리기 / Run Stacking / STL 궤적이 다음 실행부터 같이 따라옵니다.")

    def _refresh(self):
        self._refresh_body()
        ok, tag = validate_material_tag(self.material_var.get())
        cur = self.summary_var.get()
        if cur:
            mat = ("⚠️ 재료 태그에 쓸 수 없는 문자" if not ok else
                   f"재료: {tag}" if tag else "재료: (미기록)")
            self.summary_var.set(cur + "\n  " + mat)

    def _refresh_body(self):
        try:
            n = max(1, int(self.layers_var.get()))
            lh = float(self.lh_var.get())
            hv = float(self.hover_var.get())
        except (tk.TclError, ValueError):
            self.summary_var.set("")
            return
        sh = self.shape_var.get()
        fill = self.fill_var.get()
        if fill != "none":
            if sh == "spiral":
                self.summary_var.set(
                    "⚠️ 모양=나선 은 그 자체가 채우기입니다.\n"
                    "   채우기를 쓰려면 모양을 원/사각/… 으로 바꾸세요.")
                return
            try:
                lw = float(self.linew_var.get())
            except (tk.TclError, ValueError):
                self.summary_var.set(""); return
            layer_txt = (f"{n}층 × {lh:.1f}mm = {n*lh:.1f}mm — 층마다 방향을 뒤집어\n"
                         f"  층 사이 이동이 0 (손압출에도 실이 안 생김)"
                         if n > 1 else f"1층 — 높이 {hv:+.1f}mm")
            self.summary_var.set(
                f"{sh} 속 채우기 (나선), 선 간격 {lw:.1f}mm\n  {layer_txt}\n"
                f"  실행 전에 자기겹침을 검사합니다 — 겹치면 안 움직입니다")
            return
        if sh == "spiral":
            self.summary_var.set(
                f"나선 — 중심에서 바깥으로 펴진다 (층 쌓기 없음)\n"
                f"  높이 {hv:+.1f}mm 고정")
        elif n == 1:
            self.summary_var.set(f"{sh} 1층 — 높이 {hv:+.1f}mm 고정")
        else:
            self.summary_var.set(
                f"{sh} {n}층 × {lh:.1f}mm = {n*lh:.1f}mm 쌓기\n"
                f"  {hv:+.1f}mm 에서 시작해 {hv + n*lh:+.1f}mm 까지 나선으로")

    def _run(self, dry):
        try:
            r = float(self.radius_var.get())
            n = max(1, int(self.layers_var.get()))
            lh = float(self.lh_var.get())
            hv = float(self.hover_var.get())
            sp = float(self.speed_var.get())
        except (tk.TclError, ValueError):
            messagebox.showerror("값 오류", "숫자를 확인하세요."); return
        sh = self.shape_var.get()
        fill = self.fill_var.get()
        if fill != "none" and sh == "spiral":
            messagebox.showerror(
                "조합 오류",
                "모양=나선 은 그 자체가 면을 채웁니다.\n"
                "채우기를 쓰려면 모양을 원(circle)으로 두고 채우기=나선 을 고르세요.")
            return
        try:
            lw = float(self.linew_var.get())
            rate = int(self.exrate_var.get())
            lead = float(self.leadin_var.get())
        except (tk.TclError, ValueError):
            messagebox.showerror("값 오류", "선폭 / 압출 속도 / lead-in 을 확인하세요."); return
        ok, tag = validate_material_tag(self.material_var.get())
        if not ok:
            messagebox.showerror(
                "재료 태그 오류",
                f"'{tag}' 에 쓸 수 없는 문자가 있습니다.\n"
                "영문·숫자·_ . - 만 됩니다 (예 potato_2to8).")
            return
        # ⚠️ 실제로 짜는데 재료가 비어 있으면 한 번 묻는다. 2026-08-10 인쇄는 조성을
        #    안 적어서 "2층 성공 / 3층 실패" 데이터를 논문에 못 쓰게 됐다.
        if self.autoex_var.get() and not dry and not tag:
            if not messagebox.askyesno(
                    "재료 미기록",
                    "자동 압출을 켰는데 재료가 비어 있습니다.\n"
                    "이대로 찍으면 이 런은 나중에 재료별로 묶이지 않습니다.\n\n"
                    "그래도 진행할까요?"):
                return
        try:
            parts = build_circle_args({
                "shape": sh, "fill": fill, "line_width": lw,
                "turns": int(self.turns_var.get()), "radius": r, "layers": n,
                "layer_height": lh, "hover": hv, "speed": sp,
                "auto_extrude": bool(self.autoex_var.get()), "rate": rate,
                "lead_in": lead, "material": tag}, dry)
        except (tk.TclError, ValueError) as exc:
            messagebox.showerror("값 오류", str(exc)); return
        if tag:
            save_last_material(tag)
        inner = f'cd "{HOME}/cubemars_ros2_control" && ' + " ".join(parts)
        # ⚠️ 해수부 과제 원천자료 — run 로그와 보고서 산출물을 자동 보관한다.
        #    Run Stacking / STL 궤적과 같은 방식 (_report_run_command).
        cmd = _report_run_command(
            "shape", f"shape_{sh}", inner,
            source_scripts=[os.path.join(HOME, "cubemars_ros2_control",
                                         "scripts", "draw_circle.py")],
            camera=not dry)         # 검사(dry-run)는 로봇이 안 움직이니 관제 카메라로 찍지 않는다
        # ⚠️ label을 "원 그리기"로 둬야 launch()의 MoveIt/Home Zero 검사를 탄다.
        self.launcher.launch({"label": "원 그리기",
                              "title": "원 그리기 (검사)" if dry else "원 그리기",
                              "command": cmd})


CALIB_SCRIPT_DIR = os.path.join(HOME, "cubemars_ros2_control", "scripts")


def _load_calib_module():
    """scripts/extruder_calibrate.py 를 import 한다.

    ⚠️ 회귀·역산·저장 로직을 여기에 다시 짜면 안 된다. 두 벌이 되면 갈라지고,
       논문 숫자가 어느 쪽에서 나온 건지 알 수 없게 된다. GUI는 화면만 맡는다.
    """
    if CALIB_SCRIPT_DIR not in sys.path:
        sys.path.insert(0, CALIB_SCRIPT_DIR)
    import extruder_calibrate
    return extruder_calibrate


class ExtruderCalibWindow:
    """압출량 캘리브레이션 창 — rate(steps/s) ↔ 실제 유량(g/min).

    왜 (2026-08-10): extruder_calibrate.py 는 터미널에서 무게를 타이핑해야 했다.
    사용자는 런처 버튼만 쓴다. 여기서는 [압출] 누르고 저울 숫자만 넣으면 된다.

    측정은 `MOVE <steps> <rate>` 로 한다 — 보드가 정해진 스텝만 돌고 스스로 멈추므로
    사람이 STOP 누르는 타이밍 오차가 아예 없다. 시간은 steps/rate 로 확정된다.

    ⚠️ 여기서 rclpy.spin_once 를 부르면 안 된다. 런처 본체가 이미 spin_ros 로 돌리고
       있어서, 두 군데서 spin 하면 콜백을 서로 뺏어 MOVE DONE 을 놓친다. 상태 메시지는
       launcher.extruder_status_listeners 로 넘겨받는다.
    """

    PHASE_IDLE = "idle"       # 시작 전 / 끝난 뒤
    PHASE_READY = "ready"     # 용기 놓고 [압출] 누르기를 기다림
    PHASE_MOVING = "moving"   # MOVE 실행 중, MOVE DONE 대기
    PHASE_WEIGH = "weigh"     # 무게 입력 대기

    def __init__(self, parent_tk, launcher):
        self.launcher = launcher
        self.win = tk.Toplevel(parent_tk)
        self.win.title("압출 캘리브레이션")
        self.win.geometry("760x820")
        self.win.configure(bg=BG_DARK)

        self.rates_var = tk.StringVar(value="400 700 1000 1300 1600")
        self.repeat_var = tk.IntVar(value=3)
        self.duration_var = tk.DoubleVar(value=20.0)
        self.direction_var = tk.IntVar(value=1)
        self.accel_var = tk.IntVar(value=4000)

        self.weight_var = tk.StringVar(value="")
        self.step_var = tk.StringVar(value="[측정 시작]을 누르세요.")
        self.result_var = tk.StringVar(value="")

        # 역산 (비드 형상 → 필요 유량 → rate)
        self.speed_var = tk.DoubleVar(value=5.0)
        self.width_var = tk.DoubleVar(value=2.0)
        self.lh_var = tk.DoubleVar(value=0.5)
        self.density_var = tk.DoubleVar(value=1.2)
        self.inverse_var = tk.StringVar(value="측정을 끝내면 여기에 나옵니다.")

        self.phase = self.PHASE_IDLE
        self.plan = []            # [(rate, steps, expected_sec), ...]
        self.plan_idx = 0
        self.rep_idx = 0
        self.repeat = 3
        self.rows = []
        self._weights = []
        self._deadline = 0.0
        self._saw_move_done = False
        self._error = None
        self._slope = self._intercept = self._r2 = None
        self._inverse_rate = None
        self._output_dir = None

        self._build_ui()
        launcher.extruder_status_listeners.append(self._on_status)
        self.win.protocol("WM_DELETE_WINDOW", self._close)

    # ── UI ──

    def _num_row(self, parent, label, var, frm, to, inc, unit, hint=""):
        r = tk.Frame(parent, bg=BG_DARK)
        r.pack(fill="x", pady=2)
        tk.Label(r, text=label, width=10, anchor="w",
                 fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        sb = ttk.Spinbox(r, from_=frm, to=to, increment=inc,
                         textvariable=var, width=8)
        sb.pack(side="left", padx=4)
        tk.Label(r, text=unit, fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        if hint:
            tk.Label(r, text=hint, fg=TEXT_DIM, bg=BG_DARK,
                     font=F(8)).pack(side="left", padx=(10, 0))
        return sb

    def _build_ui(self):
        f = tk.Frame(self.win, bg=BG_DARK, padx=18, pady=12)
        f.pack(fill="both", expand=True)

        tk.Label(f, text="압출 캘리브레이션", font=FB(14),
                 fg=TEXT, bg=BG_DARK).pack(anchor="w")
        tk.Label(f, text="rate 마다 정해진 양을 압출하고 저울로 재서 g/min 을 구합니다.\n"
                         "보드가 스스로 멈추므로 스톱워치 오차가 없습니다.",
                 fg=TEXT_DIM, bg=BG_DARK, font=F(9),
                 justify="left").pack(anchor="w", pady=(4, 8))

        # ── 설정 ──
        rr = tk.Frame(f, bg=BG_DARK)
        rr.pack(fill="x", pady=2)
        tk.Label(rr, text="rate 목록", width=10, anchor="w",
                 fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        self._rates_entry = tk.Entry(rr, textvariable=self.rates_var, width=30,
                                     bg=BG_PANEL, fg=TEXT, insertbackground=TEXT,
                                     relief="flat", font=(MONO, 10))
        self._rates_entry.pack(side="left", padx=4)
        tk.Label(rr, text="steps/s, 띄어쓰기로 구분 (2개 이상)",
                 fg=TEXT_DIM, bg=BG_DARK, font=F(8)).pack(side="left", padx=(10, 0))

        self._repeat_sb = self._num_row(f, "반복", self.repeat_var, 1, 10, 1, "회",
                                        "많을수록 σ 가 믿을 만해짐")
        self._dur_sb = self._num_row(f, "1회 시간", self.duration_var, 2.0, 300.0, 5.0, "초",
                                     "rate × 시간 = steps")
        self._accel_sb = self._num_row(f, "가속", self.accel_var, 100, 50000, 500, "steps/s²")

        dr = tk.Frame(f, bg=BG_DARK)
        dr.pack(fill="x", pady=2)
        tk.Label(dr, text="방향", width=10, anchor="w",
                 fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        for value, text in ((1, "1 = 압출"), (0, "0 = 역방향")):
            ttk.Radiobutton(dr, text=text, value=value,
                            variable=self.direction_var).pack(side="left", padx=(0, 8))
        # 1 = 미는 방향 (2026-08-05 실측). extruder_params.yaml / extruder_keyboard.py 와 같은 약속.
        tk.Label(dr, text="캘리브레이션은 항상 1. 0으로 재면 재료가 빨려들어가 무게가 안 나온다",
                 fg=TEXT_DIM, bg=BG_DARK, font=F(8)).pack(side="left", padx=(10, 0))

        # ── 진행 ──
        tk.Frame(f, bg=BORDER, height=1).pack(fill="x", pady=10)
        tk.Label(f, textvariable=self.step_var, fg=GREEN_TEXT, bg=BG_DARK,
                 font=FB(11), justify="left",
                 wraplength=700).pack(anchor="w")

        b1 = tk.Frame(f, bg=BG_DARK)
        b1.pack(fill="x", pady=(8, 0))
        self._start_btn = _btn(b1, "측정 시작", self._start)
        self._start_btn.pack(side="left")
        self._move_btn = _btn(b1, "압출", self._do_move)
        self._move_btn.pack(side="left", padx=8)
        self._abort_btn = _stop_btn(b1, "■ 중단", self._abort)
        self._abort_btn.pack(side="right")

        wr = tk.Frame(f, bg=BG_DARK)
        wr.pack(fill="x", pady=(8, 0))
        tk.Label(wr, text="무게 [g]", width=10, anchor="w",
                 fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        self._weight_entry = tk.Entry(wr, textvariable=self.weight_var, width=12,
                                      bg=BG_PANEL, fg=TEXT, insertbackground=TEXT,
                                      relief="flat", font=(MONO, 11))
        self._weight_entry.pack(side="left", padx=4)
        self._weight_entry.bind("<Return>", lambda e: self._submit_weight())
        self._ok_btn = _btn(wr, "입력", self._submit_weight)
        self._ok_btn.pack(side="left", padx=6)
        self._skip_btn = _btn(wr, "이 회차 건너뛰기", lambda: self._submit_weight(skip=True))
        self._skip_btn.pack(side="left")
        tk.Label(f, text="⚠️ 용기 무게를 뺀 순수 토출량. 저울에 빈 용기 올리고 영점(tare) 잡으면 편합니다.",
                 fg=TEXT_DIM, bg=BG_DARK, font=F(8)).pack(anchor="w", pady=(2, 0))

        # ── 로그 ──
        tk.Frame(f, bg=BORDER, height=1).pack(fill="x", pady=10)
        self._log = tk.Text(f, height=8, bg=BG_PANEL, fg=TEXT, relief="flat",
                            font=(MONO, 9), wrap="none")
        self._log.pack(fill="both", expand=True)
        self._log.configure(state="disabled")

        tk.Label(f, textvariable=self.result_var, fg=GREEN_TEXT, bg=BG_DARK,
                 font=(MONO, 10), justify="left",
                 wraplength=700).pack(anchor="w", pady=(8, 0))

        # ── 역산 ──
        tk.Frame(f, bg=BORDER, height=1).pack(fill="x", pady=10)
        tk.Label(f, text="비드 형상 → 필요 rate (역산)", font=FB(11),
                 fg=TEXT, bg=BG_DARK).pack(anchor="w")
        self._num_row(f, "이동속도", self.speed_var, 0.5, 100.0, 0.5, "mm/s")
        self._num_row(f, "선폭", self.width_var, 0.1, 20.0, 0.1, "mm")
        self._num_row(f, "층 높이", self.lh_var, 0.05, 10.0, 0.05, "mm")
        self._num_row(f, "재료 밀도", self.density_var, 0.05, 10.0, 0.05, "g/cm³")
        tk.Label(f, textvariable=self.inverse_var, fg=GREEN_TEXT, bg=BG_DARK,
                 font=(MONO, 10), justify="left").pack(anchor="w", pady=(6, 0))
        b2 = tk.Frame(f, bg=BG_DARK)
        b2.pack(fill="x", pady=(8, 0))
        _btn(b2, "역산", self._refresh_inverse).pack(side="left")
        _btn(b2, "bed_config 에 기록", self._write_rate).pack(side="left", padx=8)
        _btn(b2, "닫기", self._close).pack(side="right")

        self._apply_phase()

    def _append_log(self, text):
        self._log.configure(state="normal")
        self._log.insert("end", text + "\n")
        self._log.see("end")
        self._log.configure(state="disabled")

    def _apply_phase(self):
        """버튼 활성 상태를 phase 하나로만 결정한다 (곳곳에서 켰다 껐다 하면 반드시 어긋난다)."""
        idle = self.phase == self.PHASE_IDLE
        ready = self.phase == self.PHASE_READY
        weigh = self.phase == self.PHASE_WEIGH
        for widget in (self._rates_entry, self._repeat_sb, self._dur_sb, self._accel_sb):
            widget.configure(state="normal" if idle else "disabled")
        self._start_btn.configure(state="normal" if idle else "disabled")
        self._move_btn.configure(state="normal" if ready else "disabled")
        self._ok_btn.configure(state="normal" if weigh else "disabled")
        self._skip_btn.configure(state="normal" if weigh else "disabled")
        self._weight_entry.configure(state="normal" if weigh else "disabled")
        self._abort_btn.configure(state="disabled" if idle else "normal")
        if weigh:
            self._weight_entry.focus_set()

    def _set_phase(self, phase):
        self.phase = phase
        self._apply_phase()
        if phase == self.PHASE_READY:
            rate, _steps, expected = self.plan[self.plan_idx]
            self.step_var.set(
                f"[{self.plan_idx + 1}/{len(self.plan)}] rate {rate} steps/s — "
                f"{self.rep_idx + 1}/{self.repeat} 회차\n"
                f"빈 용기를 노즐 아래 놓고 [압출] 을 누르세요 (약 {expected:.0f}초).")
        elif phase == self.PHASE_WEIGH:
            rate, _steps, expected = self.plan[self.plan_idx]
            self.step_var.set(
                f"[{self.plan_idx + 1}/{len(self.plan)}] rate {rate} — "
                f"{self.rep_idx + 1}/{self.repeat} 회차 압출 완료.\n"
                f"토출물 무게를 재서 입력하세요.")

    # ── ROS 상태 수신 ──

    def _on_status(self, text):
        """런처의 /extruder/status 콜백이 그대로 넘겨준다 (Tk 스레드에서 호출됨)."""
        if self.phase != self.PHASE_MOVING:
            return
        if text.startswith("ERR") or text.startswith("WD STOP"):
            self._error = text
        elif text.startswith("MOVE DONE"):
            self._saw_move_done = True

    def _bridge_ready(self):
        try:
            return self.launcher.node.count_subscribers(EXTRUDER_COMMAND_TOPIC) > 0
        except Exception:
            return False

    # ── 진행 흐름 ──

    def _start(self):
        raw = self.rates_var.get().replace(",", " ").split()
        try:
            rates = [int(v) for v in raw]
            repeat = int(self.repeat_var.get())
            duration = float(self.duration_var.get())
        except (tk.TclError, ValueError):
            messagebox.showerror("값 오류", "rate 목록과 숫자를 확인하세요.")
            return
        if len(set(rates)) < 2:
            messagebox.showerror("값 오류",
                                 "서로 다른 rate 가 2개 이상 있어야 회귀할 수 있습니다.")
            return
        if any(r <= 0 for r in rates):
            messagebox.showerror("값 오류", "rate 는 0보다 커야 합니다.")
            return
        if repeat < 1 or duration <= 0:
            messagebox.showerror("값 오류", "반복은 1 이상, 1회 시간은 0보다 커야 합니다.")
            return
        if not self._bridge_ready():
            messagebox.showerror(
                "압출 브릿지 없음",
                "extruder_serial_node 가 /extruder/command 를 구독하지 않습니다.\n"
                "[Extruder Launch] 를 먼저 실행하세요.")
            return

        self.plan = []
        for rate in rates:
            steps = int(round(rate * duration))
            self.plan.append((rate, steps, steps / float(rate)))
        self.repeat = repeat
        self.rows = []
        self._weights = []
        self.plan_idx = 0
        self.rep_idx = 0
        self._slope = self._intercept = self._r2 = None
        self.result_var.set("")
        total = sum(expected for _r, _s, expected in self.plan) * repeat
        self._append_log(f"── 측정 시작: rate {rates}, {repeat}회, "
                         f"{duration:g}초  (순수 압출 {total / 60.0:.1f}분)")
        self._set_phase(self.PHASE_READY)

    def _do_move(self):
        if self.phase != self.PHASE_READY:
            return
        rate, steps, expected = self.plan[self.plan_idx]
        self._saw_move_done = False
        self._error = None
        send = self.launcher.publish_extruder_command
        send("STOP")
        send(f"DIR {int(self.direction_var.get())}")
        send(f"ACCEL {int(self.accel_var.get())}")
        send(f"MOVE {steps} {rate}")
        # 여유를 넉넉히 준다 — 가속 구간과 시리얼 지연이 있어 정확히 expected 초가 아니다.
        self._deadline = time.monotonic() + expected * 2.0 + 5.0
        self._set_phase(self.PHASE_MOVING)
        self._tick_moving()

    def _tick_moving(self):
        if self.phase != self.PHASE_MOVING:
            return
        if self._error:
            self._fail(f"압출기가 오류를 보냈습니다:\n{self._error}")
            return
        if self._saw_move_done:
            self.launcher.publish_extruder_command("STATUS")
            self._set_phase(self.PHASE_WEIGH)
            return
        if time.monotonic() >= self._deadline:
            self._fail("MOVE DONE 을 제한 시간 안에 받지 못했습니다.\n"
                       "브릿지와 보드 연결을 확인하고 다시 [압출] 을 누르세요.")
            return
        rate, _steps, expected = self.plan[self.plan_idx]
        left = max(0.0, self._deadline - time.monotonic())
        self.step_var.set(
            f"[{self.plan_idx + 1}/{len(self.plan)}] rate {rate} — "
            f"{self.rep_idx + 1}/{self.repeat} 회차 압출 중…  "
            f"(예상 {expected:.0f}초, 대기 한도 {left:.0f}초)")
        self.win.after(100, self._tick_moving)

    def _fail(self, message):
        self.launcher.publish_extruder_command("STOP")
        self._append_log(f"[실패] {message.splitlines()[0]}")
        self._set_phase(self.PHASE_READY)
        messagebox.showerror("측정 실패", message)

    def _abort(self):
        self.launcher.publish_extruder_command("STOP")
        self._append_log("── 사용자 중단 (STOP 전송)")
        self.step_var.set("중단됨. [측정 시작] 으로 다시 시작하세요.")
        self._set_phase(self.PHASE_IDLE)

    def _submit_weight(self, skip=False):
        if self.phase != self.PHASE_WEIGH:
            return
        value = None
        if not skip:
            raw = self.weight_var.get().strip()
            if raw == "":
                messagebox.showerror("무게 없음",
                                     "무게를 입력하거나 [이 회차 건너뛰기] 를 누르세요.")
                return
            try:
                value = float(raw)
            except ValueError:
                messagebox.showerror("값 오류", "숫자만 입력하세요.")
                return
            if value < 0:
                messagebox.showerror("값 오류", "0 이상이어야 합니다.")
                return
        self._weights.append(value)
        self.weight_var.set("")
        rate = self.plan[self.plan_idx][0]
        self._append_log(f"   rate {rate:>5}  {self.rep_idx + 1}/{self.repeat}회 : "
                         + ("건너뜀" if value is None else f"{value:.3f} g"))
        self._advance()

    def _advance(self):
        self.rep_idx += 1
        if self.rep_idx < self.repeat:
            self._set_phase(self.PHASE_READY)
            return

        rate, steps, expected = self.plan[self.plan_idx]
        valid = [w for w in self._weights if w is not None]
        if valid:
            mean = statistics.fmean(valid)
            stdev = statistics.stdev(valid) if len(valid) >= 2 else 0.0
            row = {
                "rate": rate,
                "steps": steps,
                "expected_sec": expected,
                "mean_weight_g": mean,
                "stdev_weight_g": stdev,
                "g_per_min": mean * 60.0 / expected,
                "mean_start_delay_sec": "",
            }
            for index in range(self.repeat):
                weight = self._weights[index] if index < len(self._weights) else None
                row[f"weight_g_{index + 1}"] = "" if weight is None else weight
                row[f"start_delay_sec_{index + 1}"] = ""
            self.rows.append(row)
            self._append_log(f"rate {rate:>5} → 평균 {mean:.3f} g / {expected:.0f}s = "
                             f"{row['g_per_min']:.3f} g/min   (σ {stdev:.3f})")
        else:
            self._append_log(f"rate {rate:>5} → 유효한 무게가 없어 회귀에서 제외")

        self._weights = []
        self.rep_idx = 0
        self.plan_idx += 1
        if self.plan_idx >= len(self.plan):
            self._finish()
        else:
            self._set_phase(self.PHASE_READY)

    def _finish(self):
        self.launcher.publish_extruder_command("STOP")
        self.step_var.set("측정 완료.")
        self._set_phase(self.PHASE_IDLE)
        if len(self.rows) < 2:
            messagebox.showerror("회귀 불가",
                                 "유효한 rate 가 2개 미만이라 회귀할 수 없습니다.")
            return
        try:
            cal = _load_calib_module()
            output_dir = cal._new_output_dir(os.path.join(HOME, "experiment_records"))
            slope, intercept, r_squared = cal.analyze_and_write_artifacts(
                self.rows, output_dir, repeat=self.repeat, write_csv=True)
        except Exception as exc:                      # noqa: BLE001 - 사용자에게 그대로 보여준다
            messagebox.showerror("저장 실패", f"{exc}")
            return
        self._slope, self._intercept, self._r2 = slope, intercept, r_squared
        self._output_dir = output_dir
        self.result_var.set(
            f"g/min = {slope:.6g} · rate + {intercept:.6g}\n"
            f"R² = {r_squared:.5f}\n"
            f"저장: {output_dir}")
        self._append_log(f"── 저장: {output_dir}  (calibration.csv / .png / FINDINGS.md)")
        self._refresh_inverse()

    # ── 역산 ──

    def _refresh_inverse(self):
        if self._slope is None:
            self.inverse_var.set("측정을 먼저 끝내세요.")
            return
        try:
            cal = _load_calib_module()
            flow = cal.required_flow_g_per_min(
                float(self.speed_var.get()), float(self.width_var.get()),
                float(self.lh_var.get()), float(self.density_var.get()))
            rate = cal.rate_for_flow(flow, self._slope, self._intercept)
        except (tk.TclError, ValueError) as exc:
            self._inverse_rate = None
            self.inverse_var.set(f"계산 불가: {exc}")
            return
        self._inverse_rate = rate
        self.inverse_var.set(f"필요 유량 {flow:.4g} g/min  →  rate {rate:.0f} steps/s")

    def _write_rate(self):
        if self._inverse_rate is None:
            messagebox.showerror("값 없음", "먼저 [역산] 을 누르세요.")
            return
        rate = int(round(self._inverse_rate))
        try:
            cal = _load_calib_module()
            # 활성 베드에 쓴다 — 압출 속도는 베드(재료·높이)마다 다를 수 있다.
            config = active_bed_config_path()
            cal.write_bed_rate(config, rate)
        except Exception as exc:                      # noqa: BLE001
            messagebox.showerror("기록 실패", f"{exc}")
            return
        self._append_log(f"── {os.path.basename(config)} extruder.rate = {rate} 기록")
        messagebox.showinfo("기록 완료",
                            f"{os.path.basename(config)} 의 extruder.rate 를 "
                            f"{rate} 로 바꿨습니다.")

    def _close(self):
        try:
            self.launcher.extruder_status_listeners.remove(self._on_status)
        except ValueError:
            pass
        # ⚠️ 측정 도중에 창을 닫으면 모터가 계속 돌 수 있다. 무조건 STOP 을 보낸다.
        if self.phase != self.PHASE_IDLE:
            self.launcher.publish_extruder_command("STOP")
        self.phase = self.PHASE_IDLE
        self.win.destroy()


class TeachBed2PointWindow:
    def __init__(self, parent_tk, launcher):
        self.launcher = launcher
        self.node = launcher.node
        self.win = tk.Toplevel(parent_tk)
        self.win.title("Teach Bed 2-Point")
        self.win.geometry("760x560")
        self.win.configure(bg=BG_DARK)

        self.width_var = tk.DoubleVar(value=70.0)      # mm
        self.flip_var = tk.BooleanVar(value=False)
        # 짚을 수 있는 곳이 진짜 프린팅 면이 아닐 때의 보정 (mm, 베드좌표).
        # 2026-08-06 현장 실측: 짚는 지점은 실제 플레이트보다 안쪽(왼쪽)으로 30mm,
        # 높이로 5mm 위. u 음수 = 합성하는 왼쪽 방향으로 들어간다.
        self.off_u_var = tk.DoubleVar(value=-30.0)
        self.off_v_var = tk.DoubleVar(value=0.0)
        self.off_n_var = tk.DoubleVar(value=-5.0)
        self.status_var = tk.StringVar(value="우앞부터 짚고 저장하세요.")
        self.captured = {}          # key -> (xyz, quat)
        self.point_vars = {key: tk.StringVar(value=f"{label}: 미저장")
                           for key, label in TEACH_2P_POINTS}
        self._build_ui()

    # ── UI ──
    def _build_ui(self):
        frame = tk.Frame(self.win, bg=BG_DARK, padx=18, pady=16)
        frame.pack(fill="both", expand=True)

        tk.Label(frame, text="Teach Bed 2-Point", font=FB(14),
                 fg=TEXT, bg=BG_DARK).pack(anchor="w")
        tk.Label(frame,
                 text="우앞·우뒤 두 점을 짚어 세로변을 재고, 가로폭은 아래 값으로 왼쪽에 합성합니다.\n"
                      "로봇을 움직이지 않습니다 — Bed Free로 손으로 옮기고 [저장]을 누르세요.",
                 fg=TEXT_DIM, bg=BG_DARK, font=F(9), justify="left").pack(anchor="w", pady=(4, 10))

        # 폭 / 반전
        ctrl = tk.Frame(frame, bg=BG_DARK)
        ctrl.pack(fill="x", pady=(0, 8))
        tk.Label(ctrl, text="가로폭:", fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        ttk.Spinbox(ctrl, from_=5.0, to=300.0, increment=1.0,
                    textvariable=self.width_var, width=7).pack(side="left", padx=4)
        tk.Label(ctrl, text="mm", fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        ttk.Checkbutton(ctrl, text="왼쪽 방향 반전",
                        variable=self.flip_var).pack(side="left", padx=(16, 0))

        # 짚는 곳이 실제 프린팅 면이 아닐 때
        off = tk.Frame(frame, bg=BG_DARK)
        off.pack(fill="x", pady=(0, 8))
        tk.Label(off, text="짚은 점 → 실제 면 오프셋:", fg=TEXT, bg=BG_DARK,
                 font=F(10)).pack(side="left")
        for label, var in (("가로 u", self.off_u_var),
                           ("세로 v", self.off_v_var),
                           ("높이", self.off_n_var)):
            tk.Label(off, text=f"  {label}", fg=TEXT_DIM, bg=BG_DARK,
                     font=F(9)).pack(side="left")
            ttk.Spinbox(off, from_=-200.0, to=200.0, increment=1.0,
                        textvariable=var, width=6).pack(side="left", padx=2)
        tk.Label(off, text="mm  (높이 음수 = 짚은 곳보다 아래)", fg=TEXT_DIM,
                 bg=BG_DARK, font=F(9)).pack(side="left", padx=(6, 0))

        # 점 저장
        panel_border = tk.Frame(frame, bg=BORDER)
        panel_border.pack(fill="x", pady=(4, 8))
        panel = tk.Frame(panel_border, bg=BG_PANEL, padx=10, pady=8)
        panel.pack(fill="both", expand=True, padx=1, pady=1)
        for key, label in TEACH_2P_POINTS:
            row = tk.Frame(panel, bg=BG_PANEL)
            row.pack(fill="x", pady=3)
            _btn(row, f"{label} 저장", lambda k=key: self._capture(k),
                 width=10).pack(side="left")
            tk.Label(row, textvariable=self.point_vars[key], fg=TEXT, bg=BG_PANEL,
                     font=(MONO, 10), anchor="w").pack(side="left", padx=(10, 0))

        act = tk.Frame(frame, bg=BG_DARK)
        act.pack(fill="x", pady=(4, 8))
        _btn(act, "미리보기 (저장 안 함)", lambda: self._run(save=False)).pack(side="left")
        _btn(act, "▶  계산 & 저장", lambda: self._run(save=True),
             bg=PRIMARY_BG, fg=WHITE, hover_bg=PRIMARY_HOVER, hover_fg=WHITE, dis_bg=LAVENDER_100, dis_fg="#B3A3CC",
             font=FB(11)).pack(side="left", padx=(8, 0))
        _btn(act, "초기화", self._reset).pack(side="right")

        self.output = tk.Text(frame, height=14, bg=BG_PANEL, fg=TEXT,
                              insertbackground=TEXT, font=(MONO, 9),
                              relief="flat", highlightthickness=1,
                              highlightbackground=BORDER)
        self.output.pack(fill="both", expand=True)

        tk.Label(frame, textvariable=self.status_var, fg=TEXT_DIM, bg=BG_DARK,
                 font=F(9)).pack(anchor="w", pady=(8, 0))

    # ── 동작 ──
    def _log(self, text):
        self.output.insert("end", text if text.endswith("\n") else text + "\n")
        self.output.see("end")

    def _reset(self):
        self.captured.clear()
        for key, label in TEACH_2P_POINTS:
            self.point_vars[key].set(f"{label}: 미저장")
        self.output.delete("1.0", "end")
        self.status_var.set("초기화됨. 우앞부터 짚고 저장하세요.")

    def _capture(self, key):
        label = dict(TEACH_2P_POINTS)[key]
        pose = self.launcher.lookup_tcp_pose()
        if pose is None:
            self.status_var.set(f"{label}: TCP 좌표를 읽지 못했습니다 — Robot Launch 확인")
            self._log(f"[ERROR] {label}: base_link->tcp TF 없음. Robot Launch가 켜져 있어야 합니다.")
            return
        xyz, quat = pose
        # 관절각도 같이 잡아둔다. 베드만 새로 교시하고 교시 자세를 안 바꾸면
        # direct_teach_approach가 옛 자세로 로봇을 보낸다 (2026-08-06 실제로 겪음).
        joints = None
        if self.launcher.joint_state_ready(max_age_sec=2.0):
            joints = [math.degrees(p) for p in self.launcher.current_joint_positions]
        self.captured[key] = (xyz, quat, joints)
        self.point_vars[key].set(
            f"{label}: [{xyz[0]*1000:8.2f}, {xyz[1]*1000:8.2f}, {xyz[2]*1000:8.2f}] mm")
        self.status_var.set(f"{label} 저장됨.")
        self._log(f"{label} 저장: {xyz[0]:.6f}, {xyz[1]:.6f}, {xyz[2]:.6f}")
        if key == "front_right":
            if joints:
                self._log("  교시 자세(관절각)도 같이 저장: "
                          + ", ".join(f"J{i+1}={d:.1f}°" for i, d in enumerate(joints)))
            else:
                self._log("  [주의] /joint_states 없음 — 교시 자세는 옛 값 그대로 남는다. "
                          "Run Stacking이 엉뚱한 곳으로 갈 수 있다.")

    def _run(self, save):
        missing = [label for key, label in TEACH_2P_POINTS if key not in self.captured]
        if missing:
            self.status_var.set(f"아직 안 짚은 점: {', '.join(missing)}")
            return
        try:
            width_m = float(self.width_var.get()) / 1000.0
            off_u = float(self.off_u_var.get()) / 1000.0
            off_v = float(self.off_v_var.get()) / 1000.0
            off_n = float(self.off_n_var.get()) / 1000.0
        except (tk.TclError, ValueError):
            self.status_var.set("폭/오프셋이 숫자가 아닙니다.")
            return
        if width_m <= 0.0:
            self.status_var.set("가로폭은 0보다 커야 합니다.")
            return

        fr = self.captured["front_right"][0]
        br = self.captured["back_right"][0]
        quat = self.captured["front_right"][1]
        joints = self.captured["front_right"][2]

        # 음수 좌표가 옵션으로 오인되지 않게 --opt=value 형태로 준다.
        cmd = [
            "python3", TEACH_2P_SCRIPT,
            "--width", f"{width_m:.6f}",
            f"--front-right={fr[0]:.6f},{fr[1]:.6f},{fr[2]:.6f}",
            f"--back-right={br[0]:.6f},{br[1]:.6f},{br[2]:.6f}",
            f"--quat={quat[0]:.6f},{quat[1]:.6f},{quat[2]:.6f},{quat[3]:.6f}",
            f"--offset-u={off_u:.6f}",
            f"--offset-v={off_v:.6f}",
            f"--offset-n={off_n:.6f}",
        ]
        if joints:
            cmd.append("--joints=" + ",".join(f"{d:.3f}" for d in joints))
        else:
            cmd.append("--no-teach-pose")
        if self.flip_var.get():
            cmd.append("--flip-u")
        cmd.append("--yes" if save else "--dry-run")

        self.output.delete("1.0", "end")
        self.status_var.set("계산 중...")
        self.win.update_idletasks()
        try:
            proc = subprocess.run(cmd, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, text=True,
                                  timeout=30, check=False)
        except Exception as exc:
            self.status_var.set("스크립트 실행 실패")
            self._log(f"[ERROR] {exc}")
            return

        self._log(proc.stdout.rstrip())
        if proc.returncode != 0:
            self.status_var.set(f"실패 (exit {proc.returncode})")
            return
        if save:
            self.status_var.set("저장 완료 — 왼쪽이 맞는지 확인하세요 (틀리면 반전 체크 후 다시)")
        else:
            self.status_var.set("미리보기 — 값이 맞으면 [계산 & 저장]")


# ─────────────────────────────────────────────────────────────
#  툭툭 이동 (Jog 창 첫 탭) — 순수 계산은 여기, 테스트: test_nudge.py
# ─────────────────────────────────────────────────────────────
#
# 왜 (2026-10-15): 기존 Jog 는 쓰기 어렵다는 사용자 의견.
#   - Joint 탭: 슬라이더를 맞춘 뒤 [목표로 이동]을 따로 눌러야 하고, 슬라이더가 0°에서
#     시작해서 동기화를 잊고 누르면 전 관절이 0° 로 간다.
#   - TCP 탭: X/Y/Z 가 base 인지 bed(u/v/법선, 왼손 좌표계)인지 헷갈린다.
# 그래서 "한 번 누르면 바로 조금 움직이는" 버튼만 둔다. 방향은 사람이 서 있는 위치와
# 상관없이 뜻이 같은 것으로: 위/아래(base Z), 멀리/가까이(로봇 기둥에서 노즐까지 수평 방향),
# 좌/우(그 수직 방향, 사람이 서는 쪽에 따라 반대일 수 있어 [좌우 바꾸기]로 저장).
NUDGE_FLIP_PATH = os.path.join(HOME, ".config", "my_robot_operator_tools", "nudge_flip_lr")
# 몇 mm 움직이는데 관절이 이만큼 넘게 돌면 IK 가 다른 자세(손목 뒤집힘 등)로 튄 것 -> 거부
NUDGE_MAX_JOINT_JUMP_DEG = 10.0
# 속도 상한. 관절 버튼은 기존 Joint 탭과 같은 5°/s. 노즐 버튼은 관절 속도만 막으면
# 10 mm 가 0.4 초(25 mm/s)에 끝나 기존 TCP 탭 최대(5 mm/0.4 s = 12.5 mm/s)의 2배가 됐다
# (2026-10-15 수정) -> 노즐 이동 거리로도 막는다.
NUDGE_JOINT_SPEED_DEG_S = 5.0
NUDGE_IK_JOINT_SPEED_DEG_S = 10.0
NUDGE_CART_SPEED_MM_S = 10.0
NUDGE_MIN_DURATION_S = 0.4
# 한계 비교 허용오차. 하드웨어 각도는 float32 라 89.0° 가 89.0000002° 로 와서, 1° 를 누르면
# "90.0° 밖" 으로 거부됐다 (리뷰 10-16). 이만큼 넘는 목표는 하드웨어가 어차피 한계에서 자른다.
NUDGE_LIMIT_TOL_DEG = 0.01


def nudge_duration(max_joint_delta_deg, joint_speed_deg_s, move_mm=0.0,
                   cart_speed_mm_s=NUDGE_CART_SPEED_MM_S):
    """한 번 이동에 쓸 시간(초): 최소 시간, 관절 속도 상한, 노즐 속도 상한 중 가장 긴 것."""
    return max(NUDGE_MIN_DURATION_S,
               abs(max_joint_delta_deg) / joint_speed_deg_s,
               abs(move_mm) / cart_speed_mm_s)


def nudge_direction(tcp_xyz, kind, flip_lr=False):
    """툭툭 이동 방향 (base 좌표 단위벡터).

    kind: "up" "down" "out"(멀리) "in"(가까이) "left" "right"
    out/in/left/right 는 노즐의 수평 위치로 정한다. 노즐이 로봇 기둥 바로 위
    (수평 거리 < 20 mm)면 방향이 정의되지 않으므로 base +X 를 '멀리'로 쓴다.
    left 는 위에서 내려다볼 때 반시계 방향 (로봇 뒤에서 앞을 볼 때 왼쪽).
    """
    if kind == "up":
        return [0.0, 0.0, 1.0]
    if kind == "down":
        return [0.0, 0.0, -1.0]
    x, y = float(tcp_xyz[0]), float(tcp_xyz[1])
    r = math.hypot(x, y)
    out = [x / r, y / r, 0.0] if r >= 0.020 else [1.0, 0.0, 0.0]
    left = [-out[1], out[0], 0.0]
    if flip_lr:
        left = [-left[0], -left[1], 0.0]
    if kind == "out":
        return out
    if kind == "in":
        return [-out[0], -out[1], 0.0]
    if kind == "left":
        return left
    if kind == "right":
        return [-left[0], -left[1], 0.0]
    raise ValueError(f"모르는 방향: {kind}")


def nudge_joint_target(current_rad, index, step_deg, limits_deg=None):
    """관절 하나만 step_deg 만큼. (목표 rad 리스트, None) 또는 (None, 이유).

    이미 범위 밖에 있는 관절(손으로 J4 를 92° 에 둔 경우 등)은 안쪽으로 가는 것만 허용한다.
    """
    limits_deg = limits_deg or MOTION_LIMITS_DEG
    if index < 0 or index >= len(current_rad):
        return None, f"J{index + 1} 없음"
    lo, hi = limits_deg[index]
    cur_deg = math.degrees(current_rad[index])
    new_deg = cur_deg + float(step_deg)
    tol = NUDGE_LIMIT_TOL_DEG
    outside = new_deg < lo - tol or new_deg > hi + tol
    inward = (hi < new_deg < cur_deg) or (cur_deg < new_deg < lo)
    if outside and not inward:
        return None, f"J{index + 1} 리미트({lo:.0f}° ~ {hi:.0f}°) 밖: {new_deg:.1f}°"
    target = list(current_rad)
    target[index] = math.radians(new_deg)
    return target, None


def nudge_check_ik_target(current_rad, ik_rad, limits_deg=None,
                          max_jump_deg=NUDGE_MAX_JOINT_JUMP_DEG):
    """IK 해를 현재 자세에 가장 가까운 각도로 맞추고 검사. (목표, None) 또는 (None, 이유)."""
    limits_deg = limits_deg or MOTION_LIMITS_DEG
    target = []
    for i, (cur, raw) in enumerate(zip(current_rad, ik_rad)):
        nearest = cur + ((raw - cur + math.pi) % (2.0 * math.pi) - math.pi)
        deg = math.degrees(nearest)
        lo, hi = limits_deg[i]
        if deg < lo - 0.1 or deg > hi + 0.1:
            return None, f"J{i + 1} 리미트({lo:.0f}° ~ {hi:.0f}°) 밖: {deg:.1f}°"
        jump = abs(math.degrees(nearest - cur))
        if jump > max_jump_deg:
            return None, (f"J{i + 1} 이 {jump:.0f}° 나 돌아야 함 (자세가 뒤집히는 해): "
                          f"거부. [툭툭 관절] 탭으로 자세를 바꾸고 다시")
        target.append(nearest)
    return target, None


def load_nudge_flip():
    try:
        with open(NUDGE_FLIP_PATH, encoding="utf-8") as f:
            return f.read().strip() == "1"
    except OSError:
        return False


def save_nudge_flip(flip):
    try:
        os.makedirs(os.path.dirname(NUDGE_FLIP_PATH), exist_ok=True)
        with open(NUDGE_FLIP_PATH, "w", encoding="utf-8") as f:
            f.write("1" if flip else "0")
    except OSError:
        pass


# ─────────────────────────────────────────────────────────────
#  Joint Jog 창
# ─────────────────────────────────────────────────────────────

class JointJogWindow:
    def __init__(self, parent_tk, launcher):
        self.launcher = launcher
        self.node = launcher.node
        self.win = tk.Toplevel(parent_tk)
        self.win.title("Jog 수동 조작")
        self.win.geometry("900x620")
        self.win.resizable(True, True)
        self.win.configure(bg=BG_DARK)
        self.win.protocol("WM_DELETE_WINDOW", self._on_close)
        self.step_var = tk.DoubleVar(value=5.0)
        self.duration_var = tk.DoubleVar(value=3.0)
        self.tcp_step_var = tk.DoubleVar(value=1.0)
        self.tcp_duration_var = tk.DoubleVar(value=0.4)
        self.tcp_frame_var = tk.StringVar(value="bed")
        self.tcp_pos_var = tk.StringVar(value="TCP: --")
        self.bed_axes = None
        self.slider_vars = []
        self.value_labels = []
        self.status_var = tk.StringVar(value="준비됨")
        self.nudge_mm_var = tk.DoubleVar(value=5.0)
        self.nudge_deg_var = tk.DoubleVar(value=2.0)
        self.nudge_flip_var = tk.BooleanVar(value=load_nudge_flip())
        self.nudge_pos_var = tk.StringVar(value="노즐 위치: --")
        self._nudge_busy = False
        self._nudge_busy_since = 0.0
        self._nudge_buttons = []
        self._build_ui()
        # 슬라이더가 0° 에서 시작하면 [목표로 이동] 한 번에 전 관절이 0° 로 간다 -> 열 때 동기화
        if self.launcher.joint_state_ready():
            self._sync()
            self.status_var.set("준비됨: 툭툭 탭 버튼은 누르면 바로 움직입니다")
        self._nudge_tick()

    def _build_ui(self):
        frame = tk.Frame(self.win, bg=BG_DARK, padx=18, pady=16)
        frame.pack(fill="both", expand=True)

        tk.Label(frame, text="Jog 수동 조작", font=FB(14),
                 fg=TEXT, bg=BG_DARK).pack(anchor="w")

        notebook = ttk.Notebook(frame)
        notebook.pack(fill="both", expand=True, pady=(10, 0))

        nudge_joint_tab = tk.Frame(notebook, bg=BG_DARK, padx=4, pady=6)
        nudge_tab = tk.Frame(notebook, bg=BG_DARK, padx=4, pady=6)
        joint_tab = tk.Frame(notebook, bg=BG_DARK, padx=4, pady=6)
        tcp_tab = tk.Frame(notebook, bg=BG_DARK, padx=4, pady=6)
        notebook.add(nudge_joint_tab, text="툭툭 관절")
        notebook.add(nudge_tab, text="툭툭 노즐")
        notebook.add(joint_tab, text="Joint (목표 지정)")
        notebook.add(tcp_tab, text="TCP")

        self._build_nudge_joint_tab(nudge_joint_tab)
        self._build_nudge_tab(nudge_tab)
        self._build_joint_tab(joint_tab)
        self._build_tcp_tab(tcp_tab)

        tk.Label(frame, textvariable=self.status_var, fg=TEXT_DIM, bg=BG_DARK,
                 font=F(9)).pack(anchor="w", pady=(10, 0))

    # ── 툭툭 관절 탭 (창을 열면 이 탭) ─────────────────────────
    def _build_nudge_joint_tab(self, frame):
        tk.Label(frame, text="한 번 누르면 그 관절만 바로 조금 돌아갑니다 (초당 5°). "
                             "움직이는 동안 누른 버튼은 무시됩니다.",
                 fg=TEXT_DIM, bg=BG_DARK, font=F(9)).pack(anchor="w", pady=(6, 6))

        st = tk.Frame(frame, bg=BG_DARK)
        st.pack(anchor="w", pady=(0, 10))
        tk.Label(st, text="한 번에", fg=TEXT, bg=BG_DARK,
                 font=FB(12)).pack(side="left", padx=(0, 8))
        for v in (1.0, 2.0, 5.0):
            tk.Radiobutton(st, text=f"{v:g}°", variable=self.nudge_deg_var, value=v,
                           indicatoron=0, width=4, font=FB(12),
                           bg=WHITE, fg=TEXT, selectcolor=LAVENDER_200,
                           activebackground=BTN_HOVER, activeforeground=MINT,
                           bd=0, relief="flat", highlightthickness=1, highlightbackground=BORDER,
                           padx=8, pady=4, cursor="hand2").pack(side="left", padx=3)

        pb = tk.Frame(frame, bg=BORDER)
        pb.pack(anchor="w")
        panel = tk.Frame(pb, bg=BG_PANEL, padx=16, pady=10)
        panel.pack(fill="both", expand=True, padx=1, pady=1)
        big = FB(14)
        self._nudge_joint_labels = []
        self._nudge_joint_buttons = []
        for i, (lo, hi) in enumerate(MOTION_LIMITS_DEG):
            tk.Label(panel, text=f"J{i+1}", font=(MONO, 13, "bold"),
                     fg=MINT, bg=BG_PANEL).grid(row=i, column=0, padx=(0, 12), pady=3)
            minus = _btn(panel, "−", lambda i=i: self._nudge_joint(i, -1), width=5, font=big)
            minus.grid(row=i, column=1, pady=3)
            lbl = tk.Label(panel, text="--", width=9, anchor="e", fg=TEXT, bg=BG_PANEL,
                           font=(MONO, 14))
            lbl.grid(row=i, column=2, padx=10)
            plus = _btn(panel, "+", lambda i=i: self._nudge_joint(i, +1), width=5, font=big)
            plus.grid(row=i, column=3, pady=3)
            tk.Label(panel, text=f"{lo:.0f}° ~ {hi:.0f}°", fg=TEXT_DIM, bg=BG_PANEL,
                     font=F(9)).grid(row=i, column=4, padx=(14, 0), sticky="w")
            self._nudge_joint_labels.append(lbl)
            self._nudge_joint_buttons.append((minus, plus))
            self._nudge_buttons.extend((minus, plus))

        # 버튼 글자에 고른 각도를 보인다 (−2° / +2°): 누르면 얼마나 도는지 바로 보이게
        def _relabel(*_):
            try:
                step = float(self.nudge_deg_var.get())
                for minus, plus in self._nudge_joint_buttons:
                    minus.config(text=f"−{step:g}°")
                    plus.config(text=f"+{step:g}°")
            except (tk.TclError, ValueError):
                pass
        self._deg_trace = self.nudge_deg_var.trace_add("write", _relabel)
        frame.bind("<Destroy>", lambda e: self._drop_deg_trace(), add="+")
        _relabel()

        self._add_nudge_stop(frame)

    # ── 툭툭 노즐 탭 ──────────────────────────────────────────
    def _build_nudge_tab(self, frame):
        tk.Label(frame, text="누르면 바로 조금씩 움직입니다. 움직이는 동안은 다음 버튼이 무시됩니다. "
                             "노즐 이동은 MoveIt 이 켜져 있어야 합니다.",
                 fg=TEXT_DIM, bg=BG_DARK, font=F(9)).pack(anchor="w", pady=(6, 2))
        tk.Label(frame, textvariable=self.nudge_pos_var, fg=TEXT, bg=BG_DARK,
                 font=(MONO, 10)).pack(anchor="w", pady=(0, 6))

        lb = tk.Frame(frame, bg=BORDER)
        lb.pack(anchor="w")
        left = tk.Frame(lb, bg=BG_PANEL, padx=12, pady=10)
        left.pack(fill="both", expand=True, padx=1, pady=1)
        tk.Label(left, text="노즐 이동 (노즐 방향은 그대로)", fg=MINT, bg=BG_PANEL,
                 font=FB(10)).pack(anchor="w")
        st = tk.Frame(left, bg=BG_PANEL)
        st.pack(anchor="w", pady=(6, 8))
        for v in (1.0, 5.0, 10.0):
            ttk.Radiobutton(st, text=f"{v:g} mm", variable=self.nudge_mm_var, value=v).pack(side="left", padx=3)

        big = FB(12)
        grid = tk.Frame(left, bg=BG_PANEL)
        grid.pack(anchor="w")
        cells = (("멀리 ▲", "out", 0, 1), ("◀ 왼쪽", "left", 1, 0), ("오른쪽 ▶", "right", 1, 2),
                 ("가까이 ▼", "in", 2, 1))
        for text, kind, r, c in cells:
            b = _btn(grid, text, lambda k=kind: self._nudge_cart(k), width=8, font=big)
            b.grid(row=r, column=c, padx=3, pady=3)
            self._nudge_buttons.append(b)
        zc = tk.Frame(grid, bg=BG_PANEL)
        zc.grid(row=0, column=4, rowspan=3, padx=(18, 0))
        for text, kind in (("위로 ⤒", "up"), ("아래로 ⤓", "down")):
            b = _btn(zc, text, lambda k=kind: self._nudge_cart(k), width=8, font=big)
            b.pack(pady=6)
            self._nudge_buttons.append(b)
        ttk.Checkbutton(left, text="좌우 바꾸기 (왼쪽을 눌렀는데 오른쪽으로 가면 체크)",
                        variable=self.nudge_flip_var,
                        command=lambda: save_nudge_flip(self.nudge_flip_var.get())
                        ).pack(anchor="w", pady=(10, 0))
        tk.Label(left, text="멀리/가까이 = 로봇 기둥에서 노즐 쪽으로 / 기둥 쪽으로 (수평)",
                 fg=TEXT_DIM, bg=BG_PANEL, font=F(8)).pack(anchor="w", pady=(4, 0))

        self._add_nudge_stop(frame)

    def _drop_deg_trace(self):
        """_relabel trace 해제. trace 가 self 를 붙잡고 있어서 안 지우면 닫힌 창이 메모리에 남는다."""
        tid = getattr(self, "_deg_trace", None)
        if tid is None:
            return
        self._deg_trace = None
        try:
            self.nudge_deg_var.trace_remove("write", tid)
        except (tk.TclError, ValueError):
            pass

    def _add_nudge_stop(self, frame):
        stop = tk.Button(frame, text="■  정지", command=self._nudge_stop,
                         bg=STOP_BG, fg=STOP_FG, activebackground=STOP_HOVER,
                         activeforeground=STOP_FG_HOVER, font=FB(12),
                         bd=0, relief="flat", cursor="hand2", padx=18, pady=6)
        stop.pack(anchor="w", pady=(12, 0))
        return stop

    def _nudge_tick(self):
        """0.25초마다 노즐 위치·관절 각도 표시 (TF 라 MoveIt 없어도 됨)."""
        try:
            if not self.win.winfo_exists():
                return
        except tk.TclError:
            return
        try:
            t = self.launcher.tf_buffer.lookup_transform(BASE_LINK, TCP_LINK, rclpy.time.Time())
            p = t.transform.translation
            self.nudge_pos_var.set(f"노즐 위치 (base): X={p.x*1000:7.1f}  Y={p.y*1000:7.1f}  "
                                   f"Z={p.z*1000:7.1f} mm" + ("   [이동 중]" if self._nudge_busy else ""))
        except Exception:
            self.nudge_pos_var.set("노즐 위치: -- (Robot Launch 전이거나 TF 없음)")
        cur = self.launcher.current_joint_positions[:6]
        if self.launcher.joint_state_ready() and len(cur) == 6:
            for lbl, rad in zip(self._nudge_joint_labels, cur):
                lbl.config(text=f"{math.degrees(rad):7.1f}°")
        self.win.after(250, self._nudge_tick)

    def _nudge_ready(self, need_moveit):
        # 결과 콜백이 끝내 안 오면(컨트롤러가 죽는 등) 버튼이 영영 잠기므로 20초 지나면 푼다
        if self._nudge_busy and time.time() - self._nudge_busy_since < 20.0:
            self.status_var.set("아직 움직이는 중 — 끝나면 다시 누르세요")
            return False
        if not self.launcher.joint_state_ready() or len(self.launcher.current_joint_positions) < 6:
            self.status_var.set("Joint 상태 없음 — Robot Launch 확인")
            return False
        if not self.launcher.trajectory_client.server_is_ready():
            self.status_var.set("JTC Action 서버 준비 안됨 — Robot Launch 확인")
            return False
        if need_moveit and not self.launcher.ik_client.service_is_ready():
            self.status_var.set("노즐 이동은 MoveIt 필요: [MoveIt Launch] 먼저 ([툭툭 관절] 탭은 없어도 됨)")
            return False
        return True

    def _nudge_joint(self, index, direction):
        if not self._nudge_ready(need_moveit=False):
            return
        current = list(self.launcher.current_joint_positions[:6])
        step = float(self.nudge_deg_var.get()) * direction
        target, err = nudge_joint_target(current, index, step)
        if err:
            self.status_var.set(f"거부: {err}")
            return
        self._nudge_send(target, f"J{index+1} {step:+g}°", NUDGE_JOINT_SPEED_DEG_S)

    def _nudge_cart(self, kind):
        if not self._nudge_ready(need_moveit=True):
            return
        try:
            t = self.launcher.tf_buffer.lookup_transform(BASE_LINK, TCP_LINK, rclpy.time.Time())
        except Exception as e:
            self.status_var.set(f"노즐 위치를 못 읽음: {e}")
            return
        p, q = t.transform.translation, t.transform.rotation
        d = nudge_direction([p.x, p.y, p.z], kind, self.nudge_flip_var.get())
        step_m = float(self.nudge_mm_var.get()) * 0.001
        pose = PoseStamped()
        pose.header.frame_id = BASE_LINK
        pose.pose.position.x = p.x + d[0] * step_m
        pose.pose.position.y = p.y + d[1] * step_m
        pose.pose.position.z = p.z + d[2] * step_m
        pose.pose.orientation = q
        req = GetPositionIK.Request()
        req.ik_request.group_name = PLANNING_GROUP
        req.ik_request.robot_state = self._current_robot_state()
        req.ik_request.avoid_collisions = True
        req.ik_request.ik_link_name = TCP_LINK
        req.ik_request.pose_stamped = pose
        req.ik_request.timeout = ros_duration(0.5)
        current = list(self.launcher.current_joint_positions[:6])
        step_mm = float(self.nudge_mm_var.get())
        label = {"up": "위로", "down": "아래로", "out": "멀리", "in": "가까이",
                 "left": "왼쪽", "right": "오른쪽"}[kind] + f" {step_mm:g}mm"
        self._nudge_busy, self._nudge_busy_since = True, time.time()  # IK 계산 중에도 연타 막기
        fut = self.launcher.ik_client.call_async(req)
        fut.add_done_callback(
            lambda f: self.win.after(0, lambda: self._nudge_after_ik(f, current, label, step_mm)))
        self.status_var.set(f"{label}: 계산 중...")

    def _nudge_after_ik(self, future, current, label, step_mm):
        self._nudge_busy = False
        try:
            resp = future.result()
        except Exception as e:
            self.status_var.set(f"IK 실패: {e}")
            return
        if resp is None or resp.error_code.val != 1:
            code = None if resp is None else resp.error_code.val
            self.status_var.set(f"{label}: 갈 수 없는 위치 (IK error_code={code}) — 거기까지가 한계")
            return
        by_name = dict(zip(resp.solution.joint_state.name, resp.solution.joint_state.position))
        if not all(n in by_name for n in JOINT_NAMES):
            self.status_var.set("IK 결과에 필요한 joint가 없음")
            return
        target, err = nudge_check_ik_target(current, [float(by_name[n]) for n in JOINT_NAMES])
        if err:
            self.status_var.set(f"{label}: {err}")
            return
        self._nudge_send(target, label, NUDGE_IK_JOINT_SPEED_DEG_S, move_mm=step_mm)

    def _nudge_send(self, target, label, joint_speed_deg_s, move_mm=0.0):
        """_send_joint_target 과 같지만 끝날 때까지 다음 버튼을 막는다."""
        current = list(self.launcher.current_joint_positions[:6])
        max_delta = max(abs(math.degrees(t - c)) for c, t in zip(current, target))
        dur = nudge_duration(max_delta, joint_speed_deg_s, move_mm)
        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        for r, ts in ((0.0, 0.0), (1.0, dur)):
            pt = JointTrajectoryPoint()
            pt.positions = [c + (t - c) * r for c, t in zip(current, target)]
            pt.time_from_start = ros_duration(ts)
            msg.points.append(pt)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = msg
        goal.path_tolerance = [self._jtol(n, math.radians(180.0)) for n in JOINT_NAMES]
        goal.goal_tolerance = [self._jtol(n, math.radians(2.0)) for n in JOINT_NAMES]
        goal.goal_time_tolerance = RosDuration(sec=5, nanosec=0)
        self._nudge_busy, self._nudge_busy_since = True, time.time()
        self.status_var.set(f"{label} 이동 중 ({dur:.1f}초)")

        def _done(text):
            self._nudge_busy = False
            self.win.after(0, lambda: self.status_var.set(text))

        def _resp(f):
            try:
                gh = f.result()
            except Exception as e:
                _done(f"Goal 전송 실패: {e}"); return
            if gh is None or not gh.accepted:
                _done("JTC에서 Goal 거부됨"); return
            gh.get_result_async().add_done_callback(_res)

        def _res(f):
            try:
                r = f.result(); code = r.result.error_code if r and r.result else None
                status = r.status if r else None
            except Exception as e:
                _done(f"결과 실패: {e}"); return
            # 취소된 goal 도 error_code 는 기본값 0 이라 status 까지 봐야 한다
            if status == GoalStatus.STATUS_SUCCEEDED and code == 0:
                _done(f"완료 → {label}")
            elif status == GoalStatus.STATUS_CANCELED:
                _done(f"{label}: 취소됨 (정지)")
            else:
                _done(f"{label}: 중단됨 (status={status}, error_code={code})")

        self.launcher.trajectory_client.send_goal_async(goal).add_done_callback(_resp)

    def _nudge_stop(self):
        self.launcher.emergency_stop()
        self._nudge_busy = False
        self.status_var.set("정지 요청 보냄")

    # ── Joint 탭 ──────────────────────────────────────────────
    def _build_joint_tab(self, frame):
        ctrl = tk.Frame(frame, bg=BG_DARK)
        ctrl.pack(fill="x", pady=(10, 4))
        tk.Label(ctrl, text="스텝:", fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        for s in (1.0, 5.0, 10.0):
            ttk.Radiobutton(ctrl, text=f"{s:.0f}°", variable=self.step_var, value=s).pack(side="left", padx=3)
        tk.Label(ctrl, text="    이동 시간:", fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        ttk.Spinbox(ctrl, from_=0.5, to=120.0, increment=0.5,
                    textvariable=self.duration_var, width=5).pack(side="left", padx=3)
        tk.Label(ctrl, text="초", fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")

        panel_border = tk.Frame(frame, bg=BORDER)
        panel_border.pack(fill="x", pady=(8, 4))
        panel = tk.Frame(panel_border, bg=BG_PANEL, padx=10, pady=8)
        panel.pack(fill="both", expand=True, padx=1, pady=1)
        tk.Label(panel, text="목표 위치 (도)", fg=MINT, bg=BG_PANEL,
                 font=FB(9)).pack(anchor="w", pady=(0, 6))

        for i, (lo, hi) in enumerate(MOTION_LIMITS_DEG):
            var = tk.DoubleVar(value=0.0)
            self.slider_vars.append(var)
            row = tk.Frame(panel, bg=BG_PANEL)
            row.pack(fill="x", pady=2)
            tk.Label(row, text=f"J{i+1}", width=3, font=(MONO, 10, "bold"),
                     fg=MINT, bg=BG_PANEL).pack(side="left")
            lbl = tk.Label(row, text="   0.0°", width=9, anchor="e",
                           fg=TEXT, bg=BG_PANEL, font=(MONO, 10))
            lbl.pack(side="left", padx=(4, 0))
            self.value_labels.append(lbl)
            _btn(row, " − ", lambda i=i: self._step(i, -1), font=F(9)).pack(side="left", padx=(6, 0))
            ttk.Scale(row, from_=lo, to=hi, variable=var, orient="horizontal",
                      command=lambda v, i=i: self._on_slider(i, float(v))).pack(side="left", padx=4, fill="x", expand=True)
            _btn(row, " + ", lambda i=i: self._step(i, +1), font=F(9)).pack(side="left", padx=(0, 6))
            tk.Label(row, text=f"{lo:.0f}° ~ {hi:.0f}°", fg=TEXT_DIM, bg=BG_PANEL,
                     font=F(8), width=14).pack(side="left")

        pose_row = tk.Frame(frame, bg=BG_DARK)
        pose_row.pack(fill="x", pady=(10, 4))
        tk.Label(pose_row, text="빠른 자세:", fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        for name, angles in SAFE_POSES_DEG.items():
            _btn(pose_row, name, lambda a=angles: self._set_pose(a)).pack(side="left", padx=4)
        _btn(pose_row, "Home Zero 이동", self._move_home_zero).pack(side="left", padx=(12, 4))

        act = tk.Frame(frame, bg=BG_DARK)
        act.pack(fill="x", pady=(10, 0))
        _btn(act, "로봇에서 동기화", self._sync).pack(side="left", padx=(0, 8))
        _btn(act, "▶  목표로 이동", self._move,
             bg=PRIMARY_BG, fg=WHITE, hover_bg=PRIMARY_HOVER, hover_fg=WHITE, dis_bg=LAVENDER_100, dis_fg="#B3A3CC",
             font=FB(11)).pack(side="left")

    def _build_tcp_tab(self, frame):
        ctrl = tk.Frame(frame, bg=BG_DARK)
        ctrl.pack(fill="x", pady=(10, 4))
        tk.Label(ctrl, text="스텝:", fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        for s in (0.5, 1.0, 5.0):
            ttk.Radiobutton(ctrl, text=f"{s:g} mm", variable=self.tcp_step_var, value=s).pack(side="left", padx=3)
        tk.Label(ctrl, text="    이동 시간:", fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        ttk.Spinbox(ctrl, from_=0.3, to=20.0, increment=0.1,
                    textvariable=self.tcp_duration_var, width=5).pack(side="left", padx=3)
        tk.Label(ctrl, text="초", fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        tk.Label(ctrl, text="    기준:", fg=TEXT, bg=BG_DARK, font=F(10)).pack(side="left")
        ttk.Radiobutton(ctrl, text="bed", variable=self.tcp_frame_var, value="bed").pack(side="left", padx=3)
        ttk.Radiobutton(ctrl, text="base", variable=self.tcp_frame_var, value="base").pack(side="left", padx=3)

        panel_border = tk.Frame(frame, bg=BORDER)
        panel_border.pack(fill="x", pady=(8, 4))
        panel = tk.Frame(panel_border, bg=BG_PANEL, padx=14, pady=12)
        panel.pack(fill="both", expand=True, padx=1, pady=1)

        tk.Label(panel, text="TCP Jog", fg=MINT, bg=BG_PANEL,
                 font=FB(10)).pack(anchor="w", pady=(0, 10))
        tk.Label(panel, textvariable=self.tcp_pos_var, fg=TEXT_DIM, bg=BG_PANEL,
                 font=(MONO, 10)).pack(anchor="w", pady=(0, 12))

        grid = tk.Frame(panel, bg=BG_PANEL)
        grid.pack(anchor="w")
        axes = (("X", 0), ("Y", 1), ("Z", 2))
        for row_idx, (label, axis) in enumerate(axes):
            tk.Label(grid, text=label, width=3, font=(MONO, 11, "bold"),
                     fg=MINT, bg=BG_PANEL).grid(row=row_idx, column=0, padx=(0, 8), pady=5)
            _btn(grid, "−", lambda a=axis: self._tcp_jog(a, -1), width=5,
                 font=FB(12)).grid(row=row_idx, column=1, padx=4, pady=5)
            _btn(grid, "+", lambda a=axis: self._tcp_jog(a, +1), width=5,
                 font=FB(12)).grid(row=row_idx, column=2, padx=4, pady=5)

        act = tk.Frame(frame, bg=BG_DARK)
        act.pack(fill="x", pady=(10, 0))
        _btn(act, "TCP 위치 갱신", self._refresh_tcp).pack(side="left", padx=(0, 8))
        _btn(act, "로봇에서 Joint 동기화", self._sync).pack(side="left")

    def _on_slider(self, i, value):
        self.value_labels[i].config(text=f"{value:7.1f}°")

    def _step(self, i, direction):
        lo, hi = MOTION_LIMITS_DEG[i]
        nv = max(lo, min(hi, self.slider_vars[i].get() + self.step_var.get() * direction))
        self.slider_vars[i].set(nv)
        self.value_labels[i].config(text=f"{nv:7.1f}°")

    def _set_pose(self, angles_deg):
        for i, d in enumerate(angles_deg):
            self.slider_vars[i].set(d)
            self.value_labels[i].config(text=f"{d:7.1f}°")

    def _sync(self):
        for i, rad in enumerate(self.launcher.current_joint_positions[:6]):
            d = math.degrees(rad)
            self.slider_vars[i].set(d)
            self.value_labels[i].config(text=f"{d:7.1f}°")
        self.status_var.set("로봇에서 동기화 완료 — [목표로 이동] 버튼을 누르세요")

    def _move(self):
        target = [math.radians(v.get()) for v in self.slider_vars]
        astr = "  ".join(f"J{i+1}:{math.degrees(p):6.1f}°" for i, p in enumerate(target))
        self._send_joint_target(target, float(self.duration_var.get()), astr, max_speed_deg_s=5.0)

    def _send_joint_target(self, target, requested_duration, label, max_speed_deg_s=5.0):
        msg = JointTrajectory()
        msg.joint_names = JOINT_NAMES
        current = list(self.launcher.current_joint_positions[:6])
        if not self.launcher.joint_state_ready() or len(current) != len(JOINT_NAMES):
            self.status_var.set("Joint 상태 없음 — 동기화 또는 Robot Launch 확인")
            return
        max_delta = max(abs(math.degrees(t - c)) for c, t in zip(current, target))
        req_dur = max(float(requested_duration), 0.3)
        dur = max(req_dur, max_delta / max(0.1, float(max_speed_deg_s)))
        seg = max(1, int(math.ceil(max_delta / 2.0)))
        sp = JointTrajectoryPoint()
        sp.positions = current
        sp.time_from_start = RosDuration(sec=0, nanosec=0)
        msg.points.append(sp)
        for step in range(1, seg + 1):
            r = step / seg
            pt = JointTrajectoryPoint()
            pt.positions = [c + (t - c) * r for c, t in zip(current, target)]
            ts = dur * r
            pt.time_from_start = RosDuration(sec=int(ts), nanosec=int((ts - int(ts)) * 1e9))
            msg.points.append(pt)
        if not self.launcher.trajectory_client.server_is_ready():
            self.status_var.set("JTC Action 서버 준비 안됨 — Robot Launch 확인")
            return
        goal = FollowJointTrajectory.Goal()
        goal.trajectory = msg
        goal.path_tolerance = [self._jtol(n, math.radians(180.0)) for n in JOINT_NAMES]
        goal.goal_tolerance = [self._jtol(n, math.radians(2.0)) for n in JOINT_NAMES]
        goal.goal_time_tolerance = RosDuration(sec=10, nanosec=0)
        fut = self.launcher.trajectory_client.send_goal_async(goal)

        def _resp(f):
            try:
                gh = f.result()
            except Exception as e:
                self.status_var.set(f"Goal 전송 실패: {e}"); return
            if gh is None or not gh.accepted:
                self.status_var.set("JTC에서 Goal 거부됨"); return
            self.status_var.set(f"수락됨 ({dur:.1f}초, {seg}구간) → {label}")
            gh.get_result_async().add_done_callback(_res)

        def _res(f):
            try:
                r = f.result(); code = r.result.error_code if r and r.result else None
            except Exception as e:
                self.status_var.set(f"Goal 결과 실패: {e}"); return
            self.status_var.set(f"완료 → {label}" if code == 0 else f"JTC 실패: error_code={code}")

        fut.add_done_callback(_resp)
        self.status_var.set(f"전송 중 ({dur:.1f}초, {seg}구간) → {label}")

    def _current_robot_state(self):
        state = RobotState()
        state.joint_state.name = list(JOINT_NAMES)
        state.joint_state.position = list(self.launcher.current_joint_positions[:6])
        return state

    def _refresh_tcp(self):
        self.bed_axes = None
        if not self.launcher.joint_state_ready():
            self.status_var.set("Joint 상태 없음 — Robot Launch 확인")
            return
        if not self.launcher.fk_client.service_is_ready():
            self.status_var.set("/compute_fk 없음 — MoveIt Launch 확인")
            return
        req = GetPositionFK.Request()
        req.header.frame_id = BASE_LINK
        req.fk_link_names = [TCP_LINK]
        req.robot_state = self._current_robot_state()
        fut = self.launcher.fk_client.call_async(req)
        fut.add_done_callback(lambda f: self.win.after(0, lambda: self._handle_tcp_refresh(f)))
        self.status_var.set("TCP 위치 계산 중...")

    def _handle_tcp_refresh(self, future):
        try:
            resp = future.result()
        except Exception as e:
            self.status_var.set(f"FK 실패: {e}")
            return
        if resp is None or resp.error_code.val != 1 or not resp.pose_stamped:
            code = None if resp is None else resp.error_code.val
            self.status_var.set(f"FK 실패: error_code={code}")
            return
        p = resp.pose_stamped[0].pose.position
        self.tcp_pos_var.set(f"TCP: X={p.x*1000.0:7.2f}  Y={p.y*1000.0:7.2f}  Z={p.z*1000.0:7.2f} mm")
        self.status_var.set("TCP 위치 갱신 완료")

    def _tcp_jog(self, axis, direction):
        if not self.launcher.joint_state_ready():
            self.status_var.set("Joint 상태 없음 — Robot Launch 확인")
            return
        if not self.launcher.fk_client.service_is_ready():
            self.status_var.set("/compute_fk 없음 — MoveIt Launch 확인")
            return
        if not self.launcher.ik_client.service_is_ready():
            self.status_var.set("/compute_ik 없음 — MoveIt Launch 확인")
            return
        if not self.launcher.trajectory_client.server_is_ready():
            self.status_var.set("JTC Action 서버 준비 안됨 — Robot Launch 확인")
            return

        req = GetPositionFK.Request()
        req.header.frame_id = BASE_LINK
        req.fk_link_names = [TCP_LINK]
        req.robot_state = self._current_robot_state()
        fut = self.launcher.fk_client.call_async(req)
        fut.add_done_callback(
            lambda f, a=axis, d=direction: self.win.after(0, lambda: self._handle_fk_for_tcp_jog(f, a, d))
        )
        axis_name = "XYZ"[axis]
        self.status_var.set(f"TCP {axis_name}{'+' if direction > 0 else '-'} jog 준비 중...")

    def _handle_fk_for_tcp_jog(self, future, axis, direction):
        try:
            resp = future.result()
        except Exception as e:
            self.status_var.set(f"FK 실패: {e}")
            return
        if resp is None or resp.error_code.val != 1 or not resp.pose_stamped:
            code = None if resp is None else resp.error_code.val
            self.status_var.set(f"FK 실패: error_code={code}")
            return

        pose = resp.pose_stamped[0].pose
        try:
            direction_vec = self._tcp_direction_vector(axis)
        except RuntimeError as e:
            self.status_var.set(str(e))
            return
        step_m = float(self.tcp_step_var.get()) * 0.001 * float(direction)
        pose.position.x += direction_vec[0] * step_m
        pose.position.y += direction_vec[1] * step_m
        pose.position.z += direction_vec[2] * step_m

        req = GetPositionIK.Request()
        req.ik_request.group_name = PLANNING_GROUP
        req.ik_request.robot_state = self._current_robot_state()
        req.ik_request.avoid_collisions = True
        req.ik_request.ik_link_name = TCP_LINK
        req.ik_request.pose_stamped = PoseStamped()
        req.ik_request.pose_stamped.header.frame_id = BASE_LINK
        req.ik_request.pose_stamped.pose = pose
        req.ik_request.timeout = ros_duration(0.5)
        fut = self.launcher.ik_client.call_async(req)
        fut.add_done_callback(
            lambda f, a=axis, d=direction: self.win.after(0, lambda: self._handle_tcp_ik(f, a, d))
        )
        axis_name = "XYZ"[axis]
        self.status_var.set(
            f"TCP {self.tcp_frame_var.get()} {axis_name}{'+' if direction > 0 else '-'} IK 계산 중..."
        )

    def _tcp_direction_vector(self, axis):
        if self.tcp_frame_var.get() == "base":
            return ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0])[axis]
        axes = self._load_bed_axes()
        return axes[axis]

    def _load_bed_axes(self):
        if self.bed_axes is not None:
            return self.bed_axes
        try:
            with open(active_bed_config_path(), "r") as f:
                cfg = yaml.safe_load(f) or {}
        except OSError as e:
            raise RuntimeError(f"bed_config.yaml 읽기 실패: {e}")

        bed = cfg.get("bed", {}) or {}
        cal = bed.get("calibration", {}) or {}
        source = cal if cal.get("enabled", False) else bed
        axis_u = _unit_vec(source.get("axis_u"), [1.0, 0.0, 0.0])
        axis_v = _unit_vec(source.get("axis_v"), [0.0, 1.0, 0.0])
        normal = _unit_vec(source.get("normal"), [0.0, 0.0, 1.0])
        self.bed_axes = (axis_u, axis_v, normal)
        return self.bed_axes

    def _handle_tcp_ik(self, future, axis, direction):
        try:
            resp = future.result()
        except Exception as e:
            self.status_var.set(f"IK 실패: {e}")
            return
        if resp is None or resp.error_code.val != 1:
            code = None if resp is None else resp.error_code.val
            self.status_var.set(f"IK 실패: error_code={code}")
            return

        pos_by_name = dict(zip(resp.solution.joint_state.name, resp.solution.joint_state.position))
        if not all(name in pos_by_name for name in JOINT_NAMES):
            self.status_var.set("IK 결과에 필요한 joint가 없음")
            return

        current = list(self.launcher.current_joint_positions[:6])
        target = []
        for i, name in enumerate(JOINT_NAMES):
            raw = float(pos_by_name[name])
            cur = current[i]
            nearest = cur + ((raw - cur + math.pi) % (2.0 * math.pi) - math.pi)
            lo, hi = MOTION_LIMITS_DEG[i]
            deg = math.degrees(nearest)
            if deg < lo - 0.1 or deg > hi + 0.1:
                self.status_var.set(f"IK 결과가 J{i+1} limit 초과: {deg:.1f}°")
                return
            target.append(nearest)

        axis_name = "XYZ"[axis]
        step_label = (
            f"TCP {self.tcp_frame_var.get()} "
            f"{axis_name}{'+' if direction > 0 else '-'} {float(self.tcp_step_var.get()):g}mm"
        )
        self._send_joint_target(
            target,
            float(self.tcp_duration_var.get()),
            step_label,
            max_speed_deg_s=15.0,
        )

    def _move_home_zero(self):
        if not messagebox.askyesno("Home Zero 이동",
                                   "모든 Joint를 [0,0,0,0,0,0]도로 이동할까요?", parent=self.win):
            return
        self.launcher.launch(COMMAND_BY_LABEL["Home Zero"])
        self.status_var.set("Home Zero 터미널 실행됨")

    @staticmethod
    def _jtol(name, position):
        t = JointTolerance(); t.name = name; t.position = float(position)
        t.velocity = 0.0; t.acceleration = 0.0; return t

    def _on_close(self):
        self._drop_deg_trace()
        self.win.destroy()


# ─────────────────────────────────────────────────────────────
#  메인 대시보드
# ─────────────────────────────────────────────────────────────

class LauncherGui:
    def __init__(self, root, node):
        self.root = root
        self.node = node
        # 실행자를 한 번만 만들어 재사용한다. rclpy.spin_once(node)는 호출할 때마다
        # SingleThreadedExecutor를 새로 만들고 노드를 넣었다 빼는데, 50ms마다 그러면 낭비다.
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.root.title("로봇 시스템 대시보드")
        self.root.geometry("1280x800")
        self.root.minsize(1240, 720)
        self.root.configure(bg=BG_DARK)

        self.status_var = tk.StringVar(value="준비됨")
        self._started_at = time.time()            # 첫 단계 자동 열기는 런처를 켠 직후 한 번만
        self._ros2c_started = (0.0, None)         # (조회 시각, ros2_control_node 기동 epoch)
        self._teach_cache = (None, None, None)    # (경로, mtime, 교시 epoch)
        self._btn_meta = {}                       # 버튼 이름 -> (big, 바탕색): 대표 버튼 칠하기용
        self.robot_ready_var = tk.StringVar(value="--")
        self.moveit_ready_var = tk.StringVar(value="--")
        self.logging_ready_var = tk.StringVar(value="--")
        self.extruder_ready_var = tk.StringVar(value="--")
        self.extruder_last_var = tk.StringVar(value="Extruder: 대기중")
        self.joint_vars = [tk.StringVar(value=f"J{i}: --") for i in range(1, 7)]
        # 홀센서는 2026-07-15에 물리적으로 제거됐다 — 자리를 실전류로 바꾼다.
        # "명령은 갔는데 모터가 도는가"를 볼 수 있는 유일한 값이다.
        self.cur_vars = [tk.StringVar(value=f"I{i}: --") for i in range(1, 7)]
        self.last_joint_var = tk.StringVar(value="Joint 상태: 대기중")
        self.last_cur_var = tk.StringVar(value="전류: 대기중")
        self.tcp_status_var = tk.StringVar(value="TCP: 대기중")
        self.tcp_base_vars = [tk.StringVar(value="--") for _axis in ("X", "Y", "Z")]
        self.tcp_bed_vars = [tk.StringVar(value="--") for _axis in ("X", "Y", "Z")]
        self.tcp_age_var = tk.StringVar(value="Joint age: --")
        self.cur_labels = []
        self.buttons = {}
        self.stop_buttons = {}
        self.status_indicators = {}
        self.status_value_labels = {}
        self.current_joint_positions = [0.0] * 6
        self.have_joint_state = False
        self.last_joint_state_time = 0.0
        self._tcp_fk_pending = False
        self._bed_frame_cache = None
        self._bed_frame_mtime = None
        self._tcp_bed_xyz = None
        self._arm_bed_pts = None
        self.show_arm_var = tk.BooleanVar(value=False)
        self._jog_window = None
        self._teach2p_window = None
        self._excalib_window = None
        # /extruder/status 를 추가로 보고 싶은 창들이 등록한다 (압출 캘리브레이션의
        # MOVE DONE 대기). 창이 여러 개여도 구독은 하나로 유지된다.
        self.extruder_status_listeners = []
        # 실행 판정용 프로세스 스냅샷 (ps 한 번을 여러 판정이 나눠 쓴다)
        self._procs_cache = None
        self._procs_cache_at = 0.0
        self._ghosts_shown = set()
        # Robot Launch 시 CAN CSV 로깅 자동 시작 여부 (기본 OFF — 로그가 수 GB로 커짐)
        self.can_logging_var = tk.BooleanVar(value=False)

        self.cancel_client = self.node.create_client(
            CancelGoal, "/my_robot_arm_controller/follow_joint_trajectory/_action/cancel_goal")
        self.fk_client = self.node.create_client(GetPositionFK, "/compute_fk")
        self.ik_client = self.node.create_client(GetPositionIK, "/compute_ik")
        self.trajectory_client = ActionClient(
            self.node, FollowJointTrajectory, "/my_robot_arm_controller/follow_joint_trajectory")
        self.joint_sub = self.node.create_subscription(
            JointState, "/joint_states", self.joint_state_callback, 10)
        self.motor_current_sub = self.node.create_subscription(
            Float32MultiArray, "/motor_currents", self.motor_current_callback, 10)
        self.extruder_command_pub = self.node.create_publisher(String, EXTRUDER_COMMAND_TOPIC, 10)
        self.extruder_status_sub = self.node.create_subscription(
            String, EXTRUDER_STATUS_TOPIC, self.extruder_status_callback, 10)
        # CAN 링크 워치독 상태 (/robot_health, 하드웨어 인터페이스가 1Hz 발행)
        # Bed Free: ON/OFF 둘 다 런처가 오래 사는 퍼블리셔로 직접 보낸다. OFF 는 홀드 점을 먼저 맞춘다.
        # 궤적이 도는 중인지는 JTC 상태(reference 가 변하는지)로 본다 — 그때 홀드 goal 을 보내면
        # 돌던 궤적을 끊으므로 OFF 만 보낸다. (토픽 값을 기억하는 방식은 1회 발행을 놓쳐서 틀렸다.)
        self.bed_free_pub = self.node.create_publisher(Bool, "/bed_teach/free_drive", 10)
        self.jtc_state_sub = self.node.create_subscription(
            JointTrajectoryControllerState, JTC_STATE_TOPIC, self._on_jtc_state, 10)
        self._jtc_ref = None
        self._jtc_ref_moved_t = -1e9
        self._bedfree_token = 0
        self._bedfree_state = None       # None | "sent" | "accepted"
        self._bedfree_goal_pos = None
        self._bedfree_retries = 0
        self._uptime_cache = (0.0, None, "", "known")  # (조회 시각, 시간, 근거, 확실도)
        self.health_sub = self.node.create_subscription(
            String, "/robot_health", self.robot_health_callback, 10)
        # 2점 베드 교시에서 TCP 좌표를 읽는 용도. TF라 MoveIt이 없어도 된다
        # (기존 TCP 표시는 MoveIt FK 서비스를 쓴다).
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.node)
        self.last_health = None
        self.last_health_time = 0.0

        _setup_ttk_styles(root)

        # ── 라벤더 대시보드 (2026-10-16) ──
        # 왼쪽 = 할 일 (상태 카드 -> 단계 띠 -> 고른 단계의 버튼), 오른쪽 = 지금 상황 (실시간 값, 노즐 위치).
        # 버튼은 전부 처음에 만든다 (refresh_state 가 self.buttons[...] 를 바로 만진다). 단계는 보이기만 바꾼다.
        _gradient_strip(root)
        main = tk.Frame(root, bg=BG_DARK, padx=26, pady=12)
        main.pack(fill="both", expand=True)

        # ═══ 헤더: 제목 + 한 줄 요약 / 툭툭 조그 + 전체 정지 ═══
        hdr = tk.Frame(main, bg=BG_DARK)
        hdr.pack(fill="x")
        left = tk.Frame(hdr, bg=BG_DARK)
        left.pack(side="left", fill="x", expand=True)
        tk.Label(left, text="로봇 시스템 대시보드", font=FB(21),
                 fg=TEXT, bg=BG_DARK).pack(anchor="w")
        summary = tk.Frame(left, bg=BG_DARK)
        summary.pack(anchor="w", pady=(3, 0))
        # ⚠️ 어느 베드가 활성인지 항상 보여준다. 안 보이면 펠티어 좌표로 경사 베드에
        #    그리는 사고가 난다 (노즐이 판을 친다).
        self.bed_var = tk.StringVar(value="베드: --")
        self.bed_label_w = tk.Label(summary, textvariable=self.bed_var,
                                    fg=TEXT_DIM, bg=BG_DARK, font=FM(11))
        self.bed_label_w.pack(side="left")
        self.summary_var = tk.StringVar(value="")
        tk.Label(summary, textvariable=self.summary_var, fg=TEXT_DIM, bg=BG_DARK,
                 font=F(11)).pack(side="left", padx=(10, 0))

        right = tk.Frame(hdr, bg=BG_DARK)
        right.pack(side="right")
        self._camera_btn = _btn(right, "관제 카메라", self.open_camera, font=FB(12), padx=18, pady=9)
        self._camera_btn.pack(side="left", padx=(0, 12))
        Tooltip(self._camera_btn, "관제 카메라의 실시간 화면과 [깊이로 재기](높이 지도) 를 브라우저로 엽니다. "
                                  "로봇이 꺼져 있어도 되고, 로봇을 움직이지 않습니다.\n"
                                  "인쇄를 시작하면 사진과 빨리 감기 영상을 자동으로 찍어 그 인쇄의 기록 폴더에 "
                                  "넣습니다 (그 페이지에서 끌 수 있습니다).")
        jog_item = COMMAND_BY_LABEL["Joint Jog"]
        self._jog_quick = _btn(right, "툭툭 조그", lambda it=jog_item: self.launch(it),
                               bg=LAVENDER_100, fg=PURPLE_800, hover_bg=LAVENDER_200,
                               hover_fg=PURPLE_800, font=FB(12), padx=18, pady=9)
        self._jog_quick.configure(highlightthickness=0)
        self._jog_quick.pack(side="left", padx=(0, 12))
        Tooltip(self._jog_quick, jog_item["description"])
        stop_all = tk.Button(right, text="■  전체 정지", command=self.emergency_stop,
                             bg=RED, fg=WHITE, activebackground=RED_DARK,
                             activeforeground=WHITE, font=FB(15),
                             bd=0, relief="flat", padx=24, pady=10, cursor="hand2",
                             highlightthickness=0)
        stop_all.pack(side="left")
        _hover_bind(stop_all, RED, WHITE, RED_DARK, WHITE)

        # ═══ CAN 헬스 경보 배너 (평소 숨김) ═══
        self.health_banner = tk.Frame(main, bg=RED)
        self.health_banner_var = tk.StringVar(value="")
        self.health_banner_label = tk.Label(
            self.health_banner, textvariable=self.health_banner_var,
            fg=WHITE, bg=RED, font=FB(12), pady=8, wraplength=1180, justify="left", anchor="w")
        self.health_banner_label.pack(fill="x", padx=14)
        self.health_banner_label.bind(
            "<Configure>", lambda e: self.health_banner_label.configure(wraplength=max(300, e.width - 8)))
        self._health_banner_visible = False

        body = tk.Frame(main, bg=BG_DARK)
        body.pack(fill="both", expand=True, pady=(12, 0))
        self._body_frame = body
        # 오른쪽 칸을 먼저 pack 한다. 왼쪽(expand)을 먼저 넣으면 단계 띠의 요청 폭이 커서 오른쪽이 밀려난다.
        right_col = tk.Frame(body, bg=BG_DARK, width=360)
        right_col.pack(side="right", fill="y", padx=(18, 0))
        right_col.pack_propagate(False)
        left_col = tk.Frame(body, bg=BG_DARK)
        left_col.pack(side="left", fill="both", expand=True)

        # ═══ 상태 카드 (켜짐 = 초록, 꺼짐 = 회색: 꺼진 건 문제가 아니다) ═══
        cards = tk.Frame(left_col, bg=BG_DARK)
        cards.pack(fill="x")
        for c in range(4):
            cards.columnconfigure(c, weight=1, uniform="st")
        self._add_status_card(cards, 0, "Robot", "로봇")
        self._add_status_card(cards, 1, "MoveIt", "MoveIt")
        self._add_status_card(cards, 2, "Extruder", "압출기")
        self._add_status_card(cards, 3, "Logging", "Logging 창")   # 기록 여부가 아니라 창이 떠 있는지

        # ═══ 단계 띠 ═══
        self._current_step = None
        self._recommended = "bringup"
        self._step_auto = True          # 첫 갱신 때 한 번은 '다음 단계'로 저절로 연다
        self._prev_ok = (None, None)
        self._add_step_band(left_col)

        # ═══ 고른 단계의 버튼 카드 (넘치면 스크롤) ═══
        holder = tk.Frame(left_col, bg=BG_DARK)
        holder.pack(fill="both", expand=True, pady=(12, 0))
        canvas = tk.Canvas(holder, bg=BG_DARK, highlightthickness=0, bd=0)
        self._steps_canvas = canvas
        vsb = ttk.Scrollbar(holder, orient="vertical", command=canvas.yview)
        bf = tk.Frame(canvas, bg=BG_DARK)
        bf.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
        bw = canvas.create_window((0, 0), window=bf, anchor="nw")
        canvas.configure(yscrollcommand=vsb.set)
        canvas.bind("<Configure>", lambda e: canvas.itemconfigure(bw, width=e.width))
        # 휠 스크롤. <MouseWheel>은 Windows/macOS 전용이고 X11은 Button-4/5로 온다 —
        # 그래서 리눅스에서 휠이 아예 안 먹었다 (2026-08-06).
        # bind_all로 받되, 포인터가 이 캔버스 안(자식 버튼 포함)일 때만 처리한다.
        # 안 그러면 다른 창(조그·교시)의 휠까지 여기로 끌어온다.
        def _wheel(event):
            w = event.widget
            for _ in range(40):          # 위젯 계층을 타고 올라가며 확인
                if w is canvas:
                    break
                w = getattr(w, "master", None)
                if w is None:
                    return
            else:
                return
            lo, hi = canvas.yview()
            if lo <= 0.0 and hi >= 1.0:
                return                   # 다 보이면 스크롤할 게 없다 (위로 굴리면 빈 칸이 생겼다)
            if event.num == 4:
                step = -1
            elif event.num == 5:
                step = 1
            else:
                step = -1 if event.delta > 0 else 1
            canvas.yview_scroll(step, "units")

        canvas.bind_all("<MouseWheel>", _wheel)   # Windows / macOS
        canvas.bind_all("<Button-4>", _wheel)     # X11 위로
        canvas.bind_all("<Button-5>", _wheel)     # X11 아래로
        canvas.pack(side="left", fill="both", expand=True)
        vsb.pack(side="right", fill="y")

        self._step_cards = {}
        for step in DASH_STEPS:
            self._step_cards[step["key"]] = self._build_step_card(bf, step)
        self._select_step("bringup", user=False)

        # ═══ 오른쪽: 실시간 값 + 노즐 위치 ═══
        self._add_monitor_panel(right_col)
        self._add_tcp_live_panel(right_col)

        # ═══ 아래: 상태글 한 줄(전체 폭) + CAN 로깅·종료 버튼 줄 (종료는 자주 안 쓰고 되돌리기 어려워 구석에) ═══
        # 상태글이 버튼과 한 줄을 나누면 긴 안전 안내(Bed Free OFF 되돌아감 경고 등)가 잘렸다 (리뷰 10-16).
        bar = tk.Frame(main, bg=BG_DARK)
        bar.pack(fill="x", pady=(8, 0))
        _btn(bar, "상태 새로고침", self.refresh_state, font=F(9)).pack(side="left")
        tk.Label(bar, textvariable=self.status_var, fg=TEXT, bg=BG_DARK,
                 font=F(10), anchor="w").pack(side="left", fill="x", expand=True, padx=(12, 0))
        bar2 = tk.Frame(main, bg=BG_DARK)
        bar2.pack(fill="x", pady=(6, 0))
        can_log_chk = tk.Checkbutton(
            bar2, text="CAN 로깅 (Robot Launch 시작 시)", variable=self.can_logging_var,
            fg=TEXT_DIM, bg=BG_DARK, activebackground=BG_DARK, activeforeground=TEXT,
            selectcolor=WHITE, font=F(9), bd=0, highlightthickness=0,
            cursor="hand2", anchor="w",
            command=lambda: self.status_var.set(
                "CAN 로깅 " + ("ON: 다음 Robot Launch부터 기록" if self.can_logging_var.get()
                              else "OFF: 다음 Robot Launch는 기록 안 함")))
        can_log_chk.pack(side="left")
        for text, cmd, fg in (("런처 종료", self.close_launcher, TEXT_DIM),
                              ("ROS 전체 종료", self.stop_ros_processes, AMBER_TEXT),
                              ("MoveIt 종료", self.stop_moveit_launch, AMBER_TEXT),
                              ("Robot 종료", self.stop_robot_launch, AMBER_TEXT)):
            _btn(bar2, text, cmd, fg=fg, hover_fg=fg, font=F(9)).pack(side="right", padx=(6, 0))

        self.refresh_state()
        self.update_tcp_live()
        self.spin_ros()
        self._update_health_banner()

    # ── 상태 카드 (둥근 카드: 점 + 이름 + 켜짐/꺼짐) ──

    def _add_status_card(self, parent, col, key, title):
        card = RoundedCard(parent, fill=CARD_FILL, radius=16, pad=14, bg=BG_DARK)
        card.grid(row=0, column=col, sticky="nsew",
                  padx=(0 if col == 0 else 6, 0 if col == 3 else 6))
        b = card.body
        top = tk.Frame(b, bg=CARD_FILL)
        top.pack(fill="x")
        dot = tk.Label(top, text="●", fg=OFF_DOT, bg=CARD_FILL, font=F(10))
        dot.pack(side="left")
        tk.Label(top, text=title, fg=TEXT_DIM, bg=CARD_FILL, font=FM(10)).pack(side="left", padx=(6, 0))
        vl = tk.Label(b, text="--", fg=OFF_TEXT, bg=CARD_FILL, font=FB(18), anchor="w")
        vl.pack(anchor="w", pady=(2, 0))
        self.status_indicators[key] = dot
        self.status_value_labels[key] = vl

    KPI_WORDS = {"Logging": ("열림", "닫힘")}

    def _set_kpi(self, key, ok):
        on_word, off_word = self.KPI_WORDS.get(key, ("켜짐", "꺼짐"))
        self.status_indicators[key].configure(fg=GREEN if ok else OFF_DOT)
        self.status_value_labels[key].configure(text=on_word if ok else off_word,
                                                fg=GREEN_TEXT if ok else OFF_TEXT)

    # ── 단계 띠 (디자인 시스템의 Pipeline Band: 같은 크기 상자, 얇은 화살표, 고른 것만 강조) ──

    def _add_step_band(self, parent):
        band = tk.Frame(parent, bg=LAVENDER_50, padx=10, pady=10)
        band.pack(fill="x", pady=(14, 0))
        self._band_boxes = {}
        self._band_state_vars = {}
        col = 0
        seq = [st for st in DASH_STEPS if not st.get("aside")]
        for i, step in enumerate(seq):
            if i:
                tk.Label(band, text="→", fg=GRAY_500, bg=LAVENDER_50, font=F(12)).grid(
                    row=0, column=col, padx=3)
                col += 1
            band.columnconfigure(col, weight=1, uniform="band")
            self._make_band_box(band, step, i + 1).grid(row=0, column=col, sticky="nsew")
            col += 1
        for step in DASH_STEPS:
            if step.get("aside"):
                tk.Frame(band, bg=LAVENDER_300, width=1).grid(row=0, column=col, sticky="ns", padx=10)
                col += 1
                band.columnconfigure(col, weight=1, uniform="band")
                self._make_band_box(band, step, None).grid(row=0, column=col, sticky="nsew")
                col += 1

    def _make_band_box(self, band, step, number):
        box = tk.Frame(band, bg=WHITE, padx=10, pady=7, cursor="hand2",
                       highlightthickness=1, highlightbackground=LAVENDER_100)
        title = (f"{number}  " if number else "") + step["title"]
        t = tk.Label(box, text=title, fg=TEXT, bg=WHITE, font=FB(11), anchor="w", cursor="hand2")
        t.pack(anchor="w", fill="x")
        var = tk.StringVar(value=DASH_STEP_HINTS.get(step["key"], ""))
        st = tk.Label(box, textvariable=var, fg=TEXT_DIM, bg=WHITE, font=F(9), anchor="w",
                      cursor="hand2")
        st.pack(anchor="w", fill="x")
        box.on_click = lambda k=step["key"]: self._select_step(k)   # 시험이 직접 부른다
        for w in (box, t, st):
            w.bind("<Button-1>", lambda e, cb=box.on_click: cb())
        self._band_boxes[step["key"]] = (box, t, st)
        self._band_state_vars[step["key"]] = var
        return box

    def _paint_band(self):
        rec_words = getattr(self, "_band_texts", {})
        for key, (box, t, st) in self._band_boxes.items():
            sel = key == self._current_step
            rec = key == self._recommended
            bg = LAVENDER_200 if sel else WHITE
            box.configure(bg=bg, highlightthickness=1, highlightbackground=LAVENDER_100)
            t.configure(bg=bg, fg=PURPLE_800 if sel else TEXT)
            text, color = rec_words.get(key, (DASH_STEP_HINTS.get(key, ""), TEXT_DIM))
            if rec:
                text, color = ("다음 · " + text) if text else "다음", PURPLE_800
            elif sel and color == GREEN_TEXT:
                color = TEXT_DIM          # 연보라 위 초록 작은 글자는 안 읽힌다
            self._band_state_vars[key].set(text)
            st.configure(bg=bg, fg=color, font=FM(9) if rec else F(9))

    def _select_step(self, key, user=True):
        if key not in self._step_cards:
            return
        if user:
            self._step_auto = False
        if key != self._current_step:
            if self._current_step is not None:
                self._step_cards[self._current_step].pack_forget()
            self._step_cards[key].pack(fill="x", padx=(0, 4), pady=(0, 8))
            self._current_step = key
            try:
                self._steps_canvas.yview_moveto(0.0)
            except Exception:
                pass
        self._paint_band()

    def _update_band(self, robot_ok, moveit_ok, ext_ok, log_ok, hw="ready", teach_stale=True):
        bed = self.bed_var.get().replace("베드: ", "")
        bring = {"off": ("꺼짐", TEXT_DIM), "waiting": ("스토퍼 확인 대기", AMBER_TEXT),
                 "stale": ("관절 상태 없음", RED_TEXT), "ready": ("켜짐", GREEN_TEXT),
                 "unknown": ("확인 중", TEXT_DIM)}.get(hw, ("--", TEXT_DIM))
        self._band_texts = {
            "bringup": bring,
            "moveit": ("켜짐", GREEN_TEXT) if moveit_ok else ("꺼짐", TEXT_DIM),
            "teach": ((bed if bed and bed != "--" else "")
                      + (" · 다시 필요" if robot_ok and teach_stale else ""), TEXT_DIM),
            "run": (DASH_STEP_HINTS["run"], TEXT_DIM),
            "extrude": ("압출기 켜짐", GREEN_TEXT) if ext_ok else ("압출기 꺼짐", TEXT_DIM),
            "tools": (DASH_STEP_HINTS["tools"], TEXT_DIM),
        }
        self._recommended = recommended_step(robot_ok, moveit_ok, hw, teach_stale)
        if self._step_auto:
            # 런처를 막 켰을 때만 지금 할 단계를 연다 (창이 보이기 전). 그 뒤로는 절대 저절로 안 바꾼다:
            # 누르려던 자리에 다른 단계의 버튼(예: 확인 없는 Bed Free ON)이 오는 사고가 난다 (리뷰 10-16).
            self._step_auto = False
            if time.time() - self._started_at < 1.5:
                self._select_step(self._recommended, user=False)
        self._paint_band()

    def _robot_started_epoch(self):
        """ros2_control_node 기동 시각 (10초 캐시). /proc 을 훑으므로 매 틱 하지 않는다."""
        checked, val = self._ros2c_started
        now = time.time()
        if now - checked > 10.0:
            val = ros2_control_started_epoch()
            self._ros2c_started = (now, val)
        return val

    def _hw_state(self, robot_ok):
        """'off' | 'waiting' | 'stale' | 'ready' | 'unknown'.

        Robot Launch 프로세스가 떠도 하드웨어는 J2/J4 스토퍼 확인을 최대 90초 기다린다 (그동안 joint_states 없음).
        프로세스만 보고 '켜짐'이라 하면 [Confirm] 을 놓친다.
        """
        if not robot_ok:
            return "off"
        if self.joint_state_ready():
            return "ready"
        started = self._robot_started_epoch()
        age = None if started is None else time.time() - started
        if not self.have_joint_state and time.time() - self._started_at < 4.0:
            # 런처를 막 켰다: 아직 joint_states 를 못 받았을 뿐일 수 있다
            return "waiting" if (age is not None and age < STOPPER_WAIT_SEC) else "unknown"
        if age is not None and age < STOPPER_WAIT_SEC:
            return "waiting"
        return "stale"

    def _teach_stale(self):
        """활성 베드 교시가 지금 Robot Launch 보다 오래됐나. 모르면 True (다시 하라는 쪽).

        Robot Launch 는 J1/J3/J5/J6 영점을 켜는 순간 자세로 다시 잡으므로 그 전 교시는 좌표계가 다르다
        (cubemars teach_approach_pose.warn_if_teach_stale 와 같은 기준: bed.calibration.updated_at).
        """
        started = self._robot_started_epoch()
        if started is None:
            return True
        path = active_bed_config_path()
        try:
            mtime = os.path.getmtime(path)
        except OSError:
            return True
        cpath, cmtime, stamp = self._teach_cache
        if cpath != path or cmtime != mtime:
            stamp = None
            mod = bed_config_io_module()
            try:
                cfg = mod.load_config(path) if mod else None
                raw = (((cfg or {}).get("bed") or {}).get("calibration") or {}).get("updated_at")
                if raw:
                    from datetime import datetime
                    stamp = datetime.fromisoformat(str(raw)).timestamp()
            except Exception:
                stamp = None
            self._teach_cache = (path, mtime, stamp)
        return stamp is None or stamp < started

    def _set_primary(self, label, on):
        """대표 버튼을 보라(지금 누를 차례)나 보통 버튼으로 칠한다."""
        b = self.buttons.get(label)
        if not isinstance(b, _StyledButton):
            return
        big, bg = self._btn_meta.get(label, (False, BG_DARK))
        on_card = bg != BG_DARK
        if on:
            b.set_colors((PRIMARY_BG, WHITE), (PRIMARY_HOVER, WHITE), (LAVENDER_100, "#8E7BAE"))
            b.configure(highlightthickness=0, font=FB(12) if big else FB(10))
        else:
            b.set_colors((WHITE if on_card else BTN_BG, TEXT), (BTN_HOVER, PURPLE_800),
                         (bg if on_card else BTN_DIS_BG, BTN_DIS_FG))
            b.configure(highlightthickness=1, font=FM(11) if big else F(10))

    def _summary_text(self, robot_ok):
        if not robot_ok:
            return "·   로봇 꺼짐"
        parts = []
        try:
            hours = self.robot_uptime_hours()
        except Exception:
            hours = None
        if hours is not None:
            parts.append(f"모터 전원 {int(hours)}시간")
        h = self.last_health
        age = time.time() - self.last_health_time if self.last_health_time else None
        if h is None or age is None or age > 5.0:
            parts.append("CAN 상태 기다리는 중")
        elif any(h.get("lost", [])) or any(h.get("frozen", [])):
            parts.append("CAN 이상")
        else:
            parts.append("CAN 정상")
        return "·   " + "   ·   ".join(parts)

    # ── 단계 카드 ──

    def _build_step_card(self, parent, step):
        card = RoundedCard(parent, fill=CARD_FILL, radius=18, pad=20, bg=BG_DARK)
        b = card.body
        seq = [st for st in DASH_STEPS if not st.get("aside")]
        head = tk.Frame(b, bg=CARD_FILL)
        head.pack(anchor="w")
        if step in seq:      # 번호는 보라 (디자인 시스템의 섹션 번호), 이름은 검정
            tk.Label(head, text=str(seq.index(step) + 1), fg=PURPLE_600, bg=CARD_FILL,
                     font=FB(16)).pack(side="left", padx=(0, 10))
        tk.Label(head, text=step["title"], fg=TEXT, bg=CARD_FILL, font=FB(16)).pack(side="left")
        desc = tk.Label(b, text=step["desc"], fg=TEXT_DIM, bg=CARD_FILL, font=F(10), anchor="w",
                        justify="left", wraplength=780)
        desc.pack(anchor="w", fill="x", pady=(4, 12))
        b.bind("<Configure>", lambda e, d=desc: d.configure(wraplength=max(300, e.width - 8)), add="+")
        self._add_button_grid(b, step["main"], big=True, bg=CARD_FILL)
        if step.get("more"):
            tk.Label(b, text="그 밖", fg=TEXT_DIM, bg=CARD_FILL, font=FM(10)).pack(
                anchor="w", pady=(16, 2))
            self._add_button_grid(b, step["more"], bg=CARD_FILL)
        sub = step.get("sub")
        if sub:
            box = tk.Frame(b, bg=LAVENDER_50, padx=14, pady=12)
            box.pack(fill="x", pady=(18, 0))
            tk.Label(box, text=sub["title"], fg=PURPLE_800, bg=LAVENDER_50, font=FB(12)).pack(anchor="w")
            if sub.get("desc"):
                sd = tk.Label(box, text=sub["desc"], fg=TEXT_DIM, bg=LAVENDER_50, font=F(9),
                              anchor="w", justify="left", wraplength=760)
                sd.pack(anchor="w", fill="x", pady=(2, 8))
                box.bind("<Configure>", lambda e, d=sd: d.configure(wraplength=max(300, e.width - 30)),
                         add="+")
            self._add_button_grid(box, sub["items"], bg=LAVENDER_50)
        return card

    # ── 실시간 모니터링 (오른쪽 위 카드) ──

    def _add_monitor_panel(self, parent):
        fill = GRAY_050
        card = RoundedCard(parent, fill=fill, radius=16, pad=14, bg=BG_DARK)
        card.pack(fill="x")
        b = card.body
        head = tk.Frame(b, bg=fill)
        head.pack(fill="x")
        tk.Label(head, text="실시간", fg=TEXT, bg=fill, font=FB(12)).pack(side="left")
        tk.Label(head, textvariable=self.last_joint_var, fg=TEXT_DIM, bg=fill,
                 font=F(8)).pack(side="right")

        grid = tk.Frame(b, bg=fill)
        grid.pack(fill="x", pady=(8, 0))
        grid.columnconfigure(0, weight=1)
        grid.columnconfigure(1, weight=1)
        tk.Label(grid, text="관절 각도 (°)", fg=TEXT_DIM, bg=fill, font=FM(9)).grid(
            row=0, column=0, sticky="w")
        tk.Label(grid, text="모터 전류", fg=TEXT_DIM, bg=fill, font=FM(9)).grid(
            row=0, column=1, sticky="e")
        for i in range(6):
            tk.Label(grid, textvariable=self.joint_vars[i], fg=MINT, bg=fill,
                     font=(MONO, 11), anchor="w").grid(row=i + 1, column=0, sticky="w")
            lb = tk.Label(grid, textvariable=self.cur_vars[i], fg=TEXT_DIM, bg=fill,
                          font=(MONO, 11), anchor="e")
            lb.grid(row=i + 1, column=1, sticky="e")
            self.cur_labels.append(lb)
        tk.Label(b, textvariable=self.last_cur_var, fg=TEXT_DIM, bg=fill,
                 font=F(8)).pack(anchor="e")

        tk.Frame(b, bg=GRAY_300, height=1).pack(fill="x", pady=(8, 8))
        tk.Label(b, textvariable=self.extruder_last_var, fg=TEXT_DIM, bg=fill, font=F(9),
                 anchor="w", justify="left", wraplength=320).pack(fill="x")
        row = tk.Frame(b, bg=fill)
        row.pack(fill="x", pady=(6, 0))
        _btn(row, "압출기 상태 조회", self.request_extruder_status, font=F(9), bg=WHITE).pack(side="left")
        _stop_btn(row, "압출 전체 정지", self.stop_all_extruder).pack(side="left", padx=(6, 0))

    def _add_tcp_live_panel(self, parent):
        fill = GRAY_050
        card = RoundedCard(parent, fill=fill, radius=16, pad=14, bg=BG_DARK)
        card.pack(fill="both", expand=True, pady=(12, 0))
        b = card.body
        head = tk.Frame(b, bg=fill)
        head.pack(side="top", fill="x")
        tk.Label(head, text="노즐 위치", fg=TEXT, bg=fill, font=FB(12)).pack(side="left")
        tk.Label(head, textvariable=self.tcp_age_var, fg=TEXT_DIM, bg=fill,
                 font=F(8)).pack(side="right")
        tk.Label(b, textvariable=self.tcp_status_var, fg=TEXT_DIM, bg=fill,
                 font=F(9), anchor="w").pack(side="top", fill="x", pady=(2, 6))

        # 아래쪽부터: 버튼 줄 -> 좌표 표 -> 팔 보기. 공간이 모자라면 마지막에 넣는 베드 그림이 줄어든다
        # (위에서부터 깔면 배너가 뜰 때 좌표 줄이 통째로 사라졌다, 리뷰 10-16).
        actions = tk.Frame(b, bg=fill)
        actions.pack(side="bottom", fill="x", pady=(8, 0))
        _btn(actions, "TCP 갱신", self.update_tcp_live, font=F(9), bg=WHITE).pack(side="left")
        _btn(actions, "Bed축 다시읽기", self.reload_bed_frame,
             font=F(9), bg=WHITE).pack(side="left", padx=(6, 0))

        # 값은 숫자만(축·단위는 머리글). 한 줄에 X/Y/Z 를 넣으면서 축 이름·단위까지 넣었더니
        # 칸이 모자라 Z 의 부호와 앞자리가 잘렸다 (-12.25 가 2.25 로 보임, 리뷰 10-16).
        xyz = tk.Frame(b, bg=fill)
        xyz.pack(side="bottom", fill="x")
        self._tcp_xyz_frame = xyz
        xyz.columnconfigure(0, minsize=46)
        for c in (1, 2, 3):
            xyz.columnconfigure(c, weight=1, uniform="xyz")
        for c, axis in enumerate(("X", "Y", "Z"), start=1):
            tk.Label(xyz, text=axis, fg=TEXT_DIM, bg=fill, font=FM(9), anchor="e").grid(
                row=0, column=c, sticky="e")
        tk.Label(xyz, text="mm", fg=TEXT_DIM, bg=fill, font=F(8), anchor="w").grid(
            row=0, column=0, sticky="w")
        for r, (name, vars_) in enumerate((("base", self.tcp_base_vars), ("베드", self.tcp_bed_vars)),
                                          start=1):
            tk.Label(xyz, text=name, fg=MINT, bg=fill, font=FM(10), anchor="w").grid(
                row=r, column=0, sticky="w")
            for c, var in enumerate(vars_, start=1):
                tk.Label(xyz, textvariable=var, fg=TEXT, bg=fill, font=(MONO, 11, "bold"),
                         anchor="e", width=8).grid(row=r, column=c, sticky="e")

        self._add_bed_view(b)

    # ── 베드 아이소메트릭 뷰 ──
    # RViz를 안 띄우기로 했으므로(2026-08-06) 베드가 어디 있고 노즐이 그 위
    # 어디에 떠 있는지를 볼 방법이 숫자밖에 없었다. 진짜 3D 엔진은 필요 없다 —
    # 사각형 네 점과 TCP 한 점을 아이소메트릭으로 투영하면 된다.

    BED_VIEW_W = 300
    BED_VIEW_H = 160
    _ISO_COS = math.cos(math.radians(30.0))
    _ISO_SIN = math.sin(math.radians(30.0))

    def _add_bed_view(self, parent):
        # 팔은 218x358mm, 베드는 70x109mm다. 같이 그리면 베드가 화면의 30%로
        # 줄어들어 mm 단위로 보기 어렵다 — 그래서 기본은 꺼둔다.
        # 팔 보기 줄을 먼저(아래에) 깔고 그림을 마지막에 넣는다: 공간이 모자라면 그림이 줄어든다.
        pbg = parent.cget("bg")
        row = tk.Frame(parent, bg=pbg)
        row.pack(side="bottom", fill="x", pady=(0, 6))
        cb = tk.Checkbutton(row, text="로봇 팔 같이 보기", variable=self.show_arm_var,
                            command=self._redraw_bed_view,
                            fg=TEXT_DIM, bg=pbg, selectcolor=WHITE,
                            activebackground=pbg, activeforeground=MINT,
                            font=F(9), bd=0, highlightthickness=0)
        cb.pack(side="left")
        self.bed_canvas = tk.Canvas(parent, width=self.BED_VIEW_W, height=self.BED_VIEW_H,
                                    bg=WHITE, highlightthickness=1,
                                    highlightbackground=GRAY_300, bd=0)
        self.bed_canvas.pack(side="top", fill="both", expand=True, pady=(0, 6))
        self.bed_canvas.bind("<Configure>", lambda e: self._redraw_bed_view())
        self._redraw_bed_view()

    def _iso(self, u, v, n, scale, cx, cy):
        """베드 좌표(m) -> 캔버스 픽셀. n은 위로 올라간다."""
        return (cx + (u - v) * self._ISO_COS * scale,
                cy + (u + v) * self._ISO_SIN * scale - n * scale)

    def _redraw_bed_view(self):
        c = getattr(self, "bed_canvas", None)
        if c is None:
            return
        c.delete("all")
        w = c.winfo_width() or self.BED_VIEW_W
        h = c.winfo_height() or self.BED_VIEW_H

        frame = self._load_bed_frame()
        if not frame:
            c.create_text(w / 2, h / 2, text="베드 교시 없음", fill=TEXT_DIM,
                          font=F(10))
            return

        bw, bh = frame["width"], frame["height"]
        corners = [(0.0, 0.0), (bw, 0.0), (bw, bh), (0.0, bh)]
        bed_xyz = getattr(self, "_tcp_bed_xyz", None)

        # 배율·중심은 "실제로 그릴 점들"의 경계상자로 잡는다. 폭·높이로 어림하면
        # 모서리가 캔버스 밖으로 잘린다 (2026-08-07에 실제로 잘렸다).
        # TCP가 판 밖에 있어도 보여야 하므로 그 점까지 포함시킨다.
        # getattr로 읽는다 — _add_bed_view가 UI 구성 중에 이 함수를 부르므로
        # 속성이 아직 없을 수 있다 (있어야 정상이지만, 순서에 기대지 않는다).
        show_arm = getattr(self, "show_arm_var", None)
        arm = getattr(self, "_arm_bed_pts", None) if (show_arm and show_arm.get()) else None
        raw = [self._iso(u, v, 0.0, 1.0, 0.0, 0.0) for u, v in corners]
        if arm:
            raw += [self._iso(a[0], a[1], a[2], 1.0, 0.0, 0.0) for a in arm]
        if bed_xyz:
            raw.append(self._iso(bed_xyz[0], bed_xyz[1], bed_xyz[2], 1.0, 0.0, 0.0))
            raw.append(self._iso(bed_xyz[0], bed_xyz[1], 0.0, 1.0, 0.0, 0.0))
        xs = [p[0] for p in raw]
        ys = [p[1] for p in raw]
        pad_x, pad_top, pad_bot = 34, 22, 34      # 모서리 이름표 / 아래 글자 자리
        scale = min((w - 2 * pad_x) / max(max(xs) - min(xs), 1e-6),
                    (h - pad_top - pad_bot) / max(max(ys) - min(ys), 1e-6))
        cx = (w - (max(xs) + min(xs)) * scale) / 2
        cy = pad_top - min(ys) * scale

        def P(u, v, n=0.0):
            return self._iso(u, v, n, scale, cx, cy)

        pts = [P(u, v) for u, v in corners]
        flat = [x for p in pts for x in p]
        c.create_polygon(*flat, fill=LAVENDER_50, outline="")

        # 10mm 격자 — 크기 감각을 준다. ⚠️ 반드시 채우기 **뒤에** 그린다.
        # 앞에 그리면 폴리곤 fill이 덮어버려서 아예 안 보인다.
        step = 0.01
        k = step
        while k < bw - 1e-9:
            c.create_line(*P(k, 0.0), *P(k, bh), fill="#E2DCEC")
            k += step
        k = step
        while k < bh - 1e-9:
            c.create_line(*P(0.0, k), *P(bw, k), fill="#E2DCEC")
            k += step
        c.create_polygon(*flat, fill="", outline=MINT, width=2)

        # u / v 축
        c.create_line(*P(0, 0), *P(bw * 0.38, 0), fill=RED, width=2, arrow="last")
        c.create_line(*P(0, 0), *P(0, bh * 0.30), fill=GREEN, width=2, arrow="last")

        # 모서리 점 — 실측=초록 / 합성=주황. 2점 교시에서 "합성한 쪽이 진짜 판
        # 안쪽인가"를 눈으로 보려는 것이다 (bed_markers.py와 같은 규칙).
        corner_names = ["좌앞", "우앞", "우뒤", "좌뒤"]
        idx_of = {"front_left": 0, "front_right": 1, "back_right": 2, "back_left": 3}
        measured_idx = {idx_of[m] for m in frame["measured"] if m in idx_of}
        mid_x = sum(p[0] for p in pts) / 4.0
        mid_y = sum(p[1] for p in pts) / 4.0
        for i, (px, py) in enumerate(pts):
            real = (i in measured_idx) if measured_idx else True
            col = GREEN if real else AMBER
            c.create_oval(px - 4, py - 4, px + 4, py + 4, fill=col, outline="")
            # 이름표는 중심 반대쪽으로 밀어낸다 — 안 그러면 변·다른 글자와 겹친다
            dx, dy = px - mid_x, py - mid_y
            norm = max((dx * dx + dy * dy) ** 0.5, 1e-6)
            c.create_text(px + dx / norm * 15, py + dy / norm * 13,
                          text=corner_names[i], fill=TEXT_DIM, font=F(8))

        # 아래 정보줄
        c.create_text(7, h - 21, anchor="w", fill=TEXT_DIM, font=F(8),
                      text=f"{bw*1000:.0f} × {bh*1000:.0f} mm   {frame['method']}")
        if measured_idx and len(measured_idx) < 4:
            c.create_oval(9, h - 12, 15, h - 6, fill=GREEN, outline="")
            c.create_text(19, h - 9, anchor="w", fill=TEXT_DIM, font=F(8),
                          text=f"실측 {len(measured_idx)}")
            c.create_oval(58, h - 12, 64, h - 6, fill=AMBER, outline="")
            c.create_text(68, h - 9, anchor="w", fill=TEXT_DIM, font=F(8),
                          text=f"합성 {4 - len(measured_idx)}")

        if arm and len(arm) >= 2:
            # 어깨(base_link)부터 노즐까지 관절을 잇는다. 굵기를 뒤로 갈수록
            # 얇게 해서 어느 쪽이 손끝인지 바로 보이게 했다.
            scr = [P(a[0], a[1], a[2]) for a in arm]
            n_seg = len(scr) - 1
            for i in range(n_seg):
                c.create_line(*scr[i], *scr[i + 1], fill="#A9A2B8",
                              width=max(1, 4 - i // 2), capstyle="round")
            for i, (px, py) in enumerate(scr[:-1]):
                r = 3 if i else 5
                c.create_oval(px - r, py - r, px + r, py + r,
                              fill=WHITE, outline=PURPLE_600)

        if bed_xyz is None:
            c.create_text(w - 7, h - 9, anchor="e", text="TCP --", fill=TEXT_DIM,
                          font=F(8))
            return

        tu, tv, tn = bed_xyz
        foot, tip = P(tu, tv, 0.0), P(tu, tv, tn)
        inside = 0.0 <= tu <= bw and 0.0 <= tv <= bh
        col = PURPLE_600 if inside else RED_TEXT
        # 바닥 그림자 + 수직 점선 + 노즐 점. 이 선 길이가 곧 "지금 몇 mm 떠 있나" 다.
        c.create_oval(foot[0] - 5, foot[1] - 2.5, foot[0] + 5, foot[1] + 2.5,
                      outline="#C9C2D6")
        c.create_line(*foot, *tip, fill=col, width=1, dash=(2, 2))
        c.create_oval(tip[0] - 5, tip[1] - 5, tip[0] + 5, tip[1] + 5,
                      fill=col, outline=BG_DARK, width=1)
        c.create_text(w - 7, h - 21, anchor="e", fill=col, font=FB(9),
                      text=f"높이 {tn*1000:+.1f} mm")
        if not inside:
            c.create_text(w - 7, h - 9, anchor="e", fill=RED_TEXT, font=F(8),
                          text="⚠ 판 밖")

    def _add_tcp_value_row(self, parent, var):
        tk.Label(parent, textvariable=var, fg=TEXT, bg=BG_PANEL,
                 font=(MONO, 15, "bold"), anchor="e").pack(fill="x", pady=2)

    # ── 작업 흐름 버튼 격자 ──

    def _add_button_grid(self, bf, labels, big=False, bg=BG_DARK):
        """버튼을 GRID_COLUMNS 열 격자로 깐다. 설명은 툴팁 (2026-08-07).

        big = 단계의 자주 쓰는 버튼 (크게). 카드 위 버튼은 흰색. 대표(보라)는 refresh_state 가
        지금 누를 차례일 때만 칠한다 (_set_primary).
        """
        grid = tk.Frame(bf, bg=bg)
        grid.pack(fill="x")
        for c in range(GRID_COLUMNS):
            grid.columnconfigure(c, weight=1, uniform="cmd")

        on_card = bg != BG_DARK
        for i, label in enumerate(labels):
            item = COMMAND_BY_LABEL[label]
            cell = tk.Frame(grid, bg=bg)
            cell.grid(row=i // GRID_COLUMNS, column=i % GRID_COLUMNS,
                      sticky="ew", padx=4, pady=4)
            button = _btn(cell, label, lambda it=item: self.launch(it),
                          bg=WHITE if on_card else BTN_BG,
                          dis_bg=bg if on_card else BTN_DIS_BG,
                          font=FM(11) if big else F(10), pady=10 if big else 6)
            button.pack(side="left", fill="x", expand=True)
            self.buttons[label] = button
            self._btn_meta[label] = (big, bg)
            Tooltip(button, item["description"])

            if label in STOPPABLE_LABELS:
                sb = _stop_btn(cell, "■", lambda it=item: self.stop(it), width=3)
                sb.pack(side="left", padx=(4, 0), fill="y")
                self.stop_buttons[label] = sb
                Tooltip(sb, f"{label} 정지")

    def _current_robot_state(self):
        state = RobotState()
        state.joint_state.name = list(JOINT_NAMES)
        state.joint_state.position = list(self.current_joint_positions[:6])
        return state

    def reload_bed_frame(self):
        self._bed_frame_cache = None
        self._bed_frame_mtime = None
        self._redraw_bed_view()
        self.status_var.set("Bed frame 다시 읽기 요청됨")
        self.update_tcp_live()

    def _load_bed_frame(self):
        try:
            mtime = os.path.getmtime(active_bed_config_path())
        except OSError:
            return None
        if self._bed_frame_cache is not None and self._bed_frame_mtime == mtime:
            return self._bed_frame_cache

        try:
            with open(active_bed_config_path(), "r") as f:
                cfg = yaml.safe_load(f) or {}
        except OSError:
            return None

        bed = cfg.get("bed", {}) or {}
        cal = bed.get("calibration", {}) or {}
        source = cal if cal.get("enabled", False) else bed
        raw_origin = source.get("origin")
        if isinstance(raw_origin, dict):
            raw_origin = raw_origin.get("position")
        if raw_origin is None:
            raw_origin = (bed.get("origin", {}) or {}).get("position")
        try:
            origin = [float(raw_origin[0]), float(raw_origin[1]), float(raw_origin[2])]
        except (TypeError, ValueError, IndexError):
            return None

        def _f(value, default):
            try:
                return float(value)
            except (TypeError, ValueError):
                return default

        # 그림에 필요한 것들. 실측/합성 구분은 2점 교시에서 "합성된 쪽이 진짜
        # 베드 안쪽인가"를 눈으로 보려는 것이다 (bed_markers.py와 같은 규칙).
        measured = cal.get("measured_points") or {}
        frame = {
            "origin": origin,
            "axis_u": _unit_vec(source.get("axis_u"), [1.0, 0.0, 0.0]),
            "axis_v": _unit_vec(source.get("axis_v"), [0.0, 1.0, 0.0]),
            "normal": _unit_vec(source.get("normal"), [0.0, 0.0, 1.0]),
            "width": _f(source.get("physical_width"), 0.07),
            "height": _f(source.get("physical_height"), 0.11),
            "method": str(cal.get("method") or "?"),
            "measured": sorted(measured.keys()),
            "updated_at": str(cal.get("updated_at") or ""),
        }
        self._bed_frame_cache = frame
        self._bed_frame_mtime = mtime
        return frame

    def update_tcp_live(self):
        if self._tcp_fk_pending:
            return
        if not self.joint_state_ready(max_age_sec=2.0):
            self.tcp_status_var.set("TCP: joint state 대기")
            self.tcp_age_var.set("Joint age: --")
            self.root.after(250, self.update_tcp_live)
            return
        if not self.fk_client.service_is_ready():
            self.tcp_status_var.set("TCP: MoveIt FK OFF")
            self.root.after(700, self.update_tcp_live)
            return

        req = GetPositionFK.Request()
        req.header.frame_id = BASE_LINK
        # 팔을 그릴 때만 링크를 더 요청한다. 호출 횟수는 어차피 1번이다.
        req.fk_link_names = (list(ARM_LINKS)
                             if getattr(self, "show_arm_var", None) and self.show_arm_var.get()
                             else [TCP_LINK])
        req.robot_state = self._current_robot_state()
        self._tcp_fk_pending = True
        fut = self.fk_client.call_async(req)
        fut.add_done_callback(lambda f: self.root.after(0, lambda: self._handle_live_fk(f)))

    def _handle_live_fk(self, future):
        self._tcp_fk_pending = False
        try:
            resp = future.result()
        except Exception as e:
            self.tcp_status_var.set(f"TCP: FK 실패 {e}")
            self.root.after(500, self.update_tcp_live)
            return

        if resp is None or resp.error_code.val != 1 or not resp.pose_stamped:
            code = None if resp is None else resp.error_code.val
            self.tcp_status_var.set(f"TCP: FK error {code}")
            self.root.after(500, self.update_tcp_live)
            return

        # tcp는 마지막에 요청했으므로 항상 [-1]이다 (팔 링크를 같이 받든 아니든).
        p = resp.pose_stamped[-1].pose.position
        xyz = [float(p.x), float(p.y), float(p.z)]
        arm_base_pts = ([[q.pose.position.x, q.pose.position.y, q.pose.position.z]
                         for q in resp.pose_stamped]
                        if len(resp.pose_stamped) > 1 else None)
        for value, var in zip(xyz, self.tcp_base_vars):
            var.set(f"{value * 1000.0:.2f}")

        frame = self._load_bed_frame()
        if frame is None:
            self._tcp_bed_xyz = None
            self._arm_bed_pts = None
            for var in self.tcp_bed_vars:
                var.set("--")
        else:
            rel = [xyz[i] - frame["origin"][i] for i in range(3)]
            bed_xyz = [
                _dot3(rel, frame["axis_u"]),
                _dot3(rel, frame["axis_v"]),
                _dot3(rel, frame["normal"]),
            ]
            self._tcp_bed_xyz = bed_xyz
            if arm_base_pts:
                # base_link 원점(어깨)부터 그려야 팔이 어디서 나오는지 보인다
                self._arm_bed_pts = [_to_bed(pt, frame)
                                     for pt in [[0.0, 0.0, 0.0]] + arm_base_pts]
            else:
                self._arm_bed_pts = None
            for value, var in zip(bed_xyz, self.tcp_bed_vars):
                var.set(f"{value * 1000.0:.2f}")
        self._redraw_bed_view()

        age = time.time() - self.last_joint_state_time
        self.tcp_age_var.set(f"Joint age: {age:.2f}s")
        self.tcp_status_var.set(f"TCP: {time.strftime('%H:%M:%S')}")
        self.root.after(200, self.update_tcp_live)

    # ── ROS2 콜백 ──

    def joint_state_callback(self, msg):
        import time as _t
        seen = 0
        for name, pos in zip(msg.name, msg.position):
            idx = JOINT_NAME_TO_IDX.get(name)
            if idx is None:
                continue
            self.current_joint_positions[idx] = pos
            self.joint_vars[idx].set(f"J{idx+1}: {pos * 180.0 / math.pi:6.1f}")
            seen += 1
        if seen == len(JOINT_NAMES):
            self.have_joint_state = True
            self.last_joint_state_time = time.time()
        self.last_joint_var.set(f"Joint 상태: {_t.strftime('%H:%M:%S')}")

    def joint_state_ready(self, max_age_sec=1.0):
        return self.have_joint_state and (time.time() - self.last_joint_state_time) <= max_age_sec

    # 전류로 읽는 법 (2026-08-09 JTC -4 추적용):
    #   0.0 근처인데 로봇이 움직여야 할 때  → 모터에 힘이 안 들어간다
    #   멈춰 있는데 계속 큰 값             → 중력에 밀리며 버티는 중
    #   한 축만 유독 큼                    → 거기가 부하를 다 받고 있다
    IDLE_CURRENT_A = 0.3
    HIGH_CURRENT_A = 4.0

    def motor_current_callback(self, msg):
        import time as _t
        for idx in range(min(6, len(msg.data))):
            a = float(msg.data[idx])
            self.cur_vars[idx].set(f"I{idx+1}: {a:+.2f}A")
            mag = abs(a)
            self.cur_labels[idx].configure(
                fg=RED_TEXT if mag >= self.HIGH_CURRENT_A
                else TEXT_DIM if mag < self.IDLE_CURRENT_A else GREEN_TEXT)
        self.last_cur_var.set(f"전류: {_t.strftime('%H:%M:%S')}")

    def extruder_status_callback(self, msg):
        text = msg.data.strip()
        self.extruder_last_var.set(f"Extruder: {time.strftime('%H:%M:%S')}  {text}")
        # 리스너 하나가 죽어도 나머지와 상태 표시가 멈추면 안 된다.
        for listener in list(self.extruder_status_listeners):
            try:
                listener(text)
            except Exception:                          # noqa: BLE001
                pass

    # ── Bed Free OFF (홀드 먼저) ──

    def _on_jtc_state(self, msg):
        ref = list(msg.reference.positions)
        if self._jtc_ref is not None and len(ref) == len(self._jtc_ref):
            if any(abs(a - b) > 1e-5 for a, b in zip(ref, self._jtc_ref)):
                self._jtc_ref_moved_t = time.monotonic()
        self._jtc_ref = ref

    def jtc_executing(self, within_s=0.3):
        """JTC 가 궤적을 내보내는 중인가 (reference 가 최근에 변했나)."""
        return time.monotonic() - self._jtc_ref_moved_t < within_s

    def _publish_bed_free(self, on):
        m = Bool()
        m.data = bool(on)
        for _ in range(3):        # 안전 토픽 — 한 번은 놓칠 수 있다
            self.bed_free_pub.publish(m)

    def bed_free_on(self):
        # 진행 중인 OFF 순서를 무효로 한다 — 안 그러면 늦게 OFF 가 나가 방금 흐물하게 만든 팔이 굳는다.
        self._bedfree_token += 1
        self._bedfree_state = None
        self._bedfree_retries = 0
        self._publish_bed_free(True)
        self.status_var.set("Bed Free ON — 6축 힘이 빠집니다. 팔을 받치세요")

    def bed_free_off(self):
        """[Bed Free OFF]. 끄기 **전에** JTC 홀드 점을 지금 자세로 바꾼다 (build_hold_goal 주석)."""
        if self._bedfree_state is not None:
            self.status_var.set("Bed Free OFF 진행 중...")
            return
        if self.jtc_executing():
            # 궤적이 도는 중 = Bed Free 가 꺼져 있다 (켜져 있으면 하드웨어가 명령을 안 쓴다).
            # 홀드 goal 을 보내면 그 궤적을 끊으므로 OFF 만 보낸다.
            self._publish_bed_free(False)
            self.status_var.set("Bed Free OFF 발행 (궤적 실행 중이라 홀드 맞추기 생략)")
            return
        if not self.joint_state_ready() or len(self.current_joint_positions[:6]) != 6:
            self._bedfree_ask_force("관절 상태(/joint_states)를 못 읽어 홀드 점을 못 맞췄습니다.")
            return
        if not self.trajectory_client.server_is_ready():
            self._bedfree_ask_force("JTC 액션 서버가 준비되지 않아 홀드 점을 못 맞췄습니다.")
            return
        bad = hw_clamp_violation(list(self.current_joint_positions[:6]))
        if bad:
            j, deg, over = bad[0]
            lo, hi = HW_CLAMP_DEG[j - 1]
            messagebox.showwarning(
                "Bed Free OFF 보류",
                f"J{j} 가 {deg:.1f}° 로 하드웨어 한계({lo:.0f}° ~ {hi:.0f}°)를 {over:.1f}° 넘었습니다.\n"
                "이대로 끄면 하드웨어가 한계까지 끌고 갑니다.\n\n"
                "손으로 안쪽으로 옮긴 뒤 다시 [Bed Free OFF] 를 누르세요. (Bed Free 는 켜진 채)")
            self.status_var.set(f"Bed Free OFF 보류 — J{j} 하드웨어 한계 밖 ({deg:.1f}°)")
            return
        self._bedfree_retries = 0
        self._bedfree_send_hold()

    def _bedfree_send_hold(self):
        # 한계 경계에 아주 살짝(0.5° 이하) 걸친 것은 한계로 잘라서 보낸다 (풀 때 그만큼만 움직임).
        cur = clamp_to_hw(list(self.current_joint_positions[:6]))
        self._bedfree_goal_pos = cur
        self._bedfree_token += 1
        token = self._bedfree_token
        self._bedfree_state = "sent"
        try:
            fut = self.trajectory_client.send_goal_async(build_hold_goal(cur))
        except Exception as exc:
            self._bedfree_state = None
            self._bedfree_ask_force(f"홀드 goal 을 못 보냈습니다: {exc}")
            return
        fut.add_done_callback(
            lambda f, t=token: self.root.after(0, lambda: self._bedfree_goal_response(f, t)))
        self.root.after(BEDFREE_RESPONSE_TIMEOUT_MS, lambda t=token: self._bedfree_timeout(t))
        self.status_var.set("Bed Free OFF: 홀드 점을 지금 자세로 맞추는 중 (팔은 안 움직임)...")

    def _bedfree_goal_response(self, fut, token):
        if token != self._bedfree_token or self._bedfree_state != "sent":
            return
        try:
            gh = fut.result()
        except Exception:
            gh = None
        if gh is None or not gh.accepted:
            self._bedfree_state = None
            self._bedfree_ask_force("JTC 가 홀드 궤적을 거부했습니다.")
            return
        self._bedfree_state = "accepted"
        # 궤적 끝까지 기다리면 JTC 는 그 점을 홀드한다. 그 뒤에 끈다.
        self.root.after(int((BEDFREE_HOLD_SEC + 0.25) * 1000),
                        lambda t=token: self._bedfree_release(t))

    def _bedfree_release(self, token):
        if token != self._bedfree_token or self._bedfree_state != "accepted":
            return
        cur = list(self.current_joint_positions[:6])
        moved = 0.0
        if len(cur) == 6 and self._bedfree_goal_pos:
            moved = max(abs(math.degrees(a - b)) for a, b in zip(cur, self._bedfree_goal_pos))
        ref = self._jtc_ref
        if (ref is not None and len(ref) == 6 and self._bedfree_goal_pos
                and max(abs(a - b) for a, b in zip(ref, self._bedfree_goal_pos)) > math.radians(0.2)):
            # 그사이 다른 궤적(스크립트·조그)이 JTC 를 쓰기 시작했다 — 홀드를 또 보내면 그걸 끊는다.
            self._bedfree_state = None
            self._publish_bed_free(False)
            self.status_var.set("Bed Free OFF 발행 (다른 궤적이 JTC 사용 중이라 홀드 맞추기 중단)")
            return
        if moved > BEDFREE_MATCH_DEG and self._bedfree_retries < BEDFREE_MAX_RETRIES:
            # 누르는 사이 팔이 움직였다 — 그대로 끄면 그만큼 되돌아간다. 다시 맞춘다.
            self._bedfree_retries += 1
            self._bedfree_state = None
            self._bedfree_send_hold()
            self.status_var.set(f"팔이 {moved:.1f}° 움직였음 — 홀드 다시 맞추는 중 "
                                f"({self._bedfree_retries}/{BEDFREE_MAX_RETRIES})")
            return
        self._bedfree_state = None
        self._publish_bed_free(False)
        text = "Bed Free OFF 완료 — 팔이 단단해졌는지 확인하세요"
        if moved > BEDFREE_MATCH_DEG:
            text += f" (팔이 계속 움직여 {moved:.1f}° 차이 — 그만큼 되돌아갈 수 있음)"
        self.status_var.set(text)

    def _bedfree_timeout(self, token):
        if token != self._bedfree_token or self._bedfree_state != "sent":
            return
        self._bedfree_state = None
        self._bedfree_token += 1          # 늦게 온 응답은 무시
        self._bedfree_ask_force("JTC 응답이 3초 안에 안 왔습니다.")

    def _bedfree_ask_force(self, reason):
        if messagebox.askyesno(
                "Bed Free OFF",
                f"{reason}\n\n그래도 끄면 팔이 Bed Free 전 자세로 몇 초 움직일 수 있습니다 "
                "(관절마다 최대 초당 30° 정도).\n팔 주변을 비우고 끌까요?\n\n"
                "[아니오] = 켜 둔 채로 둔다 (팔을 받치고 있어야 함)", default="no"):
            self._publish_bed_free(False)
            self.status_var.set("Bed Free OFF 발행 (홀드 맞추기 없이)")
        else:
            self.status_var.set("Bed Free 그대로 켜져 있음 — 팔을 받치세요")

    # ── 장시간 가동 경고 ──

    def robot_uptime_hours(self):
        """모터 전원 켠 지 몇 시간 (motor_power_hours). 로그를 30초에 한 번만 훑는다."""
        now = time.time()
        checked, hours, why, certainty = self._uptime_cache
        if now - checked > 30.0:
            hours, why, certainty = motor_power_hours()
            self._uptime_cache = (now, hours, why, certainty)
            return hours
        return None if hours is None else hours + (now - checked) / 3600.0

    # ── CAN 헬스 배너 ──

    def robot_health_callback(self, msg):
        try:
            self.last_health = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        self.last_health_time = time.time()

    def _show_health_banner(self, text, color):
        self.health_banner_var.set(tk_safe_text(text))
        # 흰 글자가 주황 위에서는 안 읽힌다 (2.4:1) -> 주황은 검은 글자, 빨강은 진한 빨강 바탕
        if color == AMBER:
            bg, fg = AMBER, INK
        elif color == RED:
            bg, fg = RED_BANNER, WHITE
        else:
            bg, fg = color, WHITE
        self.health_banner.configure(bg=bg)
        self.health_banner_label.configure(bg=bg, fg=fg)
        if not self._health_banner_visible:
            self.health_banner.pack(fill="x", pady=(8, 0), before=self._body_frame)
            self._health_banner_visible = True

    def _hide_health_banner(self):
        if self._health_banner_visible:
            self.health_banner.pack_forget()
            self._health_banner_visible = False

    def _show_uptime_or_hide(self):
        hours = self.robot_uptime_hours()
        msg = uptime_banner(hours, self._uptime_cache[3])
        if msg:
            self._show_health_banner(*msg)
        else:
            self._hide_health_banner()

    def _update_health_banner(self):
        robot_on = self.robot_ready_var.get() == "ON"
        age = time.time() - self.last_health_time if self.last_health_time else None
        h = self.last_health

        if not robot_on:
            # Robot Launch가 내려가면 헬스 발행도 없는 게 정상 — 배너/이전 상태 정리
            self._hide_health_banner()
            self.last_health = None
            self.last_health_time = 0.0
        elif h is None:
            self._show_uptime_or_hide()
        elif age is not None and age > 5.0:
            self._show_health_banner(
                f"● /robot_health 수신 두절 ({age:.0f}초) — ros2_control 정지/행 의심. "
                "Robot Launch 터미널을 확인하세요.", RED)
        else:
            lost = [f"J{i+1}" for i, v in enumerate(h.get("lost", [])) if v]
            frozen = [f"J{i+1}" for i, v in enumerate(h.get("frozen", [])) if v]
            if lost:
                self._show_health_banner(
                    f"● CAN 피드백 두절: {','.join(lost)} — 모터가 홀드를 잃고 "
                    "낙하할 수 있음! 암 지지 후 USB허브/배선 확인 "
                    f"(버스에러 {h.get('bus_errors', '?')})", RED)
            elif frozen:
                self._show_health_banner(
                    f"● CAN 동결 래치: {','.join(frozen)} — 통신 복구됨, 현재 위치 홀드 중. "
                    "모터 전원이 꺼졌다 켜졌으면 영점이 없어졌으니 Robot Launch 재시작. "
                    "Bed Free 토글로 풀면 이전 목표 자세로 움직일 수 있음 (주변 비우기)", AMBER)
            else:
                self._show_uptime_or_hide()

        self.root.after(1000, self._update_health_banner)

    def publish_extruder_command(self, line):
        m = String(); m.data = line; self.extruder_command_pub.publish(m)

    def request_extruder_status(self):
        self.publish_extruder_command("STATUS")
        self.status_var.set("Extruder: STATUS 요청 전송")

    def stop_all_extruder(self):
        # 펌웨어 v2는 1채널이고 STOP에 모터 이름이 없다 (v1의 "STOP A/B/C"는 에러로 튕겨
        # 실제로 안 멈춘다). 프로토콜: cubemars firmware/EXTRUDER_V2_NOTES.md
        self.publish_extruder_command("STOP")
        self.status_var.set("Extruder: STOP 전송")

    # ── 제어 동작 ──

    def emergency_stop(self):
        try:
            os.unlink(HOME_ZERO_LOCK)
        except FileNotFoundError:
            pass
        self.stop_all_extruder()
        if not self.cancel_client.service_is_ready():
            self.status_var.set("정지: cancel 서비스에 연결할 수 없음 — Robot Launch 확인하세요")
            return
        req = CancelGoal.Request()
        fut = self.cancel_client.call_async(req)
        def _done(f):
            try:
                r = f.result(); n = len(r.goals_canceling) if r else 0
                self.status_var.set(f"정지: 진행 중이던 동작 {n}개 취소함")
            except Exception as e:
                self.status_var.set(f"정지 요청 실패: {e}")
        fut.add_done_callback(_done)
        self.status_var.set("정지: 정지 요청 전송함...")

    def stop(self, item):
        pat = STOP_PATTERNS.get(item["label"])
        if not pat:
            return
        try:
            r = subprocess.run(["pkill", "-INT", "-f", pat],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                               timeout=2.0, check=False)
        except (subprocess.TimeoutExpired, Exception) as e:
            self.status_var.set(f"정지 실패: {e}"); return
        self.status_var.set(
            f"정지 중: {item['label']} (Ctrl-C 신호 전송됨)" if r.returncode == 0
            else f"실행 중이 아님: {item['label']}")

    def _stop_patterns(self, title, patterns):
        pids = []
        for pat in patterns:
            pids.extend(pids_for_pattern(pat))
        if not pids:
            self.status_var.set(f"{title}: 실행 중인 프로세스 없음")
            return
        terminate_pids(pids, signal.SIGINT)
        self.status_var.set(f"{title}: Ctrl-C 신호 전송 ({len(set(pids))}개 PID)")
        self.root.after(1500, self.refresh_state)

    def stop_robot_launch(self):
        self._stop_patterns(
            "Robot Launch 종료",
            [
                "ros2 launch my_robot_ros2_control my_robot.launch.py",
                "controller_manager/ros2_control_node",
                "robot_state_publisher/robot_state_publisher",
                "my_robot_hall_bridge/hall_bridge_node",
                "my_robot_ros2_control/extruder_serial_node",
            ],
        )

    def stop_moveit_launch(self):
        self._stop_patterns(
            "MoveIt 종료",
            [
                "ros2 launch my_robot_ros2_control moveit.launch.py",
                "moveit_ros_move_group/move_group",
                "rviz2/rviz2",
            ],
        )

    def stop_ros_processes(self):
        if not messagebox.askyesno(
            "ROS 전체 종료",
            "Robot Launch, MoveIt, Run Stacking, RViz, 보조 ROS 노드를 종료합니다.\n\n"
            "런처 GUI는 유지됩니다. 계속할까요?"):
            return
        try:
            if self.cancel_client.service_is_ready():
                self.cancel_client.call_async(CancelGoal.Request())
        except Exception:
            pass
        try:
            os.unlink(HOME_ZERO_LOCK)
        except FileNotFoundError:
            pass
        self.stop_all_extruder()
        self._stop_patterns("ROS 전체 종료", RESET_PROCESS_PATTERNS)

    def close_launcher(self):
        self.root.destroy()

    def reset_ros_and_relaunch(self):
        if not messagebox.askyesno(
            "ROS 리셋 + 재실행",
            "진행 중인 Robot Launch, MoveIt, Run Stacking, RViz, 관련 ROS 노드를 모두 종료하고 "
            "런처 GUI만 다시 시작합니다.\n\n로봇이 움직이는 중이면 먼저 STOP을 보낸 뒤 종료합니다. 계속할까요?"):
            return
        self.status_var.set("리셋: trajectory cancel 후 ROS 프로세스 종료 중...")
        try:
            if self.cancel_client.service_is_ready():
                self.cancel_client.call_async(CancelGoal.Request())
        except Exception:
            pass
        try:
            os.unlink(HOME_ZERO_LOCK)
        except FileNotFoundError:
            pass
        pids = []
        for pat in RESET_PROCESS_PATTERNS + LAUNCHER_PROCESS_PATTERNS:
            pids.extend(pids_for_pattern(pat))
        terminate_pids(pids, signal.SIGINT)
        try:
            subprocess.Popen(
                ["bash", os.path.join(HOME, "start_robot_launcher.sh")],
                env={**os.environ, "DISPLAY": os.environ.get("DISPLAY", ":1")},
                start_new_session=True,
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception as e:
            messagebox.showerror("재실행 실패", str(e)); return
        self.root.after(250, self.root.destroy)

    def spin_ros(self):
        # spin_once는 콜백을 하나만 처리한다. joint_states가 100Hz로 들어오는데 50ms마다
        # 하나씩만 빼면 큐가 계속 밀려 TCP 표시/Joint age가 실제보다 뒤처진다.
        # 한 틱에 여러 개를 비운다 (할 일이 없으면 timeout 0이라 즉시 반환).
        for _ in range(SPIN_BATCH):
            self.executor.spin_once(timeout_sec=0.0)
        self.root.after(SPIN_PERIOD_MS, self.spin_ros)

    # ── 상태 관리 ──

    def live_nodes(self):
        """현재 ROS 그래프의 노드 이름 집합(절대경로). 조회 실패 시 None."""
        try:
            return {
                (ns.rstrip("/") + "/" + name)
                for name, ns in self.node.get_node_names_and_namespaces()
            }
        except Exception:
            return None

    def node_up(self, label, nodes=None, procs=None):
        """실행 중인가. **프로세스가 1순위**, ROS 그래프는 보조다.

        그래프만 보면 유령 노드(데몬 캐시에 남은 죽은 노드)를 실행 중으로 읽는다.
        그래서 프로세스 패턴이 있는 라벨은 프로세스로 판정하고, 패턴이 없는 것만
        예전처럼 그래프로 본다.
        """
        pattern = PROCESS_CHECKS.get(label)
        if pattern is not None:
            if procs is None:
                procs = self.process_snapshot_cached()
            if procs is not None:
                return snapshot_has(procs, pattern)
            # ps 자체가 실패한 드문 경우에만 그래프로 물러선다.
        target = NODE_CHECKS.get(label)
        if target is None:
            return False
        if nodes is None:
            nodes = self.live_nodes()
        return nodes is not None and target in nodes

    def process_snapshot_cached(self, max_age_sec=1.0):
        """짧은 시간 안의 재조회는 같은 스냅샷을 쓴다.

        버튼 한 번에 node_up이 여러 번 불린다. 그때마다 ps를 새로 띄우면 느리고,
        호출 사이에 프로세스가 바뀌면 판정끼리 어긋난다.
        """
        now = time.time()
        if (self._procs_cache is not None
                and now - self._procs_cache_at <= max_age_sec):
            return self._procs_cache
        snap = process_snapshot()
        if snap is not None:
            self._procs_cache = snap
            self._procs_cache_at = now
        return snap

    def ghost_labels(self, nodes, procs):
        return find_ghost_labels(nodes, procs)

    def refresh_state(self):
        nodes = self.live_nodes()
        # 프로세스 스냅샷을 이 틱에서 한 번만 뜬다 — 아래 판정 전부가 같은 순간을 본다.
        procs = self.process_snapshot_cached(max_age_sec=0.0)
        if nodes is None and procs is None:
            # 둘 다 실패 — 전부 OFF로 깜빡이게 두지 말고 이전 표시를 유지한다.
            self.root.after(REFRESH_PERIOD_MS, self.refresh_state)
            return

        robot_ok = self.node_up("Robot Launch", nodes, procs)
        moveit_ok = self.node_up("MoveIt Launch", nodes, procs)
        log_ok = self.node_up("Logging GUI", nodes, procs)
        ext_gui_ok = self.node_up("Extruder GUI", nodes, procs)
        ext_node_ok = self.node_up("Extruder Node", nodes, procs)

        # 유령 노드는 조용히 넘어가면 안 된다 — 예전에 "눌러도 아무 일도 안 일어남"의
        # 정체가 이것이었다. 무엇을 하면 되는지까지 같이 알려준다.
        ghosts = self.ghost_labels(nodes, procs)
        if set(ghosts) != self._ghosts_shown:
            self._ghosts_shown = set(ghosts)
            if ghosts:
                self.status_var.set(
                    f"유령 노드: {', '.join(ghosts)} — 그래프에만 남아 있습니다. "
                    "터미널에서 `ros2 daemon stop` 하면 사라집니다 (실행에는 지장 없음)")

        self.stop_buttons["Robot Launch"].configure(state="normal" if robot_ok else "disabled")
        self.stop_buttons["MoveIt Launch"].configure(state="normal" if moveit_ok else "disabled")
        self.stop_buttons["Logging GUI"].configure(state="normal" if log_ok else "disabled")
        self.stop_buttons["Extruder GUI"].configure(state="normal" if ext_gui_ok else "disabled")
        # 압출기 노드는 Robot Launch가 띄운 것일 수도 있다. 그때는 Robot Launch를
        # 세워야 같이 내려가므로, 단독 실행 프로세스가 실제로 있을 때만 켠다.
        self.stop_buttons["Extruder Launch"].configure(
            state="normal" if snapshot_has(procs, PROCESS_CHECKS["Extruder Launch"])
            else "disabled")

        _bed_name, _bed_lbl = active_bed_name()
        if _bed_lbl:
            self.bed_var.set(f"베드: {_bed_lbl}")
            # 기본(경사)이 아니면 눈에 띄게 — 전환한 걸 잊고 그리는 것을 막는다.
            self.bed_label_w.configure(fg=TEXT_DIM if _bed_name == "tilted" else MINT)
        else:
            self.bed_var.set("베드: --")

        self.robot_ready_var.set("ON" if robot_ok else "OFF")
        self.moveit_ready_var.set("ON" if moveit_ok else "OFF")
        self.logging_ready_var.set("ON" if log_ok else "OFF")
        self.extruder_ready_var.set("ON" if ext_node_ok else "OFF")

        # 화면 꾸밈(상태 카드·단계 띠·요약줄)에서 무슨 일이 나도 아래 버튼 상태 갱신과 다음 예약은
        # 계속돼야 한다 (여기서 예외가 나면 2.5초 갱신이 영영 멈춘다).
        try:
            for key, ok in [("Robot", robot_ok), ("MoveIt", moveit_ok),
                            ("Extruder", ext_node_ok), ("Logging", log_ok)]:
                self._set_kpi(key, ok)
            hw = self._hw_state(robot_ok)
            stale = self._teach_stale() if robot_ok else True
            self._update_band(robot_ok, moveit_ok, ext_node_ok, log_ok, hw, stale)
            for label, on in primary_states(robot_ok, moveit_ok, hw, ext_gui_ok).items():
                self._set_primary(label, on)
            self.summary_var.set(self._summary_text(robot_ok))
        except Exception as e:
            self.status_var.set(f"화면 갱신 오류 (동작에는 지장 없음): {e}")

        self._set_button_state("Confirm J2+J4 Stopper", "normal")
        self._set_button_state("J2+J4 Free", "normal" if robot_ok else "disabled")
        self._set_button_state("Set J2+J4 Origin", "normal" if robot_ok else "disabled")
        self.buttons["Robot Launch"].configure(state="disabled" if robot_ok else "normal")
        self.buttons["Robot Launch 50Hz"].configure(state="disabled" if robot_ok else "normal")
        self.buttons["Robot Launch 20Hz"].configure(state="disabled" if robot_ok else "normal")
        self.buttons["MoveIt Launch"].configure(
            state="normal" if robot_ok and not moveit_ok else "disabled")
        self._set_button_state("Bed Free ON", "normal" if robot_ok else "disabled")
        self._set_button_state("Bed Free OFF", "normal" if robot_ok else "disabled")
        self._set_button_state("Teach Bed", "normal" if robot_ok else "disabled")
        self._set_button_state("Teach Bed 4-Point", "normal" if robot_ok else "disabled")
        self._set_button_state("Teach Bed 2-Point", "normal" if robot_ok else "disabled")
        self._set_button_state("Teach Bed (Joints)", "normal" if robot_ok else "disabled")
        ha = home_zero_active()
        self.buttons["Run Stacking"].configure(
            state="normal" if robot_ok and moveit_ok and not ha else "disabled")
        self.buttons["Joint Jog"].configure(state="normal" if robot_ok else "disabled")
        self.buttons["Logging GUI"].configure(state="disabled" if log_ok else "normal")
        self.buttons["Extruder GUI"].configure(state="disabled" if ext_gui_ok else "normal")
        self.buttons["CAN Logging Status"].configure(state="normal" if robot_ok else "disabled")
        try:
            self._jog_quick.configure(state=str(self.buttons["Joint Jog"].cget("state")))
        except Exception:
            pass
        # extruder_serial_node가 5Hz로 STATUS를 보내 STATE를 계속 퍼블리시하므로
        # 런처가 따로 STATUS를 또 쏠 필요가 없다 (시리얼 트래픽 중복).
        self.root.after(REFRESH_PERIOD_MS, self.refresh_state)

    def _set_button_state(self, label, state):
        b = self.buttons.get(label)
        if b is not None:
            b.configure(state=state)

    def lookup_tcp_pose(self):
        """base_link -> tcp 현재 값. (xyz, quat) 또는 실패 시 None."""
        try:
            t = self.tf_buffer.lookup_transform(BASE_LINK, TCP_LINK, rclpy.time.Time())
        except Exception as exc:
            self.node.get_logger().warn(f"TCP TF 조회 실패: {exc}")
            return None
        p = t.transform.translation
        r = t.transform.rotation
        return ([float(p.x), float(p.y), float(p.z)],
                [float(r.x), float(r.y), float(r.z), float(r.w)])

    def open_teach2p_window(self):
        if self._teach2p_window is not None:
            try:
                if self._teach2p_window.win.winfo_exists():
                    self._teach2p_window.win.lift(); return
            except tk.TclError:
                pass
        self._teach2p_window = TeachBed2PointWindow(self.root, self)

    def open_circle_window(self):
        if getattr(self, "_circle_window", None) is not None:
            try:
                if self._circle_window.win.winfo_exists():
                    self._circle_window.win.lift(); return
            except tk.TclError:
                pass
        self._circle_window = DrawCircleWindow(self.root, self)

    def open_excalib_window(self):
        if getattr(self, "_excalib_window", None) is not None:
            try:
                if self._excalib_window.win.winfo_exists():
                    self._excalib_window.win.lift(); return
            except tk.TclError:
                pass
        self._excalib_window = ExtruderCalibWindow(self.root, self)

    def open_camera(self):
        """관제 카메라 웹 화면을 브라우저로 연다 (서버가 없으면 camera_web.py 가 뒤에서 띄운다).

        로봇·ROS 와 무관하다: 로봇이 꺼져 있어도 열리고, [ROS 전체 종료] 에도 안 죽는다.
        """
        if not os.path.isfile(CAMERA_WEB):
            self.status_var.set("관제 카메라 도구(camera_web.py)가 없습니다"); return
        try:
            subprocess.Popen([sys.executable, CAMERA_WEB, "--open"], stdin=subprocess.DEVNULL,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        except Exception as exc:                            # noqa: BLE001  (못 열어도 대시보드는 살아야 한다)
            self.status_var.set(f"관제 카메라를 못 열었습니다: {exc}"); return
        self.status_var.set("관제 카메라: 브라우저로 여는 중 (휴대폰·다른 PC 용 주소는 그 페이지 아래에 있습니다)")

    def open_jog_window(self):
        if self._jog_window is not None:
            try:
                if self._jog_window.win.winfo_exists():
                    self._jog_window.win.lift(); return
            except tk.TclError:
                pass
        self._jog_window = JointJogWindow(self.root, self)

    def launch(self, item):
        if item["command"] == "__jog__":
            self.open_jog_window(); return
        if item["command"] == "__teach2p__":
            self.open_teach2p_window(); return
        if item["command"] == "__circle__":
            self.open_circle_window(); return
        if item["command"] == "__excalib__":
            self.open_excalib_window(); return
        if item["command"] == "__bedfree_off__":
            self.bed_free_off(); return
        if item["command"] == "__bedfree_on__":
            self.bed_free_on(); return
        # 그래프를 한 번만 조회해서 아래 판정에 전부 재사용한다.
        # (예전엔 버튼 한 번 누를 때마다 blocking probe를 최대 4번 돌려 몇 초씩 멈췄다.)
        nodes = self.live_nodes()
        procs = self.process_snapshot_cached(max_age_sec=0.0)
        rl = {"Robot Launch", "Robot Launch 50Hz", "Robot Launch 20Hz"}
        robot_ok = self.node_up("Robot Launch", nodes, procs)
        if item["label"] in rl and robot_ok:
            self.status_var.set("이미 실행 중: Robot Launch"); return
        if item["label"] in NODE_CHECKS and self.node_up(item["label"], nodes, procs):
            self.status_var.set(f"이미 실행 중: {item['label']}"); return
        if item["label"] not in rl:
            # 로봇 없이도 되는 것들. Extruder Launch는 로봇을 못 쓸 때
            # 압출만 따로 시험하려고 만든 버튼이라 여기 없으면 존재 의미가 없다.
            # 압출기 계열은 로봇이 없어도 써야 한다 — 압출만 따로 시험하는 게
            # J2 수리 중에 할 수 있는 유일한 작업이다. (2026-08-07: Extruder 키보드가
            # 여기 빠져 있어서 "Robot Launch를 먼저 실행하세요"로 막혔다)
            if not robot_ok and item["label"] not in {"Logging GUI", "Extruder GUI",
                                                      "Extruder Launch", "Extruder 키보드"}:
                self.status_var.set("Robot Launch를 먼저 실행하세요"); return
        # 로봇을 실제로 움직이는 것들 — Home Zero 중이면 막고, MoveIt을 요구한다.
        # 경로 재생은 높이 트림에 야코비안(=/compute_fk)이 필요해서 MoveIt이 있어야 한다.
        # 스탠바이 이동도 여기 넣는다 — PlanarMotionNode 생성자가 MoveIt 서비스를
        # 기다리므로 MoveIt 없이 누르면 터미널이 조용히 멈춘 것처럼 보인다.
        motion_labels = {"원 그리기", "원 그리기 (공중)", "Run Stacking", "경로 재생 (공중)", "경로 재생", "STL 궤적(테스트)", "STL 궤적(전체)", "스탠바이 이동", "펠티어 원 그리기", "펠티어 원 그리기 (공중)"}
        if item["label"] in motion_labels:
            if home_zero_active():
                self.status_var.set(f"Home Zero 실행 중 — 완료 후 {item['label']} 가능")
                messagebox.showwarning("Home Zero 실행 중",
                                       f"Home Zero trajectory가 아직 실행 중입니다.\n완료 후 {item['label']}을 다시 누르세요.")
                return
            if not self.node_up("MoveIt Launch", nodes):
                self.status_var.set(f"{item['label']} 전에 MoveIt Launch를 실행하세요"); return
        command_str = item["command"]
        if item["label"] in rl:
            log_val = "true" if self.can_logging_var.get() else "false"
            command_str = f"{command_str} can_logging_enabled_on_start:={log_val}"
        cmd = terminal_command(item["title"], command_str)
        if cmd is None:
            messagebox.showerror("터미널을 찾을 수 없음",
                                 "지원되는 터미널 에뮬레이터를 찾을 수 없습니다.\n"
                                 "gnome-terminal, konsole, xfce4-terminal, xterm 중 하나를 설치하세요.")
            return
        try:
            subprocess.Popen(cmd)
        except Exception as e:
            messagebox.showerror("실행 실패", str(e)); return
        self.status_var.set(f"시작됨: {item['label']}")


def print_dry_run():
    for item in COMMANDS:
        print(f"## {item['label']}")
        if item["command"] == "__jog__":
            print("  [Joint Jog GUI 창 열기]")
        elif item["command"] == "__teach2p__":
            print("  [Teach Bed 2-Point GUI 창 열기]")
        elif item["command"] == "__circle__":
            print("  [원 그리기 설정 창 열기]")
        elif item["command"] == "__bedfree_off__":
            print("  [JTC 홀드를 지금 자세로 맞춘 뒤 /bed_teach/free_drive false 발행]")
        elif item["command"] == "__bedfree_on__":
            print("  [/bed_teach/free_drive true 발행]")
        elif item["command"] == "__excalib__":
            print("  [압출 캘리브레이션 창 열기]")
        else:
            print(build_shell_script(item["command"]))
        print()


def _enable_fault_log():
    """런처가 C 레벨에서 죽어도(Tcl_Panic 등) 파이썬 스택을 남긴다. 실패해도 무시."""
    try:
        import faulthandler
        path = os.path.join(HOME, ".ros", "log", "launcher_gui_faults.log")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        f = open(path, "a", encoding="utf-8")
        f.write(f"--- launcher_gui start {time.strftime('%Y-%m-%d %H:%M:%S')} pid={os.getpid()}\n")
        f.flush()
        faulthandler.enable(file=f, all_threads=True)
        return f
    except Exception:
        return None


def main():
    parser = argparse.ArgumentParser(description="로봇 오퍼레이터 런처 GUI.")
    parser.add_argument("--dry-run", action="store_true", help="생성된 터미널 스크립트를 출력하고 종료.")
    args = parser.parse_args()
    if args.dry_run:
        print_dry_run(); return
    _fault_log = _enable_fault_log()  # noqa: F841 (파일 객체를 살려 둔다)
    rclpy.init()
    node = rclpy.create_node("launcher_gui")
    root = tk.Tk()
    try:
        LauncherGui(root, node)
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
