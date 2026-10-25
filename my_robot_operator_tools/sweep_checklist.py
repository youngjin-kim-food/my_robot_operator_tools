#!/usr/bin/env python3
"""경사각 스윕 현장 체크리스트 위젯 (2026-10-05).

바탕화면 아이콘 [경사스윕 체크리스트] 로 연다 (지금은 웹 sweep_web.py). 원본 문서:
~/experiment_records/paper_notes/20261025_angle_sweep_checklist.md (안 B, 바탕화면에도 사본)

하는 일:
  - 체크박스로 진행 상황 표시 (껐다 켜도 유지)
  - 인쇄마다 [시작] = 시각·배합 후 경과 시간 기록, [끝] = 방금 런을 run_logs 에서 찾아
    런 번호·실행 여부·추종오차·재료 태그를 붙인다 (재료가 비면 경고)
  - [교정값 읽기] = 활성 베드 설정에서 프로브 교정 결과(각도·잔차·회전)를 가져온다
  - [검증값 읽기] = 교정 뒤에 한 번 더 돌린 [Bed Z 검증] 기록에서 평균·남은 기울기를 낸다
  - [분석] = 그 장의 사진을 photo_extrusion_map.py 로 연다
  - 기록은 실험 폴더 ~/experiment_records/<날짜>_angle_sweep/ 에 자동 저장
    (sweep_state.json, sweep_log.csv). 해수부 과제 원천자료라 지우지 말 것.

계획 (안 B, 2026-10-25): 블록 = 쐐기 장착·교시·프로브 한 번. 날마다 0° → 높은 각 → 중간 각 → 끝 0°.
블록마다 나선 채움 2장 + 외곽선 원 1장 (끝 0° 는 채움 1 + 외곽선 1). 사진은 끝난 직후, 외곽선 원은 5분 뒤도.

⚠️ 로봇을 움직이는 명령은 여기 없다. 로봇 동작은 런처 버튼으로만 한다 (Home Zero 차단,
   MoveIt 검사 같은 안전 검사가 런처에 있다). 이 창은 무엇을 누를지 안내하고 기록만 한다.
"""
import csv
import glob
import json
import os
import re
import shlex
import shutil
import subprocess
import sys
from datetime import datetime

HOME = os.path.expanduser("~")
RECORDS_ROOT = os.path.join(HOME, "experiment_records")
RUNS_DIR = os.path.join(HOME, "run_logs")
CUBEMARS = os.path.join(HOME, "cubemars_ros2_control")
POINTER_FILE = os.path.join(HOME, ".config", "my_robot_operator_tools", "sweep_session")
CHECKLIST_MD = os.path.join(HOME, "Desktop", "경사스윕_체크리스트.md")
STATE_NAME = "sweep_state.json"
LOG_NAME = "sweep_log.csv"
MATERIAL_DEFAULT = "potato_2to8"

# (키, 일차, 제목, 공칭 각도, 장 수). 블록 = 쐐기 장착·교시·프로브 한 번.
# 안 B (2026-10-25, 원고 v2 검증 A-1): 날마다 0° → 높은 각 → 중간 각 → 끝 0°. 각도가 두 날에 나뉘어
# 날 안에서 비교되고, 0° 블록 넷이 날 차이·블록 사이 흔들림·시간 드리프트를 같이 잰다.
# ⚠️ 옛 계획(1일 0·20·0, 2일 0·5·10·15·0)은 20° 가 1일차에만, 5~15° 가 2일차에만 있어 각도가 날·배합과
#    섞였고, 각도마다 등록이 한 번뿐인데 3장을 독립 반복처럼 셌다.
PLAN = [
    ("d1_0", 1, "1일차 · 0° (유량·높이 정한 뒤)", 0, 3),
    ("d1_20", 1, "1일차 · 20°", 20, 3),
    ("d1_10", 1, "1일차 · 10°", 10, 3),
    ("d1_0r", 1, "1일차 · 끝 0° (쐐기·교시 다시)", 0, 2),
    ("d2_0", 2, "2일차 · 0°", 0, 3),
    ("d2_15", 2, "2일차 · 15°", 15, 3),
    ("d2_5", 2, "2일차 · 5°", 5, 3),
    ("d2_0r", 2, "2일차 · 끝 0° (쐐기·교시 다시)", 0, 2),
]
KIND_LABEL = {"fill": "나선 채움", "outline": "외곽선 원"}
BLOCK_STEPS = [
    ("wedge", "쐐기 교체·고정 (경사 방향은 늘 같게), 판 옆에 경사 아래 표시 → 판 윗면에 폰 경사계 → [각도계] 칸"),
    ("teach", "[Bed Free ON] → [경사 2점 교시] (각도계 값 입력, 앞 변은 늘 같은 물리 변, 판 끝까지 짚기, "
              "저장 y) → [Bed Free OFF]"),
    ("probe", "[베드 평면 교정] 5지점 — 각 지점에서 반드시 내려가 종이가 걸릴 때 기록 → [교정값 읽기]"),
    ("verify", "[Bed Z 검증] 을 한 번 더 (5지점, 평면 맞춤 없이) → [검증값 읽기]. 평균 ±0.1 mm, 남은 기울기 "
               "0.2° 안이면 통과. 넘으면 [베드 평면 교정] 부터 다시"),
    ("approach", "[중간 위치 자동] → 노즐 홀더 옆면에 폰 경사계 → [노즐 각도계] 칸 (판에 수직이면 각도계 값과 같다)"),
    ("camera", "카메라 거치대: 인쇄 중심의 판 법선 위 약 30 cm, 폰 뒷면 경사계가 각도계 값 ±1° → [카메라 각도계] 칸"),
    ("air", "공중 확인: [원 그리기] 시작 높이 10, 자동 압출 끄고 끝까지 도는지"),
]
BLOCK_FIELDS = [("wedge_deg", "각도계", 6, "°"), ("probe_deg", "교정 각도", 7, "°"),
                ("residual_mm", "잔차", 6, "mm"), ("turn_deg", "좌표 회전", 6, "°"),
                ("verify_mean_mm", "검증 평균", 6, "mm"), ("verify_tilt_deg", "검증 기울기", 6, "°"),
                ("nozzle_deg", "노즐 각도계", 6, "°"), ("camera_deg", "카메라 각도계", 6, "°")]
PRINT_KEYS = ("start", "elapsed_min", "end", "run", "executed", "track_mm", "material",
              "photo", "photo_at", "photo5", "photo5_at", "note")
# 사진: 끝난 직후(30 초 안)와 5분 뒤. 두 장의 차이가 회복 중 흐름·판 위 미끄럼이다 (검증 A-8).
SHOTS = ("top", "top5")
SHOT_FLAG = {"top": "photo", "top5": "photo5"}
# [Bed Z 검증] 통과 기준 (검증 A-4). 평면 기울기 1° 오차면 가장자리 높이가 ±0.44 mm 어긋난다.
VERIFY_MEAN_OK_MM = 0.1
VERIFY_TILT_OK_DEG = 0.2
# [베드 평면 교정] 도 끝에 같은 기록 파일을 남긴다 (맞추기 전 값). 교정 시각 직후 이 초 안의 파일은
# 그 교정 자체의 기록이라 검증으로 치지 않는다.
VERIFY_MIN_GAP_S = 20


def print_kind(reps, rep):
    """블록의 rep 번째 장(1부터)이 무엇인지: 마지막 장 = 외곽선 원, 나머지 = 나선 채움."""
    return "outline" if int(rep) == int(reps) else "fill"

def _mix_section(day):
    """일차마다 따로 적는 배합 칸 (⚠️ 한 벌이면 2일차 값이 1일차를 덮는다, 검증 A-14)."""
    d = f"_d{day}"
    return (f"B{day}. {day}일차 배합 (분말 : 물 = 2 : 8 무게비, 그날 새로)", [
        (f"mix.moisture{d}", "수분 시료 약 5 g × 3개를 덜자마자 달아 '젖은 무게' 칸에 (105 °C 건조는 나중에)"),
        # 보관 방법이 하루 중 바뀌면 시작·끝 0° 차이(수화 드리프트)에 보관 효과가 섞인다.
        (f"mix.store{d}", "지퍼백에 담아 공기 빼고 실온 보관 (그날 내내 같은 방법)"),
        (f"mix.rest{d}", "약 30분 휴지 (그동안 C·D 진행) → 첫 블록 직전 슬럼프 시험 → '시작' 칸"),
        (f"mix.purge{d}", "배럴 퍼지 후 충전: 지퍼백 모서리 잘라 짜 넣기 (기포 최소화)"),
    ], [
        (f"powder_g{d}", "분말", 6, "g"), (f"water_g{d}", "물", 6, "g"),
        (f"mix_method{d}", "혼합 방법·시간", 16, ""), (f"room_c{d}", "실온", 5, "°C"),
        (f"paste_c{d}", "페이스트 온도", 5, "°C"),
        # 보고서가 밀도 = 무게 / 10 mL 로 쓴다 -> 빈 시린지 무게를 뺀 **페이스트만의** 무게.
        (f"density{d}_1", "10 mL 페이스트 무게(빈 시린지 뺀 값) ①", 6, "g"),
        (f"density{d}_2", "②", 6, "g"), (f"density{d}_3", "③", 6, "g"),
        # 슬럼프: 원통에 가득 채워 위를 고르고 똑바로 들어 30 초 뒤 가운데 높이 (보고서가 항복응력으로 바꾼다).
        (f"slump_start{d}", "슬럼프 뒤 높이: 시작", 6, "mm"), (f"slump_end{d}", "끝", 6, "mm"),
        (f"moist_wet{d}_1", "수분 시료 젖은 무게(접시 뺀 값) ①", 6, "g"), (f"moist_wet{d}_2", "②", 6, "g"),
        (f"moist_wet{d}_3", "③", 6, "g"),
        (f"moist_dry{d}_1", "건조 후(접시 뺀 값) ①", 6, "g"), (f"moist_dry{d}_2", "②", 6, "g"),
        (f"moist_dry{d}_3", "③", 6, "g"),
    ])


# (섹션 제목, [(체크 키, 문구)], [(입력 키, 라벨, 폭, 단위)])
SECTIONS_BEFORE = [
    ("A. 세션 전 측정 (로봇 없이 30분 · 논문 Table 1)", [
        ("prep.labels", "사진: 감자 분말 포장(제품명·제조사·원료), J1·J2 모터 라벨"),
        ("prep.camera", "카메라 거치대: 폰을 판 법선 방향으로 고정할 수 있게. 폰 경사계 앱 (카메라 앱 수평계 말고)"),
        ("prep.slump", "슬럼프 원통 (높이 약 100 mm 관, 안지름 50 mm 안팎), 자, 매끈한 판"),
    ], [
        ("nozzle_mm", "노즐 구멍 지름", 6, "mm"), ("barrel_mm", "배럴 안지름", 6, "mm"),
        ("pitch_mm", "리드 피치", 6, "mm/rev"), ("product", "분말 제품명", 18, ""),
        # 사진을 펼 때 쓴다. 교시된 판 크기로 펴면 세션마다 축척이 3~4% 달라진다 (검증 A-5).
        ("plate_w_mm", "판 실측 가로(좌→우)", 6, "mm"), ("plate_h_mm", "세로(앞→뒤)", 6, "mm"),
        ("wedge_0", "쐐기 0°", 5, "°"), ("wedge_5", "쐐기 5°", 5, "°"),
        ("wedge_10", "쐐기 10°", 5, "°"), ("wedge_15", "쐐기 15°", 5, "°"),
        ("wedge_20", "쐐기 20°", 5, "°"),
        ("slump_h0_mm", "슬럼프 원통 높이", 6, "mm"), ("slump_d_mm", "원통 안지름", 6, "mm"),
    ]),
    _mix_section(1),
    _mix_section(2),
    ("C. 기동 (전원 켤 때마다 · 꺼졌다 켜지면 교시 전부 다시)", [
        ("boot.zero", "영점 자세 맞추기 (표시 기준)"),
        ("boot.robot", "[Robot Launch] → 90초 안에 [Confirm]"),
        ("boot.moveit", "[MoveIt Launch]"),
        ("boot.extruder", "[Extruder Launch]"),
    ], []),
    ("D. 1일차 처음 15분: 10/5에 고친 것 현장 확인", [
        ("verify.align", "0° [경사 2점 교시] 저장 직전에 '노즐 어긋남 X° -> 0.00°' 줄이 나온다"),
        ("verify.material", "[원 그리기] 재료 칸에 potato_2to8 → 외곽선 원 1장 → 아래 [끝] 에서 재료 ✓"),
        ("verify.photo", "그 사진을 바로 분석 → 겹친 그림이 맞는지 (반사로 안 갈리면 조명부터)"),
    ], []),
    ("E. 1일차 0° 첫 블록 전: 유량·높이 정하기 (정한 값은 이틀 내내 안 바꾼다)", [
        ("rate.prime", "[Extruder 키보드] → 로 프라이밍, 노즐 끝까지 채우기"),
        ("rate.tune", "시험 인쇄 반복: 비드 폭 = 선 간격 W 가 될 때까지 rate, 눌리지도 끊기지도 않는 높이 H "
                      "(이 판들은 본 데이터가 아니다)"),
        ("rate.fix", "정한 값을 아래 칸에 적는다. 2일차도 같은 값"),
    ], [
        ("rate", "rate", 6, "steps/s"), ("hover", "높이 H", 5, "mm"),
        ("line_w", "선 간격 W", 5, "mm"), ("radius", "반지름 R", 5, "mm"),
        ("leadin_s", "기동 지연", 5, "초"),
    ]),
]
SECTIONS_AFTER = [
    ("끝나면", [
        ("end.d1", "1일차 끝: 끝 0° 블록 → 끝 슬럼프 시험 → 수분 시료 건조 시작 (105 °C, 항량까지)"),
        ("end.d2", "2일차 끝: 끝 0° 블록 → 끝 슬럼프 시험 → 수분 시료 건조 시작"),
        ("end.dry", "건조가 끝나면 마른 무게를 그날 배합 칸에"),
        ("end.photos", "장마다 사진 [바로] 가 있고, 외곽선 원은 사진 [5분 뒤] 도 있다"),
        ("end.reclick", "0° 블록 사진 6장은 모서리를 다시 찍어 한 번 더 [분석] (측정 반복성. 덮어쓰지 않고 쌓인다)"),
        ("end.report", "아래 [보고서 만들기] → report/ 폴더의 report.md 확인 (블록 모형·잡음·표·그림)"),
        ("end.claude", "Claude에게: \"스윕 끝났어, 정리해줘\" (FINDINGS·원고 빈칸 채우기)"),
    ], []),
]
PHOTO_RULES = (
    "사진 규칙\n"
    "  ⚠️ 판 모서리 4개가 전부 보여야 한다 (분석 도구가 이 네 점으로 사진을 편다)\n"
    "  · 카메라는 거치대에 고정: 인쇄 중심의 판 법선 위 약 30 cm, 폰 뒷면 경사계가 판 각도 ±1°.\n"
    "    손으로 비스듬히 찍으면 비드 높이만큼 한쪽으로 밀려 보인다 (20° 판을 수평으로 찍으면 0.55 mm)\n"
    "  · 사진 [바로] 는 인쇄가 끝나고 30 초 안에. 외곽선 원은 판을 그대로 두고 사진 [5분 뒤] 까지 찍고 닦는다\n"
    "  · 퍼진 빛, 반사가 카메라로 안 들어오는 각도. 판 위에 종이 깔지 말 것\n"
    "  · 같은 칸에 다시 올리면 옛 사진과 그 분석은 지우지 않고 .old 로 비켜 둔다 (분석은 다시)\n"
    "  · 자와 경사 아래 표시를 같이 두면 검산에 좋다\n\n"
    "문제가 생기면\n"
    "  · 압출이 안 멈춤 → [Extruder GUI] 정지 / [Extruder 키보드] 스페이스, 안 되면 노드 종료\n"
    "  · 실행 중 멈추기 → 터미널에서 Ctrl-C (창 닫지 말 것)\n"
    "  · '해가 시드에서 __° 이탈' → [중간 위치 자동] 다시\n"
    "  · 도달 검사 실패 → 평면 교정부터 확인, 그래도 안 되면 '도달 한계'로 기록 (결과다)\n"
    "  · 노즐이 박히거나 뜸 → [베드 평면 교정] 다시\n"
    "  · 흘러내림·붕괴 → 사진 찍고 기록 ('인쇄 가능 경사 상한', 결과다)"
)


# ─────────────────────────── 상태 (화면과 무관, 시험 가능) ───────────────────────────

def now_iso():
    return datetime.now().isoformat(timespec="seconds")


def new_print():
    p = {k: None for k in PRINT_KEYS}
    p.update(photo=False, photo5=False, note="")
    return p


def new_state(session_dir):
    blocks = {}
    for key, _day, _title, _ang, reps in PLAN:
        blocks[key] = {"steps": {k: False for k, _ in BLOCK_STEPS},
                       **{k: "" for k, *_ in BLOCK_FIELDS},
                       "prints": [new_print() for _ in range(reps)]}
    return {"version": 2, "session_dir": session_dir, "created": now_iso(),
            "mix_time": {"1": None, "2": None}, "fields": {}, "checks": {},
            "blocks": blocks, "memo": ""}


def load_state(session_dir):
    path = os.path.join(session_dir, STATE_NAME)
    with open(path, encoding="utf-8") as f:
        st = json.load(f)
    base = new_state(session_dir)          # 계획이 바뀌어도 빠진 칸을 채운다
    for k, v in base.items():
        st.setdefault(k, v)
    for key, blk in base["blocks"].items():
        cur = st["blocks"].setdefault(key, blk)
        if cur is blk:
            continue
        # 블록은 있는데 계획이 늘어난 경우: 새 단계·칸·장을 채운다 (있는 값은 그대로)
        for k, v in blk["steps"].items():
            cur.setdefault("steps", {}).setdefault(k, v)
        for k, *_ in BLOCK_FIELDS:
            cur.setdefault(k, "")
        prints = cur.setdefault("prints", [])
        for i, p in enumerate(blk["prints"]):
            if i < len(prints):
                for k, v in p.items():
                    prints[i].setdefault(k, v)
            else:
                prints.append(p)
    return st


def save_state(st):
    d = st["session_dir"]
    os.makedirs(d, exist_ok=True)
    path = os.path.join(d, STATE_NAME)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(st, f, ensure_ascii=False, indent=1)
    os.replace(tmp, path)
    export_csv(st, os.path.join(d, LOG_NAME))


def start_session(root=None, when=None, pointer=None):
    """오늘 날짜로 실험 폴더를 만든다 (이미 있으면 이어 쓴다)."""
    # 기본값은 **호출할 때** 모듈 값을 읽는다 (시험이 경로를 바꿔 끼울 수 있게).
    root = root or RECORDS_ROOT
    day = (when or datetime.now()).strftime("%Y%m%d")
    d = os.path.join(root, f"{day}_angle_sweep")
    os.makedirs(os.path.join(d, "photos"), exist_ok=True)
    if os.path.exists(os.path.join(d, STATE_NAME)):
        st = load_state(d)
    else:
        st = new_state(d)
        save_state(st)
    write_pointer(d, pointer)
    return st


def write_pointer(session_dir, pointer=None):
    pointer = pointer or POINTER_FILE
    os.makedirs(os.path.dirname(pointer), exist_ok=True)
    with open(pointer, "w", encoding="utf-8") as f:
        f.write(session_dir)


def read_pointer(pointer=None):
    pointer = pointer or POINTER_FILE
    try:
        with open(pointer, encoding="utf-8") as f:
            d = f.read().strip()
        return d if os.path.exists(os.path.join(d, STATE_NAME)) else None
    except OSError:
        return None


def parse_mix_time(text, today=None):
    """배합 시각 입력 'HH:MM' (오늘) 또는 'YYYY-MM-DD HH:MM' -> ISO. 못 읽으면 ValueError."""
    t = str(text or "").strip().replace("T", " ")
    for fmt in ("%Y-%m-%d %H:%M:%S", "%Y-%m-%d %H:%M"):
        try:
            return datetime.strptime(t, fmt).isoformat(timespec="seconds")
        except ValueError:
            pass
    m = re.fullmatch(r"(\d{1,2}):(\d{2})", t)
    if m and int(m.group(1)) < 24 and int(m.group(2)) < 60:
        d = today or datetime.now()
        return d.replace(hour=int(m.group(1)), minute=int(m.group(2)), second=0,
                         microsecond=0).isoformat(timespec="seconds")
    raise ValueError(f"배합 시각을 못 읽었습니다: '{text}' (예: 09:40 또는 2026-11-06 09:40)")


def recompute_elapsed(st, day):
    """그날 배합 시각이 바뀌면 이미 시작한 장들의 경과 시간도 다시 낸다 -> 고친 장 수."""
    mix = st.get("mix_time", {}).get(str(day))
    n = 0
    for key, d, *_ in PLAN:
        if d != int(day) or key not in st.get("blocks", {}):
            continue
        for p in st["blocks"][key]["prints"]:
            if p.get("start"):
                p["elapsed_min"] = elapsed_min(mix, p["start"])
                n += 1
    return n


def elapsed_min(mix_iso, at_iso):
    if not mix_iso or not at_iso:
        return None
    dt = datetime.fromisoformat(at_iso) - datetime.fromisoformat(mix_iso)
    return round(dt.total_seconds() / 60.0, 1)


def parse_run_info(path):
    """draw_circle 의 *_circle_info.txt -> 실행·추종오차·재료·각도."""
    d = {"executed": None, "track_mm": None, "material": None, "angle_input": None}
    try:
        text = open(path, encoding="utf-8").read()
    except OSError:
        return d
    m = re.search(r"실행\s*:\s*(예|아니오)", text)
    if m:
        d["executed"] = (m.group(1) == "예")
    m = re.search(r"^평균\s*:\s*([\d.]+)\s*mm", text, re.M)
    if m:
        d["track_mm"] = float(m.group(1))
    m = re.search(r"재료\s*:\s*(.+)", text)
    if m:
        mat = m.group(1).strip()
        d["material"] = None if mat in ("", "(미기록)") else mat
    m = re.search(r"판 각도\s*:\s*입력\s*([-\d.]+)", text)
    if m:
        d["angle_input"] = float(m.group(1))
    return d


def _stamp_of(path):
    m = re.match(r"(\d{8}_\d{6})_circle_info\.txt$", os.path.basename(path))
    return m.group(1) if m else None


def find_run_after(start_iso, runs_dir=RUNS_DIR, slack_s=120):
    """[시작] 시각 이후(여유 slack_s 초) 가장 최근 런. 없으면 None."""
    t0 = datetime.fromisoformat(start_iso).timestamp() - slack_s if start_iso else 0
    best = None
    for p in glob.glob(os.path.join(runs_dir, "*_circle_info.txt")):
        stamp = _stamp_of(p)
        if not stamp:
            continue
        ts = datetime.strptime(stamp, "%Y%m%d_%H%M%S").timestamp()
        if ts >= t0 and (best is None or ts > best[0]):
            best = (ts, stamp, p)
    if best is None:
        return None
    info = parse_run_info(best[2])
    info["run"] = best[1]
    return info


def run_used_elsewhere(st, run, block, rep):
    """이 런이 다른 장에 이미 연결돼 있으면 '블록 N장' 을 돌려준다 (중복 연결 방지).

    ⚠️ (2026-10-06) [시작] 안 누른 장에서 [끝] 을 누르면 가장 최근 런이 붙어서,
       같은 인쇄가 두 장으로 세어졌다 (웹 시험이 잡음).
    """
    for k, b in st.get("blocks", {}).items():
        for i, p in enumerate(b.get("prints", []), start=1):
            if p.get("run") == run and not (k == block and i == int(rep)):
                return f"{k} {i}장"
    return None


def photo_base(key, rep, shot="top"):
    return f"{key}_{rep}_{shot}"


def find_photo(session_dir, key, rep, shot="top"):
    base = photo_base(key, rep, shot)
    for p in sorted(glob.glob(os.path.join(session_dir, "photos", base + ".*"))):
        if os.path.splitext(p)[1].lower() in (".jpg", ".jpeg", ".png"):
            return p
    return None


def retire_photo(session_dir, key, rep, shot="top"):
    """같은 칸에 사진을 다시 올리기 전에: 옛 사진과 그 분석 파일을 지우지 않고 '.oldN' 으로 비켜 둔다.

    ⚠️ (2026-10-25, 검증 A-8) 전에는 같은 확장자면 백업 없이 덮어썼다. 분석(_extrusion.json)도
       옛 사진의 모서리 좌표를 들고 남아, 새 사진과 짝이 안 맞는 지표가 보고서에 들어갈 수 있었다.
    """
    base = os.path.join(session_dir, "photos", photo_base(key, rep, shot))
    olds = glob.glob(glob.escape(base) + ".*") + glob.glob(glob.escape(base) + "_*")
    olds = [p for p in olds if not re.search(r"\.old\d+$", p)]
    if not olds:
        return []
    n = 1
    while any(os.path.exists(f"{p}.old{n}") for p in olds):
        n += 1
    moved = []
    for p in sorted(olds):
        os.replace(p, f"{p}.old{n}")
        moved.append(f"{p}.old{n}")
    return moved


def export_csv(st, path):
    plan = {k: (day, ang, reps) for k, day, _t, ang, reps in PLAN}
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["block", "day", "angle_nominal", "kind_plan", "wedge_deg", "probe_deg",
                    "residual_mm", "turn_deg", "verify_mean_mm", "verify_tilt_deg", "nozzle_deg",
                    "camera_deg", "rep", "start", "elapsed_min", "end", "run", "executed",
                    "track_mean_mm", "material", "photo_file", "photo_taken", "photo_at",
                    "photo5_file", "photo5_taken", "photo5_at", "note"])
        for key, blk in st["blocks"].items():
            day, ang, reps = plan.get(key, ("", "", None))
            for i, p in enumerate(blk["prints"], start=1):
                w.writerow([key, day, ang, print_kind(reps, i) if reps else "",
                            *(blk.get(k, "") for k in ("wedge_deg", "probe_deg", "residual_mm",
                                                         "turn_deg", "verify_mean_mm",
                                                         "verify_tilt_deg", "nozzle_deg",
                                                         "camera_deg")),
                            i, p.get("start") or "",
                            "" if p.get("elapsed_min") is None else p["elapsed_min"],
                            p.get("end") or "", p.get("run") or "",
                            "" if p.get("executed") is None else p["executed"],
                            "" if p.get("track_mm") is None else p["track_mm"],
                            p.get("material") or "", photo_base(key, i) + ".jpg",
                            bool(p.get("photo")), p.get("photo_at") or "",
                            photo_base(key, i, "top5") + ".jpg", bool(p.get("photo5")),
                            p.get("photo5_at") or "", p.get("note") or ""])


def read_probe_result(config_path=None):
    """활성 베드 설정에서 교정 결과 -> {probe_deg, residual_mm, turn_deg, source}."""
    sys.path.insert(0, os.path.join(CUBEMARS, "scripts"))
    import yaml
    if config_path is None:
        import bed_config_io
        config_path, _ = bed_config_io.resolve_config(None, None)
    with open(config_path, encoding="utf-8") as f:
        cfg = yaml.safe_load(f) or {}           # 읽기만 한다 (쓰기는 bed_config_io 전용)
    cal = ((cfg.get("bed") or {}).get("calibration") or {})
    fit = cal.get("plane_fit") or {}
    return {"probe_deg": cal.get("tilt_deg"), "residual_mm": fit.get("residual_rms_mm"),
            "turn_deg": fit.get("frame_turn_deg"), "fit_at": fit.get("at"),
            "source": cal.get("tilt_source"), "config": config_path}


def analysis_args(st, key, rep):
    """사진 분석에 넘길 인자 (웹·Tk 같게): 판 실측, 0° 블록 아래 = 뒤, 외곽선 원 선폭 = 선 간격 W."""
    def pos(v):
        try:
            x = float(str(v).strip())
            return x if x > 0 else None
        except (TypeError, ValueError):
            return None
    f = st.get("fields", {})
    args = []
    pw, ph = pos(f.get("plate_w_mm")), pos(f.get("plate_h_mm"))
    if pw and ph:
        args += ["--width-mm", f"{pw:g}", "--height-mm", f"{ph:g}"]     # 판 실측으로 편다 (검증 A-5)
    plan = {k: (a, r) for k, _d, _t, a, r in PLAN}
    if key in plan and plan[key][0] == 0:
        # 0° 판은 '아래'가 정해져 있지 않아 등록마다 뒤집힐 수 있다 -> 늘 뒤쪽 (검증 A-14).
        # 보고서가 경사 블록의 실제 아래 방향과 맞춘다.
        args += ["--downhill", "back"]
    w = pos(f.get("line_w"))
    if key in plan and print_kind(plan[key][1], rep) == "outline" and w:
        # 외곽선 원 런의 info 에는 선폭이 없어 3.5 로 그린다 -> 실제 선 간격으로
        args += ["--line-width", f"{w:g}"]
    return args


def parse_verify_file(path):
    """verify_bed_z.py 의 bed_z_verify_*.txt -> [(u, v, n)] mm (n = 종이가 걸린 높이)."""
    pts = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            m = re.match(r"\S+\tu=([-\d.]+)\tv=([-\d.]+)\tn=([-+\d.]+)", line)
            if m:
                pts.append(tuple(float(x) for x in m.groups()))
    return pts


def verify_summary(pts):
    """지점들 -> 평균 높이와 평면 맞춤의 남은 기울기 (기록 파일에는 지점만 있고 기울기는 없다)."""
    import math
    import numpy as np
    a = np.array(pts, dtype=float)
    out = {"verify_mean_mm": float(a[:, 2].mean()), "points": len(a)}
    A = np.column_stack([a[:, 0], a[:, 1], np.ones(len(a))])
    if len(a) >= 3 and np.linalg.matrix_rank(A) == 3:
        coef, *_ = np.linalg.lstsq(A, a[:, 2], rcond=None)
        out.update(tilt_u_deg=math.degrees(math.atan(coef[0])),
                   tilt_v_deg=math.degrees(math.atan(coef[1])),
                   verify_tilt_deg=math.degrees(math.atan(math.hypot(coef[0], coef[1]))),
                   rms_mm=float(np.sqrt(np.mean((a[:, 2] - A @ coef) ** 2))))
    return out


def read_verify_result(after_iso=None, root=None, min_gap_s=VERIFY_MIN_GAP_S):
    """[베드 평면 교정] 뒤에 돌린 [Bed Z 검증] 기록 중 가장 최근 것 -> 요약 (없으면 None)."""
    root = root or RECORDS_ROOT
    t0 = datetime.fromisoformat(after_iso).timestamp() + min_gap_s if after_iso else None
    best = None
    for p in glob.glob(os.path.join(root, "bed_z_verify_*.txt")):
        m = re.search(r"bed_z_verify_(\d{8}_\d{6})\.txt$", p)
        if not m:
            continue
        ts = datetime.strptime(m.group(1), "%Y%m%d_%H%M%S").timestamp()
        if (t0 is None or ts >= t0) and (best is None or ts > best[0]):
            best = (ts, p)
    if best is None:
        return None
    pts = parse_verify_file(best[1])
    if not pts:
        raise ValueError(f"검증 기록에 지점이 없습니다: {best[1]}")
    out = verify_summary(pts)
    out.update(file=best[1], at=datetime.fromtimestamp(best[0]).isoformat(timespec="seconds"))
    out["ok"] = (abs(out["verify_mean_mm"]) <= VERIFY_MEAN_OK_MM
                 and out.get("verify_tilt_deg") is not None
                 and out["verify_tilt_deg"] <= VERIFY_TILT_OK_DEG)
    return out


# ─────────────────────────── 화면 ───────────────────────────

def open_path(path):
    try:
        subprocess.Popen(["xdg-open", path], stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL)
    except OSError:
        pass


def open_in_terminal(title, command):
    script = (f'cd "{HOME}"\n{command}\nstatus=$?\necho\n'
              'echo "[체크리스트] 종료 코드: ${status} (0=정상). 이 창은 닫아도 됩니다"\nexec bash')
    for term in (["gnome-terminal", "--title", title, "--", "bash", "-lc", script],
                 ["xterm", "-T", title, "-e", "bash", "-lc", script]):
        if shutil.which(term[0]):
            subprocess.Popen(term, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return True
    return False


def make_app():
    """창을 만들어 돌려준다 (mainloop 는 안 돈다 — 시험에서 만들고 바로 닫을 수 있게)."""
    import tkinter as tk
    from tkinter import messagebox

    class App(tk.Tk):
        def __init__(self):
            super().__init__()
            self.title("경사각 스윕 체크리스트")
            self.geometry("1010x860")
            self.st = None
            self.vars = []            # GC 방지
            self._save_job = None
            self.elapsed_labels = []  # (label, day)
            d = read_pointer()
            if d:
                self.st = load_state(d)
            self._build()
            self._tick()
            # 웹 체크리스트와 동시에 쓰면 이 창이 메모리 상태를 통째로 저장해 웹 변경을 덮는다.
            import socket
            try:
                with socket.create_connection(("127.0.0.1", 8765), timeout=0.3):
                    self.after(300, lambda: messagebox.showwarning(
                        "웹 체크리스트 켜져 있음",
                        "웹 체크리스트(브라우저)가 켜져 있습니다.\n"
                        "둘을 같이 쓰면 기록이 덮어써질 수 있으니 한쪽만 쓰세요.\n"
                        "(바탕화면 아이콘은 이제 웹을 엽니다)"))
            except OSError:
                pass

        # ── 공통 ──
        def _schedule_save(self):
            if self.st is None:
                return
            if self._save_job:
                self.after_cancel(self._save_job)
            self._save_job = self.after(300, self._save_now)

        def _save_now(self):
            self._save_job = None
            try:
                save_state(self.st)
                self.status.config(text=f"자동 저장 {datetime.now():%H:%M:%S} → "
                                        f"{os.path.relpath(self.st['session_dir'], HOME)}/",
                                   fg="#1e8449")
            except Exception as exc:                   # noqa: BLE001
                self.status.config(text=f"저장 실패: {exc}", fg="#c0392b")

        def _need_session(self):
            if self.st is None:
                messagebox.showinfo("세션 없음", "위의 [세션 시작] 을 먼저 누르세요.\n"
                                                "오늘 날짜로 실험 폴더를 만듭니다.")
                return False
            return True

        def _bool(self, parent, getter, setter, text, **grid):
            var = tk.BooleanVar(value=bool(getter()))
            self.vars.append(var)

            def changed():
                if not self._need_session():
                    var.set(False)
                    return
                setter(var.get())
                self._schedule_save()
            cb = tk.Checkbutton(parent, text=text, variable=var, command=changed,
                                anchor="w", justify="left", wraplength=780)
            return cb, var

        def _entry(self, parent, getter, setter, width):
            var = tk.StringVar(value=getter() or "")
            self.vars.append(var)

            def changed(*_):
                if self.st is None:
                    return
                setter(var.get())
                self._schedule_save()
            var.trace_add("write", changed)
            return tk.Entry(parent, textvariable=var, width=width), var

        # ── 구성 ──
        def _build(self):
            top = tk.Frame(self, padx=10, pady=6)
            top.pack(fill="x")
            tk.Label(top, text="경사각 스윕", font=("sans", 14, "bold"),
                     fg="#1a5276").pack(side="left")
            self.sess_lbl = tk.Label(top, text="", fg="#555")
            self.sess_lbl.pack(side="left", padx=12)
            tk.Button(top, text="세션 시작 / 이어하기", command=self._start).pack(side="right")
            self.ontop = tk.BooleanVar(value=False)
            tk.Checkbutton(top, text="항상 위", variable=self.ontop,
                           command=lambda: self.attributes("-topmost", self.ontop.get())
                           ).pack(side="right", padx=8)

            mix = tk.Frame(self, padx=10)
            mix.pack(fill="x")
            for day in ("1", "2"):
                tk.Label(mix, text=f"{day}일차 배합 완료:", font=("sans", 10, "bold")
                         ).pack(side="left")
                lbl = tk.Label(mix, text="", width=22, anchor="w", fg="#1a5276")
                lbl.pack(side="left")
                tk.Button(mix, text="지금으로", command=lambda d=day: self._set_mix(d)
                          ).pack(side="left", padx=(0, 18))
                self.elapsed_labels.append((lbl, day))

            outer = tk.Frame(self)
            outer.pack(fill="both", expand=True)
            canvas = tk.Canvas(outer, highlightthickness=0)
            sb = tk.Scrollbar(outer, orient="vertical", command=canvas.yview)
            self.body = tk.Frame(canvas, padx=10)
            self.body.bind("<Configure>",
                           lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
            canvas.create_window((0, 0), window=self.body, anchor="nw")
            canvas.configure(yscrollcommand=sb.set)
            canvas.pack(side="left", fill="both", expand=True)
            sb.pack(side="right", fill="y")
            canvas.bind_all("<Button-4>", lambda e: canvas.yview_scroll(-3, "units"))
            canvas.bind_all("<Button-5>", lambda e: canvas.yview_scroll(3, "units"))

            bottom = tk.Frame(self, padx=10, pady=4)
            bottom.pack(fill="x")
            self.status = tk.Label(bottom, text="", anchor="w", fg="#666")
            self.status.pack(side="left")
            tk.Button(bottom, text="전체 체크리스트", command=lambda: open_path(CHECKLIST_MD)
                      ).pack(side="right")
            tk.Button(bottom, text="보고서 만들기", command=self._make_report
                      ).pack(side="right", padx=4)
            tk.Button(bottom, text="기록표(CSV)", command=self._open_log).pack(side="right", padx=4)
            tk.Button(bottom, text="사진 폴더", command=self._open_photos).pack(side="right")
            self._fill_body()

        def _fill_body(self):
            for w in self.body.winfo_children():
                w.destroy()
            self.vars.clear()
            st = self.st
            self.sess_lbl.config(text=(os.path.relpath(st["session_dir"], HOME) + "/"
                                       if st else "세션 없음 — [세션 시작] 을 누르세요"))
            for title, checks, fields in SECTIONS_BEFORE:
                self._section(title, checks, fields)
            for key, day, title, ang, reps in PLAN:
                self._block(key, day, title, ang, reps)
            for title, checks, fields in SECTIONS_AFTER:
                self._section(title, checks, fields)
            tk.Label(self.body, text=PHOTO_RULES, justify="left", anchor="w", fg="#444",
                     font=("sans", 9)).pack(fill="x", pady=(12, 4))
            tk.Label(self.body, text="메모 (문제·관찰 — 자동 저장)", font=("sans", 10, "bold"),
                     anchor="w").pack(fill="x", pady=(8, 0))
            self.memo = tk.Text(self.body, width=110, height=5)
            self.memo.pack(fill="x", pady=(0, 16))
            if st:
                self.memo.insert("1.0", st.get("memo", ""))

            def memo_changed(_e):
                if self.st is not None:
                    self.st["memo"] = self.memo.get("1.0", "end-1c")
                    self._schedule_save()
            self.memo.bind("<KeyRelease>", memo_changed)
            self._refresh_mix()

        def _section(self, title, checks, fields):
            st = self.st
            f = tk.LabelFrame(self.body, text=title, font=("sans", 11, "bold"),
                              fg="#1a5276", padx=8, pady=4)
            f.pack(fill="x", pady=(8, 2))
            for key, text in checks:
                cb, _ = self._bool(
                    f, lambda k=key: (st or {}).get("checks", {}).get(k, False),
                    lambda v, k=key: self.st["checks"].__setitem__(k, v), text)
                cb.pack(anchor="w")
            if fields:
                row = tk.Frame(f)
                row.pack(anchor="w", pady=(2, 0))
                for i, (key, label, width, unit) in enumerate(fields):
                    if i and i % 5 == 0:
                        row = tk.Frame(f)
                        row.pack(anchor="w")
                    tk.Label(row, text=label).pack(side="left")
                    e, _ = self._entry(
                        row, lambda k=key: (st or {}).get("fields", {}).get(k, ""),
                        lambda v, k=key: self.st["fields"].__setitem__(k, v), width)
                    e.pack(side="left", padx=(2, 1))
                    tk.Label(row, text=unit, fg="#777").pack(side="left", padx=(0, 10))

        def _block(self, key, day, title, ang, reps):
            st = self.st
            blk = (st or {}).get("blocks", {}).get(key) if st else None
            f = tk.LabelFrame(self.body, text=title, font=("sans", 11, "bold"),
                              fg="#7d3c98", padx=8, pady=4)
            f.pack(fill="x", pady=(10, 2))
            for skey, text in BLOCK_STEPS:
                cb, _ = self._bool(
                    f, lambda s=skey: bool(blk and blk["steps"].get(s)),
                    lambda v, s=skey: self.st["blocks"][key]["steps"].__setitem__(s, v), text)
                cb.pack(anchor="w")
            evars = {}
            row = None
            for j, (fkey, label, width, unit) in enumerate(BLOCK_FIELDS):
                if j % 4 == 0:
                    row = tk.Frame(f)
                    row.pack(anchor="w", pady=(2, 2))
                tk.Label(row, text=label).pack(side="left")
                e, var = self._entry(
                    row, lambda k=fkey: (blk or {}).get(k, ""),
                    lambda v, k=fkey: self.st["blocks"][key].__setitem__(k, v), width)
                e.pack(side="left", padx=(2, 1))
                tk.Label(row, text=unit, fg="#777").pack(side="left", padx=(0, 8))
                evars[fkey] = var
                if fkey == "turn_deg":
                    tk.Button(row, text="교정값 읽기", command=lambda: self._read_probe(key, evars)
                              ).pack(side="left", padx=6)
                elif fkey == "verify_tilt_deg":
                    tk.Button(row, text="검증값 읽기", command=lambda: self._read_verify(key, evars)
                              ).pack(side="left", padx=6)
            for i in range(reps):
                self._print_row(f, key, day, i, reps)

        def _print_row(self, parent, key, day, i, reps):
            st = self.st
            rep = i + 1
            p = (st["blocks"][key]["prints"][i] if st else new_print())
            kind = print_kind(reps, rep)
            row = tk.Frame(parent)
            row.pack(anchor="w", pady=1)
            tk.Label(row, text=f"{rep}장", width=4, font=("sans", 10, "bold")).pack(side="left")
            tk.Label(row, text=KIND_LABEL[kind], width=8, anchor="w",
                     fg="#7d3c98" if kind == "outline" else "#555").pack(side="left")
            start_lbl = tk.Label(row, text="", width=13, anchor="w")
            run_lbl = tk.Label(row, text="", width=40, anchor="w")

            def show():
                s = p.get("start")
                start_lbl.config(text=(f"{s[11:16]} (+{p['elapsed_min']:.0f}분)"
                                       if s and p.get("elapsed_min") is not None else
                                       (s[11:16] if s else "")))
                if p.get("run"):
                    # 화면에는 런 시각만 짧게 (전체 스탬프는 기록표 CSV 에 남는다)
                    r = p["run"]
                    hhmmss = f"{r[9:11]}:{r[11:13]}:{r[13:15]}" if len(r) >= 15 else r
                    ok = "✓" if p.get("executed") else "⚠실행 안 됨"
                    tr = f" {p['track_mm']:.3f}mm" if p.get("track_mm") is not None else ""
                    mat = " · 재료 ✓" if p.get("material") else " · ⚠재료 없음"
                    run_lbl.config(text=f"런 {hhmmss} {ok}{tr}{mat}",
                                   fg="#1e8449" if (p.get("executed") and p.get("material"))
                                   else "#c0392b")
                else:
                    run_lbl.config(text="", fg="#000")

            def press_start():
                if not self._need_session():
                    return
                if p.get("start") and not messagebox.askyesno(
                        "다시 시작", f"{key} {rep}장은 이미 시작 시각이 있습니다. 덮어쓸까요?"):
                    return
                p["start"] = now_iso()
                p["elapsed_min"] = elapsed_min(self.st["mix_time"].get(str(day)), p["start"])
                if p["elapsed_min"] is None:
                    self.status.config(text=f"⚠ {day}일차 배합 시각이 없어 경과 시간을 못 냈습니다 "
                                            "(위 [지금으로] 또는 나중에 메모)", fg="#c0392b")
                show()
                self._schedule_save()

            def press_end():
                if not self._need_session():
                    return
                if not p.get("start"):
                    messagebox.showinfo("시작 먼저", "이 장은 [시작] 을 안 눌렀습니다.\n"
                                                    "[시작] 을 누르고 인쇄한 뒤 [끝] 을 누르세요.")
                    return
                info = find_run_after(p.get("start"))
                if info is None:
                    messagebox.showwarning("런 못 찾음",
                                           "시작 이후의 원 그리기 런이 run_logs 에 없습니다.\n"
                                           "인쇄가 끝났는지, [원 그리기]로 찍었는지 확인하세요.")
                    return
                other = run_used_elsewhere(self.st, info["run"], key, rep)
                if other:
                    messagebox.showwarning("이미 연결된 런",
                                           f"런 {info['run']} 은 이미 {other} 에 연결돼 있습니다.\n"
                                           "이 장의 인쇄가 끝났는지 확인하세요.")
                    return
                p.update({k: info[k] for k in ("run", "executed", "track_mm", "material")})
                p["end"] = now_iso()
                show()
                self._schedule_save()
                if not info.get("material"):
                    messagebox.showwarning(
                        "재료 미기록",
                        f"런 {info['run']} 에 재료 태그가 없습니다.\n"
                        "다음 장부터 [원 그리기] 창의 재료 칸에 potato_2to8 을 넣으세요.\n"
                        "(이 장은 메모에 재료를 적어두세요)")

            def press_analyze(shot="top"):
                if not self._need_session():
                    return
                photo = find_photo(self.st["session_dir"], key, rep, shot)
                if not photo:
                    messagebox.showinfo(
                        "사진 없음",
                        f"photos/ 폴더에 {photo_base(key, rep, shot)}.jpg 가 없습니다.\n"
                        "사진을 그 이름으로 넣은 뒤 다시 누르세요.")
                    return
                if not p.get("run"):
                    messagebox.showinfo("런 없음", "먼저 [끝] 을 눌러 런을 연결하세요.")
                    return
                cmd = (f'cd "{CUBEMARS}" && python3 scripts/photo_extrusion_map.py '
                       f'{shlex.quote(photo)} --run {shlex.quote(p["run"])} '
                       f'--tag rep={rep},block={key},shot={shot} '
                       + " ".join(shlex.quote(a) for a in analysis_args(self.st, key, rep)))
                if not open_in_terminal(f"분석 {key} {rep}장 {shot}", cmd):
                    messagebox.showerror("터미널 없음", cmd)

            tk.Button(row, text="시작", command=press_start).pack(side="left")
            start_lbl.pack(side="left", padx=4)
            tk.Button(row, text="끝 (런 연결)", command=press_end).pack(side="left")
            run_lbl.pack(side="left", padx=4)
            cb, _ = self._bool(row, lambda: p.get("photo"),
                               lambda v: p.__setitem__("photo", v), "사진")
            cb.pack(side="left")
            tk.Label(row, text=f"{photo_base(key, rep)}.jpg", fg="#777",
                     font=("sans", 8)).pack(side="left")
            cb, _ = self._bool(row, lambda: p.get("photo5"),
                               lambda v: p.__setitem__("photo5", v),
                               "5분 뒤" + (" (꼭)" if kind == "outline" else ""))
            cb.pack(side="left")
            tk.Button(row, text="분석", command=press_analyze).pack(side="left", padx=4)
            tk.Button(row, text="분석 5분", command=lambda: press_analyze("top5")).pack(side="left")
            e, _ = self._entry(row, lambda: p.get("note"),
                               lambda v: p.__setitem__("note", v), 12)
            e.pack(side="left")
            show()

        # ── 동작 ──
        def _start(self):
            if self.st is not None and not messagebox.askyesno(
                    "세션", f"지금 세션: {os.path.relpath(self.st['session_dir'], HOME)}\n\n"
                           "오늘 날짜 폴더로 시작(있으면 이어하기)할까요?\n"
                           "2일차라면 [아니오] 를 누르고 그대로 이어서 쓰세요."):
                return
            self.st = start_session()
            self._fill_body()
            self._save_now()

        def _set_mix(self, day):
            if not self._need_session():
                return
            cur = self.st["mix_time"].get(day)
            if cur and not messagebox.askyesno("배합 시각", f"{day}일차 배합 시각 {cur[11:16]} 을 "
                                                          "지금으로 바꿀까요?"):
                return
            self.st["mix_time"][day] = now_iso()
            recompute_elapsed(self.st, day)
            self._refresh_mix()
            self._schedule_save()

        def _refresh_mix(self):
            for lbl, day in self.elapsed_labels:
                t = (self.st or {}).get("mix_time", {}).get(day) if self.st else None
                if t:
                    lbl.config(text=f"{t[11:16]}  (경과 {elapsed_min(t, now_iso()):.0f}분)")
                else:
                    lbl.config(text="—")

        def _tick(self):
            self._refresh_mix()
            self.after(30000, self._tick)

        def _read_probe(self, key, evars):
            if not self._need_session():
                return
            try:
                r = read_probe_result()
            except Exception as exc:                   # noqa: BLE001
                messagebox.showerror("읽기 실패", str(exc))
                return
            if r.get("source") != "probed":
                if not messagebox.askyesno(
                        "평면 교정 안 됨?",
                        f"활성 베드 설정의 각도 출처가 '{r.get('source')}' 입니다 (probed 아님).\n"
                        "[베드 평면 교정] 을 아직 안 한 것 같습니다. 그래도 읽을까요?"):
                    return
            for k in ("probe_deg", "residual_mm", "turn_deg"):
                if r.get(k) is not None:
                    evars[k].set(f"{float(r[k]):.3f}")
            self.status.config(text=f"교정값 읽음 ({r.get('fit_at') or '시각 없음'}) ← "
                                    f"{os.path.basename(r['config'])}", fg="#1e8449")

        def _read_verify(self, key, evars):
            if not self._need_session():
                return
            try:
                fit_at = read_probe_result().get("fit_at")
                r = read_verify_result(fit_at) if fit_at else None
            except Exception as exc:                   # noqa: BLE001
                messagebox.showerror("읽기 실패", str(exc))
                return
            if r is None:
                messagebox.showinfo("검증 기록 없음", "[베드 평면 교정] 뒤에 돌린 [Bed Z 검증] 기록이 없습니다.\n"
                                                    "[Bed Z 검증] 을 5지점 돌린 뒤 다시 누르세요.")
                return
            evars["verify_mean_mm"].set(f"{r['verify_mean_mm']:+.3f}")
            if r.get("verify_tilt_deg") is not None:
                evars["verify_tilt_deg"].set(f"{r['verify_tilt_deg']:.3f}")
            self.status.config(text=f"검증값 읽음 ({r['at']}) " + ("통과" if r["ok"] else
                                    "⚠ 기준 밖 — [베드 평면 교정] 부터 다시"),
                               fg="#1e8449" if r["ok"] else "#c0392b")

        def _make_report(self):
            """sweep_paper_report.py 를 새 터미널에서 돌린다 (로봇 무관, 파일만 읽음)."""
            if not self._need_session():
                return
            self._save_now()
            sd = self.st["session_dir"]
            cmd = (f'cd "{CUBEMARS}" && python3 scripts/sweep_paper_report.py {shlex.quote(sd)} '
                   f'&& xdg-open {shlex.quote(os.path.join(sd, "report"))}')
            if not open_in_terminal("스윕 보고서", cmd):
                messagebox.showerror("터미널 없음", cmd)

        def _open_log(self):
            if self._need_session():
                self._save_now()
                open_path(os.path.join(self.st["session_dir"], LOG_NAME))

        def _open_photos(self):
            if self._need_session():
                open_path(os.path.join(self.st["session_dir"], "photos"))

    return App()


def main():
    make_app().mainloop()


if __name__ == "__main__":
    main()
