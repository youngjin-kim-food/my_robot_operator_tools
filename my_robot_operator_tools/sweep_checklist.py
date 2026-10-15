#!/usr/bin/env python3
"""경사각 스윕 현장 체크리스트 위젯 (2026-10-05).

바탕화면 아이콘 [경사스윕 체크리스트] 로 연다. 원본 문서:
~/experiment_records/paper_notes/20261001_angle_sweep_checklist.md (바탕화면에도 사본)

하는 일:
  - 체크박스로 진행 상황 표시 (껐다 켜도 유지)
  - 인쇄마다 [시작] = 시각·배합 후 경과 시간 기록, [끝] = 방금 런을 run_logs 에서 찾아
    런 번호·실행 여부·추종오차·재료 태그를 붙인다 (재료가 비면 경고)
  - [교정값 읽기] = 활성 베드 설정에서 프로브 교정 결과(각도·잔차·회전)를 가져온다
  - [분석] = 그 장의 사진을 photo_extrusion_map.py 로 연다
  - 기록은 실험 폴더 ~/experiment_records/<날짜>_angle_sweep/ 에 자동 저장
    (sweep_state.json, sweep_log.csv). 해수부 과제 원천자료라 지우지 말 것.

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

# (키, 일차, 제목, 공칭 각도, 장 수)
PLAN = [
    ("d1_0", 1, "1일차 · 0° 본 인쇄 (유량·높이 정한 뒤)", 0, 3),
    ("d1_20", 1, "1일차 · 20°", 20, 3),
    ("d1_0r", 1, "1일차 · 0° 재측정 (수화 드리프트)", 0, 2),
    ("d2_0", 2, "2일차 · 0° 기준 확인", 0, 1),
    ("d2_5", 2, "2일차 · 5°", 5, 3),
    ("d2_10", 2, "2일차 · 10°", 10, 3),
    ("d2_15", 2, "2일차 · 15°", 15, 3),
    ("d2_0r", 2, "2일차 · 0° 재측정 (수화 드리프트)", 0, 2),
]
BLOCK_STEPS = [
    ("wedge", "쐐기 교체·고정, 판 옆에 경사 아래 표시"),
    ("teach", "[Bed Free ON] → [경사 2점 교시] (각도계 값 입력, 판 끝까지 짚기, 저장 y) → [Bed Free OFF]"),
    ("probe", "[베드 평면 교정] 5지점 — 각 지점에서 반드시 내려가 종이가 걸릴 때 기록"),
    ("approach", "[중간 위치 자동]"),
    ("air", "공중 확인: [원 그리기] 시작 높이 10, 자동 압출 끄고 끝까지 도는지"),
]
BLOCK_FIELDS = [("wedge_deg", "각도계", 6, "°"), ("probe_deg", "교정 각도", 7, "°"),
                ("residual_mm", "잔차", 6, "mm"), ("turn_deg", "좌표 회전", 6, "°")]
PRINT_KEYS = ("start", "elapsed_min", "run", "executed", "track_mm", "material",
              "photo", "note")

# (섹션 제목, [(체크 키, 문구)], [(입력 키, 라벨, 폭, 단위)])
SECTIONS_BEFORE = [
    ("A. 세션 전 측정 (로봇 없이 30분 · 논문 Table 1)", [
        ("prep.labels", "사진: 감자 분말 포장(제품명·제조사·원료), J1·J2 모터 라벨"),
    ], [
        ("nozzle_mm", "노즐 구멍 지름", 6, "mm"), ("barrel_mm", "배럴 안지름", 6, "mm"),
        ("pitch_mm", "리드 피치", 6, "mm/rev"), ("product", "분말 제품명", 18, ""),
        ("wedge_0", "쐐기 0°", 5, "°"), ("wedge_5", "쐐기 5°", 5, "°"),
        ("wedge_10", "쐐기 10°", 5, "°"), ("wedge_15", "쐐기 15°", 5, "°"),
        ("wedge_20", "쐐기 20°", 5, "°"),
    ]),
    ("B. 배합 (분말 : 물 = 2 : 8 무게비) — 일차마다 새로", [
        ("mix.moisture", "수분 시료 약 5 g × 3개 덜어두기 (105 °C 건조는 나중에)"),
        # 보관 방법이 하루 중 바뀌면 시작·끝 0° 차이(수화 드리프트)에 보관 효과가 섞인다.
        ("mix.store", "지퍼백에 담아 공기 빼고 실온 보관 (그날 내내 같은 방법)"),
        ("mix.rest", "약 30분 휴지 후 첫 인쇄 (그동안 C·D 진행)"),
        ("mix.purge", "배럴 퍼지 후 충전: 지퍼백 모서리 잘라 짜 넣기 (기포 최소화)"),
    ], [
        ("powder_g", "분말", 6, "g"), ("water_g", "물", 6, "g"),
        ("mix_method", "혼합 방법·시간", 16, ""), ("room_c", "실온", 5, "°C"),
        ("paste_c", "페이스트 온도", 5, "°C"),
        # 보고서가 밀도 = 무게 / 10 mL 로 쓴다 -> 빈 시린지 무게를 뺀 **페이스트만의** 무게.
        ("density_1", "10 mL 페이스트 무게(빈 시린지 뺀 값) ①", 6, "g"),
        ("density_2", "②", 6, "g"), ("density_3", "③", 6, "g"),
    ]),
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
    ("E. 0° 첫 회: 유량·높이 정하기 (정한 값은 끝까지 안 바꾼다)", [
        ("rate.prime", "[Extruder 키보드] → 로 프라이밍, 노즐 끝까지 채우기"),
        ("rate.tune", "시험 인쇄 반복: 비드 폭 = 선 간격 W 가 될 때까지 rate, 눌리지도 끊기지도 않는 높이 H"),
        ("rate.single", "확정값으로 외곽선만 원 1장 + 위 사진 (단일 비드 폭 → 선 퍼짐비)"),
    ], [
        ("rate", "rate", 6, "steps/s"), ("hover", "높이 H", 5, "mm"),
        ("line_w", "선 간격 W", 5, "mm"), ("radius", "반지름 R", 5, "mm"),
        ("leadin_s", "기동 지연", 5, "초"),
    ]),
]
SECTIONS_AFTER = [
    ("끝나면", [
        ("end.repeat0", "0° 재측정까지 했다 (처음 0° 와 비교 = 드리프트)"),
        ("end.moisture", "수분 시료 건조 시작 (105 °C, 항량까지)"),
        ("end.photos", "사진 전부 photos/ 폴더로 (이름은 각 줄에 적힌 대로)"),
        ("end.report", "아래 [보고서 만들기] → report/ 폴더의 report.md 확인 (논문 표·그림·통계)"),
        ("end.claude", "Claude에게: \"스윕 끝났어, 정리해줘\" (FINDINGS·원고 빈칸 채우기)"),
    ], []),
]
PHOTO_RULES = (
    "사진 규칙\n"
    "  ⚠️ 판 모서리 4개가 전부 보여야 한다 (분석 도구가 이 네 점으로 사진을 편다)\n"
    "  · 카메라를 판 면에 수직으로 (경사 판이면 카메라도 기울인다)\n"
    "  · 퍼진 빛, 반사가 카메라로 안 들어오는 각도. 판 위에 종이 깔지 말 것\n"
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


def new_state(session_dir):
    blocks = {}
    for key, _day, _title, _ang, reps in PLAN:
        blocks[key] = {"steps": {k: False for k, _ in BLOCK_STEPS},
                       **{k: "" for k, *_ in BLOCK_FIELDS},
                       "prints": [{k: None for k in PRINT_KEYS} for _ in range(reps)]}
        for p in blocks[key]["prints"]:
            p["photo"] = False
            p["note"] = ""
    return {"version": 1, "session_dir": session_dir, "created": now_iso(),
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
        st["blocks"].setdefault(key, blk)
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


def photo_base(key, rep):
    return f"{key}_{rep}_top"


def find_photo(session_dir, key, rep):
    base = photo_base(key, rep)
    for p in sorted(glob.glob(os.path.join(session_dir, "photos", base + ".*"))):
        if os.path.splitext(p)[1].lower() in (".jpg", ".jpeg", ".png"):
            return p
    return None


def export_csv(st, path):
    plan = {k: (day, ang) for k, day, _t, ang, _r in PLAN}
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["block", "day", "angle_nominal", "wedge_deg", "probe_deg",
                    "residual_mm", "turn_deg", "rep", "start", "elapsed_min", "run",
                    "executed", "track_mean_mm", "material", "photo_file",
                    "photo_taken", "note"])
        for key, blk in st["blocks"].items():
            day, ang = plan.get(key, ("", ""))
            for i, p in enumerate(blk["prints"], start=1):
                w.writerow([key, day, ang, blk.get("wedge_deg", ""), blk.get("probe_deg", ""),
                            blk.get("residual_mm", ""), blk.get("turn_deg", ""), i,
                            p.get("start") or "", "" if p.get("elapsed_min") is None else p["elapsed_min"],
                            p.get("run") or "", "" if p.get("executed") is None else p["executed"],
                            "" if p.get("track_mm") is None else p["track_mm"],
                            p.get("material") or "", photo_base(key, i) + ".jpg",
                            bool(p.get("photo")), p.get("note") or ""])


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
            row = tk.Frame(f)
            row.pack(anchor="w", pady=(2, 4))
            evars = {}
            for fkey, label, width, unit in BLOCK_FIELDS:
                tk.Label(row, text=label).pack(side="left")
                e, var = self._entry(
                    row, lambda k=fkey: (blk or {}).get(k, ""),
                    lambda v, k=fkey: self.st["blocks"][key].__setitem__(k, v), width)
                e.pack(side="left", padx=(2, 1))
                tk.Label(row, text=unit, fg="#777").pack(side="left", padx=(0, 8))
                evars[fkey] = var
            tk.Button(row, text="교정값 읽기", command=lambda: self._read_probe(key, evars)
                      ).pack(side="left", padx=6)
            for i in range(reps):
                self._print_row(f, key, day, i)

        def _print_row(self, parent, key, day, i):
            st = self.st
            rep = i + 1
            p = (st["blocks"][key]["prints"][i] if st else {k: None for k in PRINT_KEYS})
            row = tk.Frame(parent)
            row.pack(anchor="w", pady=1)
            tk.Label(row, text=f"{rep}장", width=4, font=("sans", 10, "bold")).pack(side="left")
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
                show()
                self._schedule_save()
                if not info.get("material"):
                    messagebox.showwarning(
                        "재료 미기록",
                        f"런 {info['run']} 에 재료 태그가 없습니다.\n"
                        "다음 장부터 [원 그리기] 창의 재료 칸에 potato_2to8 을 넣으세요.\n"
                        "(이 장은 메모에 재료를 적어두세요)")

            def press_analyze():
                if not self._need_session():
                    return
                photo = find_photo(self.st["session_dir"], key, rep)
                if not photo:
                    messagebox.showinfo(
                        "사진 없음",
                        f"photos/ 폴더에 {photo_base(key, rep)}.jpg 가 없습니다.\n"
                        "사진을 그 이름으로 넣은 뒤 다시 누르세요.")
                    return
                if not p.get("run"):
                    messagebox.showinfo("런 없음", "먼저 [끝] 을 눌러 런을 연결하세요.")
                    return
                cmd = (f'cd "{CUBEMARS}" && python3 scripts/photo_extrusion_map.py '
                       f'{shlex.quote(photo)} --run {shlex.quote(p["run"])} '
                       f'--tag rep={rep},block={key}')
                if not open_in_terminal(f"분석 {key} {rep}장", cmd):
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
            tk.Button(row, text="분석", command=press_analyze).pack(side="left", padx=4)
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
