#!/usr/bin/env python3
"""경사각 스윕 체크리스트, 웹 버전 (2026-10-06).

로봇 PC 에서 작은 웹 서버를 띄우고, 같은 공유기의 노트북·휴대폰 브라우저로 쓴다.
    http://<로봇PC IP>:8765/?k=<열쇠>
열쇠는 처음 실행 때 만들어 ~/.config/my_robot_operator_tools/sweep_web_key 에 둔다.

Tk 위젯(sweep_checklist.py)과 **같은 기록**(experiment_records/<날짜>_angle_sweep/)을 쓰고,
계획·저장·런 찾기·교정값 읽기는 그 모듈 함수를 그대로 부른다 (로직은 한 벌).
웹이라서 더 되는 것:
  - 휴대폰에서 [사진] 을 누르면 카메라가 열리고, 찍은 사진이 그 장의 이름으로 바로 올라간다
  - [분석] 은 브라우저에서 판 모서리 4개를 탭하면 된다
  - 여러 기기에서 같이 열어도 5초마다 서로의 변경을 받아온다 (저장은 서버가 잠그고 한 번에)

사용법:
    python3 sweep_web.py --open     # 서버가 없으면 뒤에서 띄우고 브라우저를 연다 (바탕화면 아이콘)
    python3 sweep_web.py --serve    # 앞에서 서버만
    python3 sweep_web.py --url      # 노트북·휴대폰용 주소 출력

⚠️ 로봇을 움직이는 명령은 없다. 기록·사진·분석·보고서만 (런처 안전 검사 우회 방지).
⚠️ Tk 위젯과 동시에 쓰지 말 것. Tk 쪽은 메모리 상태를 통째로 저장해서 웹 변경을 덮는다.
"""
import argparse
import json
import os
import secrets
import socket
import subprocess
import sys
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from my_robot_operator_tools import sweep_checklist as W  # noqa: E402

PORT = 8765
CONF_DIR = os.path.join(W.HOME, ".config", "my_robot_operator_tools")
KEY_FILE = os.path.join(CONF_DIR, "sweep_web_key")
LOG_FILE = os.path.join(W.HOME, ".cache", "my_robot_operator_tools", "sweep_web.log")
MAX_UPLOAD = 40 * 1024 * 1024
KEY_CHARS = "abcdefghjkmnpqrstuvwxyz23456789"     # 헷갈리는 글자(0 o 1 l i) 뺌


# ─────────────────────────── 논문 체크리스트 ───────────────────────────
# (키, 문구, 자동 판정 키 또는 None). 자동 판정은 스윕 기록·파일을 보고 진행 상황을 붙인다.
PAPER_NOTES = os.path.join(W.RECORDS_ROOT, "paper_notes")
PAPER_FILE = os.path.join(PAPER_NOTES, "paper_checklist_state.json")
PAPER_SECTIONS = [
    ("1. 실험 전 측정·결정", [
        ("p.measure", "Table 1·§2.2 실물 측정: 노즐 지름, 배럴 안지름, 리드 피치, 분말 제품명, 판 실측 가로·세로 "
                      "(스윕 체크리스트 A 칸에 넣으면 자동 표시)", "measure"),
        ("p.wedge", "쐐기 5개 각도계 실측", "wedge"),
        ("p.labels", "사진: 분말 포장(제품명·제조사·원료), J1·J2 모터 라벨", "labels"),
        ("p.camera", "카메라 거치대 (판 법선 위 30 cm)·폰 경사계 앱·슬럼프 원통 준비", "camera"),
        ("p.rheometer", "유변계 대여 여부 (안 되면 날마다 슬럼프 시험으로 같은 배치 항복응력을 추정)", None),
        ("p.design", "블록 순서 안 B 확정 (10-25): 1일 0→20→10→끝 0°, 2일 0→15→5→끝 0°. "
                     "분석 계획 paper_notes/20261025_sweep_analysis_plan.md", None),
    ]),
    ("2. 실험: 경사각 스윕", [
        ("p.day1", "1일차: 0° · 20° · 10° · 끝 0° (블록마다 채움 2 + 외곽선 원 1, 끝 0° 는 1 + 1)", "day1"),
        ("p.day2", "2일차: 0° · 15° · 5° · 끝 0°", "day2"),
        ("p.paste", "페이스트: 날마다 슬럼프 시작·끝, 밀도, 수분 시료 (젖은 무게 → 건조 후)", "paste"),
        ("p.photos", "사진 분석 (판 모서리 4점, 외곽선 원은 5분 뒤 사진도)", "photos"),
        ("p.report", "보고서 만들기 (블록 모형·잡음·표·그림)", "report"),
    ]),
    ("3. 문헌 확인 (학교 접속)", [
        ("p.cui", "Cui et al. 2025 원문: 팔 축 수·노즐 기울임 ('최초' 주장, 색인으로는 4축 SCARA 확인)", None),
        ("p.liu", "Liu et al. 2018 원문: 195.9 / 312.2 Pa, 조성 (중력 계산 기준값)", None),
        ("p.concrete", "콘크리트 항복응력 수치 확인 (서론 '두세 자릿수' 문장 유지 또는 삭제)", None),
        ("p.refs", "◐ 참고문헌 권호·저자 보완, [53] 저널판으로, [59] 저자명 표기", None),
    ]),
    ("4. 원고 빈칸 (manuscript_draft_v2.md 의 【TBD】)", [
        ("p.tbd_methods", "§2 방법: 분말 제품·혼합, 배럴·노즐 수치, rate·H·W·R, 각도계 값", None),
        ("p.tbd_results", "§3 결과: Table 2·3, 드리프트, 중력 대 항복응력 해석", None),
        ("p.nozzle_axis", "노즐 실물 축 편차: 재거나 한계로 명시 (§2.2, §3.6)", None),
        ("p.abstract", "초록 결과 2~3문장, 결론, Highlights 최종", None),
    ]),
    ("5. 그림", [
        ("p.fig1", "Fig 1 시스템 사진 + 신호 경로 도식", None),
        ("p.fig2", "Fig 2 0° 인쇄 사진 (+ 항복응력 곡선, 측정 시)", None),
        ("p.fig3", "Fig 3 등록 절차 + 손 교시 불안정성 (각도 오차 = δz/L)", None),
        ("p.fig456", "Fig 4~6 각도별 사진·지표·중력 (보고서 그림을 원고 크기로 다듬기)", None),
        ("p.supp", "보충자료 S1~S5 (travel 표, 로봇 상세, 프로브 시뮬레이션, 압출기, 사진 분석 검증)", None),
    ]),
    ("6. 투고 준비 (저널은 지도교수와 정함: JFPE 또는 Foods 권장. IFSET 는 확인 결과를 싣지 않는다)", [
        ("p.word", "Word 변환 + 그 저널 참고문헌 양식", None),
        ("p.authors", "저자·소속·교신저자, CRediT 기여 진술", None),
        ("p.funding", "해수부 과제 사사 문구·과제번호", None),
        ("p.ai", "생성형 AI 사용 고지 (Elsevier 정책: 원고 작성에 썼다면 고지문 필요)", None),
        ("p.declare", "이해상충·데이터 가용성 진술", None),
        ("p.relevance", "저널별 필수 진술 (JFPE: Practical applications, IFSET: Industrial relevance)", None),
        ("p.cover", "Cover letter", None),
        ("p.review", "공저자·지도교수 검토", None),
        ("p.ssrn", "SSRN 프리프린트 업로드 (투고와 같은 날)", None),
    ]),
]
PAPER_KEYS = {k for _t, items in PAPER_SECTIONS for k, *_ in items}


def paper_auto(st, session_dir):
    """스윕 기록·파일로 진행 상황을 낸다 -> {자동키: {"done": bool, "text": str}}."""
    out = {}
    f = (st or {}).get("fields", {}) if st else {}
    need = ("nozzle_mm", "barrel_mm", "pitch_mm", "product", "plate_w_mm", "plate_h_mm")
    n = sum(1 for k in need if str(f.get(k, "")).strip())
    out["measure"] = {"done": n == len(need), "text": f"{n}/{len(need)} 입력"}
    cam = bool(st and st.get("checks", {}).get("prep.camera") and st.get("checks", {}).get("prep.slump"))
    out["camera"] = {"done": cam, "text": "스윕 A 체크됨" if cam else "스윕 A 미체크"}
    pk = [f"{k}_d{d}" for d in (1, 2) for k in ("slump_start", "slump_end")] + \
         [f"{k}_d{d}_1" for d in (1, 2) for k in ("density", "moist_wet", "moist_dry")]
    n = sum(1 for k in pk if str(f.get(k, "")).strip())
    out["paste"] = {"done": n == len(pk), "text": f"{n}/{len(pk)} 입력"}
    wk = [f"wedge_{a}" for a in (0, 5, 10, 15, 20)]
    n = sum(1 for k in wk if str(f.get(k, "")).strip())
    out["wedge"] = {"done": n == 5, "text": f"{n}/5 입력"}
    lab = bool(st and st.get("checks", {}).get("prep.labels"))
    out["labels"] = {"done": lab, "text": "스윕 A 체크됨" if lab else "스윕 A 미체크"}
    for day in (1, 2):
        keys = [k for k, d, *_ in W.PLAN if d == day]
        tot = sum(r for k, d, _t, _a, r in W.PLAN if d == day)
        done = 0
        if st:
            for k in keys:
                done += sum(1 for p in st["blocks"][k]["prints"] if p.get("run") and p.get("executed"))
        out[f"day{day}"] = {"done": done >= tot, "text": f"인쇄 {done}/{tot}장"}
    linked = analysed = need5 = done5 = 0
    reps = {k: r for k, _d, _t, _a, r in W.PLAN}
    if st and session_dir:
        for k, b in st["blocks"].items():
            for i, p in enumerate(b["prints"], start=1):
                if p.get("run") and p.get("executed"):
                    linked += 1
                    if os.path.exists(os.path.join(session_dir, "photos", f"{k}_{i}_top_extrusion.json")):
                        analysed += 1
                    if k in reps and W.print_kind(reps[k], i) == "outline":
                        need5 += 1
                        if os.path.exists(os.path.join(session_dir, "photos", f"{k}_{i}_top5_extrusion.json")):
                            done5 += 1
    out["photos"] = {"done": linked > 0 and analysed == linked and done5 == need5,
                     "text": f"분석 {analysed}/{linked}장, 5분 뒤 {done5}/{need5}장"}
    rp = os.path.join(session_dir, "report", "report.md") if session_dir else None
    if rp and os.path.exists(rp):
        out["report"] = {"done": True, "text": "만듦 " + time.strftime("%m/%d %H:%M",
                                                                    time.localtime(os.path.getmtime(rp)))}
    else:
        out["report"] = {"done": False, "text": "아직"}
    return out


# ─────────────────────────── 설정·열쇠 ───────────────────────────

def load_key(path=KEY_FILE):
    try:
        with open(path, encoding="utf-8") as f:
            k = f.read().strip()
        if len(k) >= 6:
            return k
    except OSError:
        pass
    k = "".join(secrets.choice(KEY_CHARS) for _ in range(6))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write(k)
    os.chmod(path, 0o600)
    return k


def lan_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("192.168.0.1", 9))          # 패킷은 안 나간다, 경로만 고른다
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "127.0.0.1"


def port_open(port=PORT, host="127.0.0.1"):
    try:
        with socket.create_connection((host, port), timeout=0.5):
            return True
    except OSError:
        return False


# ─────────────────────────── 서비스 (화면과 무관, 시험 가능) ───────────────────────────

def _allowed_paths():
    checks, fields = set(), set()
    for _t, cs, fs in W.SECTIONS_BEFORE + W.SECTIONS_AFTER:
        checks.update(k for k, _ in cs)
        fields.update(k for k, *_ in fs)
    return checks, fields


CHECK_KEYS, FIELD_KEYS = _allowed_paths()
BLOCK_KEYS = {k for k, *_ in W.PLAN}
STEP_KEYS = {k for k, _ in W.BLOCK_STEPS}
BLOCK_FIELD_KEYS = {k for k, *_ in W.BLOCK_FIELDS}


class SweepService:
    """웹 요청 하나 = 디스크에서 읽고 → 고치고 → 저장 (잠금 안에서). 기기 여럿이 같이 써도 안전."""

    def __init__(self, root=None, pointer=None, runs_dir=None, cubemars=None, probe_config=None,
                 paper_file=None, paper_notes=None, verify_root=None):
        self.paper_file = paper_file or PAPER_FILE
        self.paper_notes = paper_notes or PAPER_NOTES
        self.root = root or W.RECORDS_ROOT
        self.verify_root = verify_root or self.root     # verify_bed_z.py 가 기록을 남기는 곳
        self.pointer = pointer or W.POINTER_FILE
        self.runs_dir = runs_dir or W.RUNS_DIR
        self.cubemars = cubemars or W.CUBEMARS
        self.probe_config = probe_config         # None = 활성 베드 설정
        self.lock = threading.Lock()
        self.busy = set()          # 분석 중인 사진 칸 (block, rep, shot): 그동안 다시 올리기를 막는다
        self.report = {"running": False, "rc": None, "log": "", "started": None}

    # ── 상태 ──
    def session_dir(self):
        return W.read_pointer(self.pointer)

    def state(self):
        d = self.session_dir()
        return W.load_state(d) if d else None

    def _apply(self, fn):
        with self.lock:
            d = self.session_dir()
            if not d:
                raise LookupError("세션이 없습니다. 위의 [세션 시작] 을 먼저 누르세요.")
            st = W.load_state(d)
            out = fn(st)
            W.save_state(st)
            return st, out

    def start_session(self):
        with self.lock:
            return W.start_session(root=self.root, pointer=self.pointer)

    @staticmethod
    def _print(st, block, rep):
        if block not in st["blocks"]:
            raise KeyError(f"블록 없음: {block}")
        prints = st["blocks"][block]["prints"]
        if not (1 <= int(rep) <= len(prints)):
            raise KeyError(f"장 번호 범위 밖: {rep}")
        return prints[int(rep) - 1]

    def set_value(self, path, value):
        """허용된 칸만 고친다 (임의 경로로 상태 파일을 망가뜨리지 못하게)."""
        p = list(path)

        def fn(st):
            if p[:1] == ["checks"] and len(p) == 2 and p[1] in CHECK_KEYS:
                st["checks"][p[1]] = bool(value)
            elif p[:1] == ["fields"] and len(p) == 2 and p[1] in FIELD_KEYS:
                st["fields"][p[1]] = str(value)[:200]
            elif p == ["memo"]:
                st["memo"] = str(value)[:20000]
            elif len(p) == 4 and p[0] == "blocks" and p[1] in BLOCK_KEYS and p[2] == "steps" \
                    and p[3] in STEP_KEYS:
                st["blocks"][p[1]]["steps"][p[3]] = bool(value)
            elif len(p) == 3 and p[0] == "blocks" and p[1] in BLOCK_KEYS and p[2] in BLOCK_FIELD_KEYS:
                st["blocks"][p[1]][p[2]] = str(value)[:40]
            elif len(p) == 5 and p[0] == "blocks" and p[1] in BLOCK_KEYS and p[2] == "prints" \
                    and p[4] in ("photo", "photo5", "note"):
                pr = self._print(st, p[1], p[3])
                pr[p[4]] = str(value)[:200] if p[4] == "note" else bool(value)
            else:
                raise PermissionError(f"고칠 수 없는 칸: {p}")
        return self._apply(fn)[0]

    def set_mix(self, day, when=None):
        """배합 시각: 지금, 또는 'HH:MM' 직접 입력. 이미 시작한 그날 장들의 경과 시간도 다시 낸다."""
        if str(day) not in ("1", "2"):
            raise KeyError("일차는 1 또는 2")
        iso = W.parse_mix_time(when) if when else W.now_iso()

        def fn(st):
            st["mix_time"][str(day)] = iso
            return W.recompute_elapsed(st, day)
        st, n = self._apply(fn)
        return st, ({"info": f"{day}일차 배합 {iso[11:16]}, 이미 시작한 {n}장의 경과 시간을 다시 냈습니다"}
                    if n else {})

    def print_start(self, block, rep):
        day = next(d for k, d, *_ in W.PLAN if k == block) if block in BLOCK_KEYS else None

        def fn(st):
            pr = self._print(st, block, rep)
            pr["start"] = W.now_iso()
            pr["elapsed_min"] = W.elapsed_min(st["mix_time"].get(str(day)), pr["start"])
            return pr["elapsed_min"] is None
        st, no_mix = self._apply(fn)
        return st, ({"warn": f"{day}일차 배합 시각이 없어 경과 시간을 못 냈습니다"} if no_mix else {})

    def print_end(self, block, rep):
        def fn(st):
            pr = self._print(st, block, rep)
            if not pr.get("start"):
                raise LookupError("이 장은 [시작] 을 안 눌렀습니다. [시작] → 인쇄 → [끝] 순서로 누르세요.")
            info = W.find_run_after(pr.get("start"), runs_dir=self.runs_dir)
            if info is None:
                raise LookupError("시작 이후의 원 그리기 런이 run_logs 에 없습니다. "
                                  "인쇄가 끝났는지, [원 그리기] 로 찍었는지 확인하세요.")
            other = W.run_used_elsewhere(st, info["run"], block, rep)
            if other:
                raise LookupError(f"런 {info['run']} 은 이미 {other} 에 연결돼 있습니다. "
                                  "이 장의 인쇄가 끝났는지 확인하세요.")
            for k in ("run", "executed", "track_mm", "material"):
                pr[k] = info.get(k)
            pr["end"] = W.now_iso()            # 5분 뒤 사진 시각의 기준
            return info
        st, info = self._apply(fn)
        extra = {}
        if not info.get("material"):
            extra["warn"] = (f"런 {info['run']} 에 재료 태그가 없습니다. 다음 장부터 [원 그리기] 창의 "
                             "재료 칸에 potato_2to8 을 넣으세요.")
        if info.get("executed") is False:
            extra["warn"] = f"런 {info['run']} 은 실행이 안 된 런(검사)입니다."
        return st, extra

    def probe(self, block):
        if block not in BLOCK_KEYS:
            raise KeyError(f"블록 없음: {block}")
        r = W.read_probe_result(self.probe_config)

        def fn(st):
            for k in ("probe_deg", "residual_mm", "turn_deg"):
                if r.get(k) is not None:
                    st["blocks"][block][k] = f"{float(r[k]):.3f}"
        st = self._apply(fn)[0]
        extra = {"info": f"교정값 읽음 ({r.get('fit_at') or '시각 없음'})"}
        if r.get("source") != "probed":
            extra["warn"] = (f"각도 출처가 '{r.get('source')}' 입니다 (probed 아님). "
                             "[베드 평면 교정] 을 아직 안 한 것 같습니다.")
        return st, extra

    def verify(self, block):
        """[베드 평면 교정] 뒤에 한 번 더 돌린 [Bed Z 검증] 기록 -> 검증 평균·남은 기울기."""
        if block not in BLOCK_KEYS:
            raise KeyError(f"블록 없음: {block}")
        fit_at = W.read_probe_result(self.probe_config).get("fit_at")
        if not fit_at:
            # 교정 시각이 없으면 아무 옛 검증 기록이나 집게 된다
            raise LookupError("활성 베드 설정에 [베드 평면 교정] 기록이 없습니다. 교정부터 하세요.")
        r = W.read_verify_result(fit_at, root=self.verify_root)
        if r is None:
            raise LookupError("[베드 평면 교정] 뒤에 돌린 [Bed Z 검증] 기록이 없습니다. "
                              "[Bed Z 검증] 을 5지점 돌린 뒤 다시 누르세요.")

        def fn(st):
            b = st["blocks"][block]
            b["verify_mean_mm"] = f"{r['verify_mean_mm']:+.3f}"
            if r.get("verify_tilt_deg") is not None:
                b["verify_tilt_deg"] = f"{r['verify_tilt_deg']:.3f}"
        st = self._apply(fn)[0]
        tilt = r.get("verify_tilt_deg")
        txt = (f"평균 {r['verify_mean_mm']:+.2f} mm, 남은 기울기 "
               + (f"{tilt:.2f}°" if tilt is not None else "못 냄 (지점 부족)"))
        if r["ok"]:
            return st, {"info": f"검증값 읽음 ({r['at'][11:16]}): {txt} — 통과"}
        return st, {"warn": f"검증 기준 밖 ({txt}; 기준 ±{W.VERIFY_MEAN_OK_MM} mm, "
                            f"{W.VERIFY_TILT_OK_DEG}°). [베드 평면 교정] 부터 다시 하세요."}

    # ── 논문 체크리스트 (세션과 무관, 하나) ──
    def paper_state(self):
        try:
            with open(self.paper_file, encoding="utf-8") as f:
                st = json.load(f)
        except (OSError, ValueError):
            st = {}
        st.setdefault("checks", {})
        st.setdefault("memo", "")
        return st

    def paper_set(self, key, value):
        with self.lock:
            st = self.paper_state()
            if key == "memo":
                st["memo"] = str(value)[:20000]
            elif key in PAPER_KEYS:
                st["checks"][key] = bool(value)
            else:
                raise PermissionError(f"없는 항목: {key}")
            st["updated"] = W.now_iso()
            os.makedirs(os.path.dirname(self.paper_file), exist_ok=True)
            tmp = self.paper_file + ".tmp"
            with open(tmp, "w", encoding="utf-8") as f:
                json.dump(st, f, ensure_ascii=False, indent=1)
            os.replace(tmp, self.paper_file)
            return st

    def paper_view(self):
        sd = self.session_dir()
        return {"sections": [{"title": t, "items": items} for t, items in PAPER_SECTIONS],
                "state": self.paper_state(), "auto": paper_auto(self.state(), sd),
                "notes": self.paper_note_files()}

    def paper_note_files(self):
        try:
            return sorted((f for f in os.listdir(self.paper_notes) if f.endswith(".md")), reverse=True)
        except OSError:
            return []

    def paper_note_path(self, name):
        """paper_notes 의 .md 만 (이름만 받는다, 경로 불가)."""
        name = os.path.basename(name)
        p = os.path.join(self.paper_notes, name)
        if not name.endswith(".md") or not os.path.isfile(p):
            raise PermissionError("허용되지 않은 파일")
        return p

    # ── 사진 ──
    @staticmethod
    def _shot(shot):
        shot = shot or "top"
        if shot not in W.SHOTS:
            raise KeyError(f"사진 종류 없음: {shot}")
        return shot

    def photo_path(self, block, rep, shot="top"):
        d = self.session_dir()
        return W.find_photo(d, block, int(rep), self._shot(shot)) if d else None

    def upload_photo(self, block, rep, data, content_type, shot="top"):
        if block not in BLOCK_KEYS:
            raise KeyError(f"블록 없음: {block}")
        shot = self._shot(shot)
        ext = ".png" if "png" in (content_type or "") else ".jpg"
        if not data or len(data) > MAX_UPLOAD:
            raise ValueError("사진이 비었거나 너무 큽니다 (40 MB 까지)")
        if not (data[:3] == b"\xff\xd8\xff" or data[:8] == b"\x89PNG\r\n\x1a\n"):
            raise ValueError("JPEG/PNG 사진만 올릴 수 있습니다")

        def fn(st):
            pr = self._print(st, block, rep)
            if (block, int(rep), shot) in self.busy:
                raise LookupError("이 칸의 사진을 지금 분석하고 있습니다. 분석이 끝난 뒤 다시 올리세요.")
            d = st["session_dir"]
            os.makedirs(os.path.join(d, "photos"), exist_ok=True)
            # 같은 칸에 다시 올리면 옛 사진·분석은 지우지 않고 .oldN 으로 비켜 둔다 (검증 A-8).
            moved = W.retire_photo(d, block, int(rep), shot)
            path = os.path.join(d, "photos", W.photo_base(block, int(rep), shot) + ext)
            with open(path, "wb") as f:
                f.write(data)
            flag = W.SHOT_FLAG[shot]
            pr[flag] = True
            pr[flag + "_at"] = W.now_iso()      # 올린 시각 = 찍은 시각 (카메라 버튼으로 바로 올린다)
            return path, moved
        st, (path, moved) = self._apply(fn)
        return st, path, moved

    def photo_view(self, block, rep, shot="top", max_side=1400):
        """브라우저에서 모서리를 찍을 축소본. cv2 가 읽는 방향 그대로 다시 저장해 좌표가 맞는다."""
        import cv2
        src = self.photo_path(block, rep, shot)
        if not src:
            raise LookupError("이 장의 사진이 없습니다. 먼저 [사진] 으로 올리세요.")
        img = cv2.imread(src)
        if img is None:
            raise ValueError("사진을 못 읽었습니다")
        h, w = img.shape[:2]
        s = min(1.0, max_side / float(max(h, w)))
        small = cv2.resize(img, (int(round(w * s)), int(round(h * s))), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 88])
        return buf.tobytes(), {"scale": s, "w": w, "h": h}

    def analyze(self, block, rep, corners, shot="top"):
        st = self.state()
        if st is None:
            raise LookupError("세션이 없습니다")
        shot = self._shot(shot)
        pr = self._print(st, block, rep)
        if not pr.get("run"):
            raise LookupError("먼저 [끝] 을 눌러 런을 연결하세요")
        src = self.photo_path(block, rep, shot)
        if not src:
            raise LookupError("이 장의 사진이 없습니다" if shot == "top" else "이 장의 5분 뒤 사진이 없습니다")
        if len(corners) != 4:
            raise ValueError("모서리 4개가 필요합니다")
        cstr = ";".join(f"{float(x):.1f},{float(y):.1f}" for x, y in corners)
        cmd = [sys.executable, os.path.join(self.cubemars, "scripts", "photo_extrusion_map.py"),
               src, "--run", pr["run"], "--runs-dir", self.runs_dir, "--corners", cstr,
               "--no-show", "--tag", f"rep={rep},block={block},shot={shot}"]
        cmd += W.analysis_args(st, block, int(rep))
        slot = (block, int(rep), shot)
        with self.lock:
            if slot in self.busy:
                raise LookupError("이 사진은 이미 분석 중입니다")
            self.busy.add(slot)
        try:
            before = _sha1(src)
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=180)
            stem = os.path.splitext(src)[0]
            if r.returncode != 0 or not os.path.exists(stem + "_extrusion.json"):
                out = (r.stdout or "") + (r.stderr or "")
                msg = next((ln for ln in out.splitlines() if ln.startswith("⛔")), None)
                raise RuntimeError("분석 실패: " + (msg or out[-600:]))
            if not os.path.exists(src) or _sha1(src) != before:   # 막았지만 혹시 (다른 경로로 바뀜)
                raise RuntimeError("분석하는 동안 사진이 바뀌었습니다. 다시 [분석] 하세요.")
        finally:
            with self.lock:
                self.busy.discard(slot)
        with open(stem + "_extrusion.json", encoding="utf-8") as fh:
            j = json.load(fh)
        m = j.get("metrics", {})
        keys = ("fill_pct", "over_pct", "under_pct", "asym_spread_mm", "elongation_rel",
                "offset_along_mm", "dev_along_pct", "dev_across_pct", "bead_w_mean_mm",
                "bead_aniso_mm", "bead_w_downup_mm", "bead_n_deg")
        rel = os.path.relpath(stem + "_extrusion.png", st["session_dir"])
        return {"metrics": {k: m.get(k) for k in keys}, "overlay": rel, "kind": j.get("kind"),
                "plate_source": j.get("plate_source"),
                "segmentation": j.get("segmentation"), "downhill": j.get("downhill")}

    # ── 보고서 ──
    def start_report(self):
        d = self.session_dir()
        if not d:
            raise LookupError("세션이 없습니다")
        if self.report["running"]:
            return self.report
        self.report = {"running": True, "rc": None, "log": "", "started": W.now_iso()}

        def work():
            cmd = [sys.executable, os.path.join(self.cubemars, "scripts", "sweep_paper_report.py"),
                   d, "--runs-dir", self.runs_dir]
            try:
                r = subprocess.run(cmd, capture_output=True, text=True, timeout=1800)
                self.report.update(rc=r.returncode, log=(r.stdout + r.stderr)[-3000:])
            except Exception as exc:                      # noqa: BLE001
                self.report.update(rc=-1, log=str(exc))
            self.report["running"] = False
        threading.Thread(target=work, daemon=True).start()
        return self.report

    def report_files(self):
        d = self.session_dir()
        rd = os.path.join(d, "report") if d else None
        if not rd or not os.path.isdir(rd):
            return []
        return sorted(f for f in os.listdir(rd) if f.endswith((".md", ".png", ".csv")))

    def file_path(self, rel):
        """세션 폴더 안의 파일만 내준다 (../ 로 밖을 못 보게)."""
        d = self.session_dir()
        if not d:
            raise LookupError("세션 없음")
        root = os.path.realpath(d)
        p = os.path.realpath(os.path.join(root, rel))
        if not p.startswith(root + os.sep) or not os.path.isfile(p):
            raise PermissionError("허용되지 않은 경로")
        return p


def _sha1(path):
    import hashlib
    h = hashlib.sha1()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def meta(lan_url=""):
    return {
        "sections_before": [{"title": t, "checks": cs, "fields": fs} for t, cs, fs in W.SECTIONS_BEFORE],
        "sections_after": [{"title": t, "checks": cs, "fields": fs} for t, cs, fs in W.SECTIONS_AFTER],
        "plan": [{"key": k, "day": d, "title": t, "angle": a, "reps": r,
                  "kinds": [W.print_kind(r, i) for i in range(1, r + 1)]} for k, d, t, a, r in W.PLAN],
        "kind_label": W.KIND_LABEL,
        "steps": W.BLOCK_STEPS, "block_fields": W.BLOCK_FIELDS, "photo_rules": W.PHOTO_RULES,
        "lan_url": lan_url,
    }


# ─────────────────────────── HTTP ───────────────────────────

CTYPES = {".png": "image/png", ".jpg": "image/jpeg", ".jpeg": "image/jpeg",
          ".md": "text/plain; charset=utf-8", ".csv": "text/csv; charset=utf-8",
          ".json": "application/json", ".txt": "text/plain; charset=utf-8"}


def make_handler(svc, key, lan_url):
    class H(BaseHTTPRequestHandler):
        server_version = "SweepWeb/1"

        def log_message(self, fmt, *args):                 # 조용히 (파일 로그는 --serve 쪽)
            pass

        def _q(self):
            u = urllib.parse.urlparse(self.path)
            return u.path, {k: v[0] for k, v in urllib.parse.parse_qs(u.query).items()}

        def _authed(self, q):
            return secrets.compare_digest(q.get("k", "") or self.headers.get("X-Key", ""), key)

        def _send(self, code, body, ctype="application/json; charset=utf-8", extra=None):
            if isinstance(body, (dict, list)):
                body = json.dumps(body, ensure_ascii=False).encode("utf-8")
            elif isinstance(body, str):
                body = body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def _err(self, exc):
            code = {PermissionError: 403, KeyError: 400, ValueError: 400, LookupError: 409}.get(
                type(exc), 500)
            self._send(code, {"error": str(exc).strip("'\"")})

        def _ok(self, st=None, extra=None):
            out = {"ok": True}
            if st is not None:
                out["state"] = st
            out.update(extra or {})
            self._send(200, out)

        def do_GET(self):
            path, q = self._q()
            if path == "/" or path == "/index.html":
                if not self._authed(q):
                    return self._send(401, LOCKED_HTML, "text/html; charset=utf-8")
                # 첫 화면 데이터를 같이 실어 보낸다 (요청 왕복 없이 바로 그려진다).
                boot = {"meta": meta(lan_url), "state": svc.state(), "report": svc.report,
                        "report_files": svc.report_files(), "paper": svc.paper_view()}
                js = json.dumps(boot, ensure_ascii=False).replace("</", "<\\/")
                return self._send(200, PAGE_HTML.replace("/*BOOT*/", "window.BOOT = " + js + ";"),
                                  "text/html; charset=utf-8")
            if not self._authed(q):
                return self._send(401, {"error": "열쇠(k)가 틀렸습니다"})
            try:
                if path == "/api/meta":
                    return self._send(200, meta(lan_url))
                if path == "/api/state":
                    st = svc.state()
                    return self._send(200, {"state": st, "now": W.now_iso(),
                                            "report": svc.report, "report_files": svc.report_files()})
                if path == "/api/photo-view":
                    data, info = svc.photo_view(q.get("block"), q.get("rep"), q.get("shot"))
                    return self._send(200, data, "image/jpeg",
                                      {"X-Scale": f"{info['scale']:.6f}",
                                       "X-Orig": f"{info['w']}x{info['h']}"})
                if path == "/api/paper":
                    return self._send(200, svc.paper_view())
                if path.startswith("/paper-files/"):
                    p = svc.paper_note_path(urllib.parse.unquote(path[len("/paper-files/"):]))
                    with open(p, "rb") as f:
                        return self._send(200, f.read(), "text/plain; charset=utf-8")
                if path.startswith("/files/"):
                    p = svc.file_path(urllib.parse.unquote(path[len("/files/"):]))
                    with open(p, "rb") as f:
                        data = f.read()
                    return self._send(200, data, CTYPES.get(os.path.splitext(p)[1].lower(),
                                                            "application/octet-stream"))
                return self._send(404, {"error": "없는 주소"})
            except Exception as exc:                      # noqa: BLE001
                return self._err(exc)

        def do_POST(self):
            path, q = self._q()
            if not self._authed(q):
                return self._send(401, {"error": "열쇠(k)가 틀렸습니다"})
            try:
                n = int(self.headers.get("Content-Length") or 0)
                if n > MAX_UPLOAD:
                    raise ValueError("요청이 너무 큽니다")
                raw = self.rfile.read(n) if n else b""
                if path == "/api/photo":
                    st, saved, moved = svc.upload_photo(q.get("block"), q.get("rep"), raw,
                                                        self.headers.get("Content-Type"), q.get("shot"))
                    msg = f"사진 저장: {os.path.basename(saved)}"
                    if moved:
                        msg += f" (옛 사진·분석 {len(moved)}개는 .old 로 비켜 둠, 분석은 다시)"
                    return self._ok(st, {"info": msg})
                body = json.loads(raw.decode("utf-8") or "{}")
                if path == "/api/session":
                    return self._ok(svc.start_session())
                if path == "/api/set":
                    return self._ok(svc.set_value(body["path"], body.get("value")))
                if path == "/api/mix":
                    st, extra = svc.set_mix(body["day"], body.get("time"))
                    return self._ok(st, extra)
                if path == "/api/print/start":
                    st, extra = svc.print_start(body["block"], body["rep"])
                    return self._ok(st, extra)
                if path == "/api/print/end":
                    st, extra = svc.print_end(body["block"], body["rep"])
                    return self._ok(st, extra)
                if path == "/api/probe":
                    st, extra = svc.probe(body["block"])
                    return self._ok(st, extra)
                if path == "/api/verify":
                    st, extra = svc.verify(body["block"])
                    return self._ok(st, extra)
                if path == "/api/analyze":
                    return self._ok(None, {"result": svc.analyze(body["block"], body["rep"],
                                                                 body["corners"], body.get("shot"))})
                if path == "/api/report":
                    return self._ok(None, {"report": svc.start_report()})
                if path == "/api/paper/set":
                    svc.paper_set(body["key"], body.get("value"))
                    return self._ok(None, {"paper": svc.paper_view()})
                return self._send(404, {"error": "없는 주소"})
            except Exception as exc:                      # noqa: BLE001
                return self._err(exc)
    return H


def make_server(svc, key, host="0.0.0.0", port=PORT):
    lan_url = f"http://{lan_ip()}:{port}/?k={key}"
    httpd = ThreadingHTTPServer((host, port), make_handler(svc, key, lan_url))
    httpd.daemon_threads = True
    return httpd, lan_url


LOCKED_HTML = """<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>경사각 스윕</title><body style="font-family:sans-serif;padding:24px">
<h3>열쇠가 필요합니다</h3><p>로봇 PC 의 체크리스트 화면 맨 위에 나온 주소(…?k=열쇠)로 들어오세요.</p></body>"""

PAGE_HTML = r"""<!doctype html>
<html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>경사각 스윕</title>
<style>
:root{--ink:#0b0b0b;--ink2:#52514e;--line:#dcdbd6;--bg:#fbfbf9;--card:#fff;--blue:#1a5276;--violet:#6b2f8a;
      --ok:#1e8449;--bad:#c0392b;--btn:#eef1f5}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);font:15px/1.45 system-ui,"Noto Sans KR",sans-serif}
header{position:sticky;top:0;z-index:5;background:#fff;border-bottom:1px solid var(--line);padding:8px 16px}
header h1{font-size:18px;margin:0;color:var(--blue);display:inline}
.wrap{max-width:980px;margin:0 auto;padding:8px 16px 80px}
.muted{color:var(--ink2);font-size:13px}
.row{display:flex;flex-wrap:wrap;gap:6px 10px;align-items:center}
section{background:var(--card);border:1px solid var(--line);border-radius:8px;padding:10px 12px;margin:12px 0}
section h2{font-size:15px;margin:0 0 6px;color:var(--blue)}
section.block h2{color:var(--violet)}
label.chk{display:flex;gap:8px;align-items:flex-start;padding:4px 0;cursor:pointer}
label.chk input{width:20px;height:20px;margin-top:1px;flex:none}
.fld{display:inline-flex;gap:4px;align-items:center;margin:3px 10px 3px 0}
.fld input{width:90px;padding:5px 6px;border:1px solid var(--line);border-radius:5px;font-size:15px}
.fld input.wide{width:180px}
button{background:var(--btn);border:1px solid #c9d1db;border-radius:6px;padding:6px 10px;font-size:14px;cursor:pointer}
button:active{transform:translateY(1px)}
button.main{background:var(--blue);color:#fff;border-color:var(--blue)}
.print{border-top:1px dashed var(--line);padding:6px 0}
.print b{display:inline-block;width:36px}
.ok{color:var(--ok)} .bad{color:var(--bad)}
.note{width:150px;padding:5px;border:1px solid var(--line);border-radius:5px}
#toast{position:fixed;left:50%;bottom:16px;transform:translateX(-50%);background:#222;color:#fff;
       padding:8px 14px;border-radius:6px;font-size:14px;display:none;max-width:92vw;z-index:20}
#modal{position:fixed;inset:0;background:rgba(0,0,0,.6);display:none;z-index:15;overflow:auto}
#modal .box{background:#fff;max-width:980px;margin:16px auto;padding:12px;border-radius:8px}
canvas{width:100%;height:auto;touch-action:manipulation;border:1px solid var(--line)}
pre{white-space:pre-wrap;font-size:13px}
img.fig{max-width:100%;border:1px solid var(--line);margin:6px 0}
textarea{width:100%;min-height:90px;border:1px solid var(--line);border-radius:6px;padding:6px;font-size:14px}
.tabs{display:flex;gap:6px;margin-top:6px}
.tab{background:#fff;border:1px solid var(--line);border-bottom:3px solid transparent;border-radius:6px 6px 0 0}
.tab.on{border-bottom-color:var(--blue);font-weight:600;color:var(--blue)}
.chip{display:inline-block;font-size:12px;padding:1px 7px;border-radius:10px;margin-left:6px;background:#eceae4;color:var(--ink2)}
.chip.done{background:#dff3e6;color:var(--ok)}
.prog{height:8px;background:#eceae4;border-radius:4px;overflow:hidden;margin:4px 0 2px}
.prog>div{height:100%;background:var(--blue)}
.kind{font-size:12px;padding:1px 7px;border-radius:10px;background:#eceae4;color:var(--ink2)}
.kind.outline{background:#f1e6f8;color:var(--violet);font-weight:600}
</style></head><body>
<header><div class="row"><h1>경사각 스윕</h1><span id="sess" class="muted"></span>
<span style="flex:1"></span><button class="main" id="btnSession">세션 시작 / 이어하기</button></div>
<div class="row muted" id="mixrow"></div>
<div class="muted" id="lan"></div>
<div class="tabs"><button id="tabSweep" class="tab on">스윕 체크리스트</button><button id="tabPaper" class="tab">논문 체크리스트</button></div></header>
<div class="wrap" id="app">불러오는 중…</div>
<div class="wrap" id="paper" style="display:none"></div>
<div id="toast"></div>
<div id="modal"><div class="box" id="mbox"></div></div>
<script>
/*BOOT*/
const K = new URLSearchParams(location.search).get('k') || '';
const $ = (s, e=document) => e.querySelector(s);
let META = null, ST = null, editing = new Set();
function toast(msg, bad){const t=$('#toast');t.textContent=msg;t.style.background=bad?'#8e1b12':'#222';
  t.style.display='block';clearTimeout(t._h);t._h=setTimeout(()=>t.style.display='none',bad?6000:2500);}
async function api(path, body, raw){
  const opt = body===undefined ? {} : {method:'POST', headers:{'X-Key':K}, body: raw?body:JSON.stringify(body)};
  if(raw) opt.headers['Content-Type'] = raw;
  const r = await fetch(path + (path.includes('?')?'&':'?') + 'k=' + K, opt);
  const j = await r.json().catch(()=>({error:'응답 오류'}));
  if(!r.ok){ toast(j.error || ('오류 ' + r.status), true); throw j; }
  if(j.warn) toast(j.warn, true); else if(j.info) toast(j.info);
  if(j.state !== undefined && j.state !== null){ ST = j.state; render(); }
  return j;
}
const esc = s => String(s ?? '').replace(/[&<>"]/g, c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));
function hm(iso){ return iso ? iso.slice(11,16) : ''; }
function minutesSince(iso){ return iso ? Math.round((Date.now() - new Date(iso).getTime())/60000) : null; }
function get(path){ let o=ST; for(const p of path){ if(o==null) return undefined; o=o[p]; } return o; }

function chk(path, text){
  const id='c_'+path.join('_'); const v=!!get(path);
  return `<label class="chk"><input type="checkbox" data-path='${JSON.stringify(path)}' ${v?'checked':''}><span>${esc(text)}</span></label>`;
}
function fld(path, label, width, unit){
  const v = get(path) ?? '';
  return `<span class="fld">${esc(label)} <input data-fpath='${JSON.stringify(path)}' value="${esc(v)}" class="${width>12?'wide':''}"> <span class="muted">${esc(unit)}</span></span>`;
}
function section(s){
  let h=`<section><h2>${esc(s.title)}</h2>`;
  for(const [k,t] of s.checks) h += chk(['checks',k], t);
  if(s.fields.length){ h+='<div>'; for(const [k,l,w,u] of s.fields) h+=fld(['fields',k],l,w,u); h+='</div>'; }
  return h + '</section>';
}
function runText(p){
  if(!p.run) return '';
  const r=p.run, t=`${r.slice(9,11)}:${r.slice(11,13)}:${r.slice(13,15)}`;
  const good = p.executed && p.material;
  const tr = p.track_mm!=null ? ` ${(+p.track_mm).toFixed(3)}mm` : '';
  return `<span class="${good?'ok':'bad'}">런 ${t} ${p.executed?'✓':'⚠실행 안 됨'}${tr} · ${p.material?'재료 ✓':'⚠재료 없음'}</span>`;
}
// 5분 뒤 사진: [끝] 시각 + 5분. 외곽선 원은 꼭, 채움은 선택.
function hhmm(d){ return d.toTimeString().slice(0,5); }
function due5(p, kind, base){
  if(p.photo5) return `<span class="ok">✓ ${base}5.jpg</span>`;
  if(!p.end) return `<span class="muted">${kind==='outline'?'(꼭)':'(선택)'}</span>`;
  const due = new Date(new Date(p.end).getTime() + 5*60000);
  return `<span data-due="${due.toISOString()}" class="${kind==='outline'?'':'muted'}"></span>`;
}
function tickDue(){
  document.querySelectorAll('[data-due]').forEach(el=>{
    const due = new Date(el.dataset.due), left = Math.ceil((due.getTime()-Date.now())/60000);
    el.textContent = left>0 ? `⏱ ${hhmm(due)} (${left}분 남음)` : `⏱ 지금 찍기 (${hhmm(due)})`;
    el.classList.toggle('bad', left<=0);
  });
}
function block(b){
  const B = get(['blocks',b.key]) || {};
  let h=`<section class="block"><h2>${esc(b.title)}</h2>`;
  for(const [k,t] of META.steps) h += chk(['blocks',b.key,'steps',k], t);
  h += '<div class="row">';
  for(const [k,l,w,u] of META.block_fields){
    h += fld(['blocks',b.key,k],l,w,u);
    if(k==='turn_deg') h += `<button data-act="probe" data-block="${b.key}">교정값 읽기</button>`;
    if(k==='verify_tilt_deg') h += `<button data-act="verify" data-block="${b.key}">검증값 읽기</button>`;
  }
  h += '</div>';
  for(let i=1;i<=b.reps;i++){
    const p = (B.prints||[])[i-1] || {};
    const kind = (b.kinds||[])[i-1] || 'fill';
    const st = p.start ? `${hm(p.start)}${p.elapsed_min!=null?` (+${Math.round(p.elapsed_min)}분)`:''}` : '';
    const base = `${b.key}_${i}_top`, d = `data-block="${b.key}" data-rep="${i}"`;
    h += `<div class="print row"><b>${i}장</b><span class="kind ${kind}">${esc(META.kind_label[kind]||kind)}</span>
      <button data-act="start" ${d}>시작</button><span>${st}</span>
      <button data-act="end" ${d}>끝 (런 연결)</button>${runText(p)}
      <button data-act="photo" data-shot="top" ${d}>📷 바로</button>
      <span class="${p.photo?'ok':'muted'}">${p.photo?'✓ ':''}${base}.jpg</span>
      <button data-act="analyze" data-shot="top" ${d}>분석</button>
      <button data-act="photo" data-shot="top5" ${d}>📷 5분 뒤</button>${due5(p, kind, base)}
      ${p.photo5?`<button data-act="analyze" data-shot="top5" ${d}>분석 5분</button>`:''}
      <input class="note" data-fpath='${JSON.stringify(['blocks',b.key,'prints',i,'note'])}' value="${esc(p.note||'')}" placeholder="메모"></div>`;
  }
  return h + '</section>';
}
function render(){
  $('#sess').textContent = ST ? ST.session_dir.replace(/^.*experiment_records\//,'experiment_records/') : '세션 없음 — [세션 시작] 을 누르세요';
  let mix='';
  for(const d of ['1','2']){ const t = ST && ST.mix_time ? ST.mix_time[d] : null;
    mix += `<span>${d}일차 배합 완료: <b>${t?hm(t)+' (경과 '+minutesSince(t)+'분)':'—'}</b></span> <button data-act="mix" data-day="${d}">지금으로</button> <button data-act="mixat" data-day="${d}">시각 입력</button>&nbsp;&nbsp;`; }
  $('#mixrow').innerHTML = mix;
  // 입력 중인 칸은 덮지 않는다
  const focused = document.activeElement && document.activeElement.dataset ? document.activeElement.dataset.fpath : null;
  const keep = focused ? document.activeElement.value : null;
  let h='';
  for(const s of META.sections_before) h+=section(s);
  for(const b of META.plan) h+=block(b);
  for(const s of META.sections_after) h+=section(s);
  h += `<section><h2>보고서 (논문 표·그림·통계)</h2><div class="row"><button class="main" data-act="report">보고서 만들기</button><span id="rstat" class="muted"></span></div><div id="rfiles"></div></section>`;
  h += `<section><h2>사진 규칙 · 문제가 생기면</h2><pre>${esc(META.photo_rules)}</pre></section>`;
  h += `<section><h2>메모 (자동 저장)</h2><textarea data-fpath='["memo"]'>${esc(ST?ST.memo:'')}</textarea></section>`;
  $('#app').innerHTML = h;
  if(focused){ const el=document.querySelector(`[data-fpath='${focused}']`); if(el){ el.value=keep; el.focus(); } }
  tickDue();
  renderReport();
}
let LAST = {report:null, files:[]};
function renderReport(){
  const r = LAST.report || {}; const s=$('#rstat'); if(!s) return;
  s.textContent = r.running ? '만드는 중… (1~2분)' : (r.rc===0 ? '완료 '+hm(r.started) : (r.rc!=null ? '실패 — 아래 기록' : ''));
  let h='';
  for(const f of LAST.files){ const url=`/files/report/${encodeURIComponent(f)}?k=${K}&t=${Date.now()}`;
    h += f.endsWith('.png') ? `<div><div class="muted">${esc(f)}</div><img class="fig" src="${url}"></div>` : `<div><a href="${url}" target="_blank">${esc(f)}</a></div>`; }
  if(r.rc && r.rc!==0) h += `<pre>${esc(r.log)}</pre>`;
  $('#rfiles').innerHTML = h;
}
async function refresh(){
  try{
    const r = await fetch('/api/state?k='+K); const j = await r.json();
    if(!r.ok){ toast(j.error||'오류', true); return; }
    const changed = JSON.stringify(j.state) !== JSON.stringify(ST);
    LAST = {report:j.report, files:j.report_files};
    if(changed && !document.activeElement.matches('input:not([type=checkbox]),textarea')){ ST=j.state; render(); }
    else { renderReport(); }
  }catch(e){}
}
document.addEventListener('change', async e=>{
  const el=e.target;
  if(el.dataset.path){ try{ await api('/api/set',{path:JSON.parse(el.dataset.path), value:el.checked}); }catch(_){ el.checked=!el.checked; } }
});
let tmr={};
document.addEventListener('input', e=>{
  const el=e.target; if(!el.dataset.fpath) return;
  clearTimeout(tmr[el.dataset.fpath]);
  tmr[el.dataset.fpath]=setTimeout(()=>api('/api/set',{path:JSON.parse(el.dataset.fpath), value:el.value}).catch(()=>{}), 600);
});
document.addEventListener('click', async e=>{
  const b=e.target.closest('button'); if(!b) return;
  const a=b.dataset.act, blk=b.dataset.block, rep=b.dataset.rep, shot=b.dataset.shot||'top';
  try{
    if(b.id==='btnSession'){ if(ST && !confirm('지금 세션: '+ST.session_dir+'\n\n오늘 날짜 폴더로 시작(있으면 이어하기)할까요?\n2일차라면 [취소] 하고 그대로 쓰세요.')) return; await api('/api/session',{}); }
    else if(a==='mix'){ const cur=ST&&ST.mix_time?ST.mix_time[b.dataset.day]:null; if(cur && !confirm(b.dataset.day+'일차 배합 시각 '+hm(cur)+' 을 지금으로 바꿀까요?')) return; await api('/api/mix',{day:b.dataset.day}); }
    else if(a==='mixat'){ const v=prompt(b.dataset.day+'일차 배합 완료 시각 (예: 09:40, 다른 날이면 2026-11-06 09:40)'); if(!v) return; await api('/api/mix',{day:b.dataset.day, time:v}); }
    else if(a==='start'){ const p=ST.blocks[blk].prints[rep-1]; if(p.start && !confirm('이미 시작 시각이 있습니다. 덮어쓸까요?')) return; await api('/api/print/start',{block:blk,rep:+rep}); }
    else if(a==='end'){ await api('/api/print/end',{block:blk,rep:+rep}); }
    else if(a==='probe'){ await api('/api/probe',{block:blk}); }
    else if(a==='verify'){ await api('/api/verify',{block:blk}); }
    else if(a==='photo'){ const p=ST.blocks[blk].prints[rep-1], had=shot==='top5'?p.photo5:p.photo;
      if(had && !confirm('이 칸에 이미 사진이 있습니다. 새로 올리면 옛 사진과 분석은 .old 로 비켜 두고 분석을 다시 해야 합니다. 계속할까요?')) return;
      pickPhoto(blk, rep, shot); }
    else if(a==='analyze'){ openAnalyze(blk, +rep, shot); }
    else if(a==='report'){ const j=await api('/api/report',{}); LAST.report=j.report; renderReport(); }
  }catch(_){}
});
function pickPhoto(blk, rep, shot){
  const inp=document.createElement('input'); inp.type='file'; inp.accept='image/*'; inp.capture='environment';
  inp.onchange=async ()=>{ const f=inp.files[0]; if(!f) return; toast('올리는 중…');
    try{ await api(`/api/photo?block=${blk}&rep=${rep}&shot=${shot}`, f, f.type || 'image/jpeg'); }catch(_){} };
  inp.click();
}
// ── 분석: 사진 위에서 모서리 4개 탭 ──
const CN=['좌앞','우앞','우뒤','좌뒤'];
async function openAnalyze(blk, rep, shot){
  const r = await fetch(`/api/photo-view?block=${blk}&rep=${rep}&shot=${shot}&k=${K}`);
  if(!r.ok){ const j=await r.json().catch(()=>({})); toast(j.error||'사진 없음', true); return; }
  const scale = parseFloat(r.headers.get('X-Scale')||'1');
  const blob = await r.blob(); const img = new Image(); img.src = URL.createObjectURL(blob);
  await img.decode();
  const pts=[];
  $('#mbox').innerHTML = `<div class="row"><b>${blk} ${rep}장 분석${shot==='top5'?' (5분 뒤)':''}</b><span id="mhint" class="muted"></span><span style="flex:1"></span>
    <button id="mundo">하나 취소</button><button class="main" id="mgo" disabled>분석</button><button id="mclose">닫기</button></div>
    <canvas id="mc"></canvas><div id="mres"></div>`;
  $('#modal').style.display='block';
  const c=$('#mc'); c.width=img.naturalWidth; c.height=img.naturalHeight; const g=c.getContext('2d');
  function draw(){ g.drawImage(img,0,0); g.lineWidth=Math.max(2,c.width/400);
    pts.forEach((p,i)=>{ g.fillStyle='#ff3b30'; g.beginPath(); g.arc(p[0],p[1],Math.max(6,c.width/120),0,7); g.fill();
      g.fillStyle='#fff'; g.font=`${Math.max(16,c.width/45)}px sans-serif`; g.fillText(CN[i], p[0]+10, p[1]-10); });
    if(pts.length>1){ g.strokeStyle='#ffcc00'; g.beginPath(); pts.forEach((p,i)=>i?g.lineTo(p[0],p[1]):g.moveTo(p[0],p[1])); if(pts.length===4) g.closePath(); g.stroke(); }
    $('#mhint').textContent = pts.length<4 ? `  판 모서리를 탭: ${CN[pts.length]} (${pts.length+1}/4)` : '  모서리 4개 완료';
    $('#mgo').disabled = pts.length!==4; }
  draw();
  // 그림은 테두리 안쪽(content box)에 그려진다: 테두리를 빼고 나눈다 (안 빼면 사진 축척이 휴대폰에서 +0.5%)
  c.onclick = ev=>{ if(pts.length>=4) return; const rc=c.getBoundingClientRect();
    pts.push([(ev.clientX-rc.left-c.clientLeft)*c.width/c.clientWidth, (ev.clientY-rc.top-c.clientTop)*c.height/c.clientHeight]); draw(); };
  $('#mundo').onclick=()=>{ pts.pop(); draw(); };
  $('#mclose').onclick=()=>{ $('#modal').style.display='none'; };
  $('#mgo').onclick=async ()=>{ $('#mres').innerHTML='<p class="muted">분석 중… (10~30초)</p>';
    try{ const j = await api('/api/analyze',{block:blk, rep:rep, shot:shot, corners: pts.map(p=>[p[0]/scale, p[1]/scale])});
      const m=j.result.metrics, f=(v,d)=>v==null?'-':(+v).toFixed(d);
      const main = j.result.kind==='outline'
        ? `비드 폭 평균 <b>${f(m.bead_w_mean_mm,2)} mm</b> · 이방성(가로로 놓인 비드 − 경사 따라 놓인 비드) <b>${f(m.bead_aniso_mm,2)} mm</b> ·
           아래−위 <b>${f(m.bead_w_downup_mm,2)} mm</b> · 위치 오차 ${f(m.offset_along_mm,2)} mm <span class="muted">(쓴 각도 ${f(m.bead_n_deg,0)}°)</span>`
        : `채움 <b>${f(m.fill_pct,1)}%</b> · 과압출 <b>${f(m.over_pct,1)}%</b> · 부족 <b>${f(m.under_pct,1)}%</b> ·
           아래-위 퍼짐 <b>${f(m.asym_spread_mm,2)} mm</b> · 늘어남 <b>${f(m.elongation_rel,3)}</b> · 위치 오차 ${f(m.offset_along_mm,2)} mm`;
      $('#mres').innerHTML = `<p>${main}
        <span class="muted">(채널 ${esc(j.result.segmentation.channel)}, 분리도 ${f(j.result.segmentation.eta,2)}${j.result.segmentation.eta<0.5?' ⚠ 낮음 — 겹친 그림 확인':''}${j.result.plate_source==='measured'?'':' · ⚠ 판 실측 치수 없음 (A 칸) — 교시 크기로 폄'})</span></p>
        <p class="muted">초록=맞음 · 빨강=과압출 · 파랑=부족 · 노랑 화살표=경사 아래</p>
        <img class="fig" src="/files/${encodeURIComponent(j.result.overlay).replace(/%2F/g,'/')}?k=${K}&t=${Date.now()}">`;
    }catch(_){ $('#mres').innerHTML=''; } };
}
// ── 논문 체크리스트 탭 ──
let PAPER=null, TAB='sweep';
function setTab(t){ TAB=t; $('#app').style.display=t==='sweep'?'':'none'; $('#paper').style.display=t==='paper'?'':'none';
  $('#mixrow').style.display=t==='sweep'?'':'none';
  $('#tabSweep').classList.toggle('on',t==='sweep'); $('#tabPaper').classList.toggle('on',t==='paper');
  try{ localStorage.setItem('sweepTab', t); }catch(_){}
  if(t==='paper') loadPaper(); }
$('#tabSweep').onclick=()=>setTab('sweep'); $('#tabPaper').onclick=()=>setTab('paper');
async function loadPaper(){ const r=await fetch('/api/paper?k='+K); const j=await r.json(); if(!r.ok){toast(j.error||'오류',true);return;} PAPER=j; renderPaper(); }
function renderPaper(){
  const P=PAPER, ck=P.state.checks||{}; let total=0, done=0, h='';
  for(const s of P.sections) for(const it of s.items){ total++; if(ck[it[0]]) done++; }
  h += `<section><h2>진행 ${done} / ${total}</h2><div class="prog"><div style="width:${Math.round(100*done/Math.max(total,1))}%"></div></div>
        <div class="muted">체크는 여기서 직접 합니다. 회색·초록 표시는 스윕 기록을 보고 자동으로 붙는 진행 상황입니다.</div></section>`;
  for(const s of P.sections){
    h += `<section><h2>${esc(s.title)}</h2>`;
    for(const [k,t,auto] of s.items){
      const a = auto ? P.auto[auto] : null;
      h += `<label class="chk"><input type="checkbox" data-pkey="${k}" ${ck[k]?'checked':''}><span>${esc(t)}${a?`<span class="chip ${a.done?'done':''}">${a.done?'✓ ':''}${esc(a.text)}</span>`:''}</span></label>`;
    }
    h += '</section>';
  }
  h += `<section><h2>원고·노트 읽기</h2>${P.notes.map(n=>`<div><a href="/paper-files/${encodeURIComponent(n)}?k=${K}" target="_blank">${esc(n)}</a></div>`).join('')}</section>`;
  h += `<section><h2>논문 메모 (자동 저장)</h2><textarea data-pmemo="1">${esc(P.state.memo||'')}</textarea></section>`;
  $('#paper').innerHTML = h;
}
document.addEventListener('change', async e=>{ const el=e.target; if(!el.dataset.pkey) return;
  try{ const j=await api('/api/paper/set',{key:el.dataset.pkey, value:el.checked}); PAPER=j.paper; renderPaper(); }catch(_){ el.checked=!el.checked; } });
let ptmr=null;
document.addEventListener('input', e=>{ const el=e.target; if(!el.dataset.pmemo) return; clearTimeout(ptmr);
  ptmr=setTimeout(()=>api('/api/paper/set',{key:'memo', value:el.value}).catch(()=>{}), 600); });
(async()=>{
  if(window.BOOT){ META=BOOT.meta; ST=BOOT.state; LAST={report:BOOT.report, files:BOOT.report_files}; PAPER=BOOT.paper; }
  else{
    const r = await fetch('/api/meta?k='+K); META = await r.json();
    if(!r.ok){ $('#app').textContent = META.error || '열쇠가 틀렸습니다'; return; }
    const s = await (await fetch('/api/state?k='+K)).json(); ST = s.state; LAST={report:s.report, files:s.report_files};
  }
  $('#lan').textContent = '노트북·휴대폰에서: ' + META.lan_url;
  render(); setInterval(refresh, 5000); setInterval(tickDue, 15000);
  let t0 = location.hash==='#paper' ? 'paper' : 'sweep';
  if(!location.hash){ try{ t0=localStorage.getItem('sweepTab')||'sweep'; }catch(_){} }
  if(t0==='paper' && PAPER){ TAB='paper'; $('#app').style.display='none'; $('#paper').style.display=''; $('#mixrow').style.display='none';
    $('#tabSweep').classList.remove('on'); $('#tabPaper').classList.add('on'); renderPaper(); }
  else setTab(t0);
})();
</script></body></html>"""


# ─────────────────────────── 실행 ───────────────────────────

def serve(port=PORT, host="0.0.0.0"):
    key = load_key()
    svc = SweepService()
    httpd, lan_url = make_server(svc, key, host, port)
    print(f"경사각 스윕 체크리스트 웹: {lan_url}  (이 PC: http://localhost:{port}/?k={key})", flush=True)
    httpd.serve_forever()


def open_ui(port=PORT):
    key = load_key()
    if not port_open(port):
        os.makedirs(os.path.dirname(LOG_FILE), exist_ok=True)
        with open(LOG_FILE, "a", encoding="utf-8") as log:
            subprocess.Popen([sys.executable, os.path.abspath(__file__), "--serve", "--port", str(port)],
                             stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                             start_new_session=True)
        for _ in range(50):
            if port_open(port):
                break
            time.sleep(0.1)
    W.open_path(f"http://localhost:{port}/?k={key}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--serve", action="store_true", help="서버를 앞에서 돌린다")
    ap.add_argument("--open", action="store_true", help="서버가 없으면 뒤에서 띄우고 브라우저를 연다")
    ap.add_argument("--url", action="store_true", help="노트북·휴대폰용 주소를 출력")
    ap.add_argument("--port", type=int, default=PORT)
    a = ap.parse_args(argv)
    if a.url:
        print(f"http://{lan_ip()}:{a.port}/?k={load_key()}")
        return 0
    if a.serve:
        serve(a.port)
        return 0
    open_ui(a.port)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
