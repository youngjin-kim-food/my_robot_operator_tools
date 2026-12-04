#!/usr/bin/env python3
"""인쇄할 때 자동으로 찍기 (2026-12-04).

대시보드에서 인쇄(원 그리기, Run Stacking, STL 궤적, 펠티어 원 그리기)를 시작하면 관제 카메라 서버가
  - 시작과 끝에 사진 한 장씩 (카메라마다. 시각 글자가 없는 깨끗한 사진, 화질 95)
  - 그 사이 1초에 한 장씩 모아 빨리 감기 영상 (10배속, H.264 mp4)
  - 끝난 뒤 Gemini 깊이 한 장 (camera_depth 의 장면 원본: 나중에 높이를 잴 수 있다)
을 찍어 그 인쇄의 기록 폴더에 넣는다.
    ~/experiment_records/auto/<런 번호>/camera/         (대시보드가 시작한 인쇄)
    ~/experiment_records/camera_runs/<시각>_<이름표>/   (화면에서 손으로 시작했거나 기록 폴더를 못 찾았을 때)
폴더 안: cam1_* = 재는 카메라(Gemini 2 컬러), cam2_* = 전체 보기 카메라(둘째 USB 카메라),
         camera.json = 무엇을 언제 찍었는지 (파일마다 sha256).

구조:
  - 이 파일의 Recorder 는 관제 카메라 서버(camera_web.py) 안에서 돈다. 카메라는 서버만 연다.
  - 대시보드의 런 감싸기(launcher_gui._report_run_command)가 인쇄 앞뒤로 이 파일을 '알림'으로 부른다:
        python3 camera_run.py start --id <런 번호> --type shape --name shape_circle --log <로그> --pid <셸>
        python3 camera_run.py stop  --id <런 번호> --rc <종료 코드> --log <로그>
    시작 알림은 뒤에서 돌고 로봇 쪽을 기다리게 하지 않는다. 서버가 꺼져 있으면 띄운다.
  - 끝 알림이 안 와도 (터미널을 닫음) 그 셸이 사라지면 스스로 마무리한다. 2시간을 넘으면 끊는다.
  - 찍는 동안 사진은 바로 디스크에 쓴다. 서버가 죽어도 찍은 것은 남고, 다시 뜰 때 영상으로 묶는다.
  - 영상 만들기는 따로 띄운 프로세스가 한다 (우선순위를 낮추고 CPU 2개만 쓴다: 로봇 제어를 안 밀어낸다).

⚠️ 로봇을 움직이는 명령은 없다. 카메라 사진·영상만.
⚠️ 맨 위에서는 표준 라이브러리만 불러온다: 알림은 빨리 떠야 하고, numpy·OpenCV 사정으로 죽으면 안 된다.
"""
import argparse
import glob
import hashlib
import json
import os
import re
import secrets
import shutil
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from datetime import datetime

PORT = 8766                         # camera_web.PORT 와 같아야 한다 (시험이 본다)
HOME = os.path.expanduser("~")
CONF_DIR = os.path.join(HOME, ".config", "my_robot_operator_tools")
KEY_FILE = os.path.join(CONF_DIR, "sweep_web_key")
SETTINGS_FILE = os.path.join(CONF_DIR, "camera_web.json")
LOG_FILE = os.path.join(HOME, ".cache", "my_robot_operator_tools", "camera_web.log")
RUNS_DIR = os.path.join(HOME, "experiment_records", "camera_runs")
ARCHIVE_DIR = os.path.join(HOME, "experiment_records", "auto")      # archive_run_outputs.py 가 런마다 폴더를 만든다
SERVER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "camera_web.py")

FRAME_PERIOD_S = 1.0                # 인쇄 중 이 간격으로 한 장씩
VIDEO_FPS = 10                      # 영상은 초당 이만큼 넘긴다 (1초에 한 장이면 10배속)
VIDEO_MAX_WIDTH = 1280              # 영상은 가로를 이만큼까지 줄인다 (자세히 볼 것은 시작·끝 사진: 원래 크기)
VIDEO_DENOISE = (5, 30, 3)          # 영상에 넣기 전 잡음 거르기 (가장자리는 살리는 양방향 필터: 지름, 색 차이, 거리)
# 왜 줄이고 거르나 (2026-12-04 실측, 실험실 조명): 1초 간격의 두 장은 가만히 있는 장면도 잡음·조명 깜박임으로
# 평균 6~11 만큼 다르다. 그대로 넣으면 H.264 가 그 잡음을 다 담아 한 장에 59 kB(1280x720)·124 kB(1920x1200)가
# 된다 (JPEG 과 비슷). 줄이고 거르면 29 kB·20 kB: 20분 인쇄가 카메라 둘에 약 60 MB.
STILL_QUALITY = 95                  # 시작·끝 사진의 JPEG 화질
MAX_RUN_S = 2 * 3600                # 이보다 길면 끊는다 (터미널을 켜 둔 채 잊었을 때 디스크를 지킨다)
MIN_FREE_BYTES = 2 * 1000 ** 3      # 디스크 여유가 이보다 적으면 시작하지 않는다 (절반 아래로 내려가면 끊는다)
START_STILL_WAIT_S = 15.0           # 시작 사진: 카메라가 켜지기를 이만큼 기다린다
ENCODE_NICE = 15
ENCODE_CPUS = 2
KEEP_DONE = 30                      # 끝난 기록을 이만큼 기억한다 (늦게 온 끝 알림이 폴더를 옮길 때 쓴다)

END_SIGNAL = "인쇄가 끝남"
END_MANUAL = "손으로 끝냄"
END_REPLACED = "다음 인쇄가 시작됨"
END_GONE = "터미널이 닫힘 (끝 알림 없음)"
END_TOO_LONG = "너무 길어서 끊음"
END_DISK = "디스크 여유가 부족해서 끊음"
END_CRASH = "카메라 서버가 중간에 꺼짐"
NORMAL_ENDS = (END_SIGNAL, END_MANUAL)

MANIFEST = "camera.json"
STATE = "state.json"
INDEX = "index.jsonl"
NOTE = ("cam1 = 재는 카메라(Gemini 2 컬러), cam2 = 전체 보기 카메라. 사진·영상은 화면에 보이던 방향 그대로다 "
        "(rotate180 이 참이면 180° 돌린 것). *_start.jpg·*_end.jpg 는 시각 글자가 없는 사진, 영상에는 왼쪽 아래에 "
        "찍은 시각이 있다. 영상은 가로 1280 까지 줄이고 잡음을 살짝 거른 것이라, 자세히 볼 때는 사진을 쓴다. *_times.csv 의 줄 번호 = 영상의 몇 번째 장, time = 그 장을 받은 시각 (실제 찍힌 때보다 "
        "0.1~0.2초 늦을 수 있다). depth_after.npz 는 camera_depth.Scene.load 로 연다 (깊이 mm + 컬러 + 보정값, "
        "depth_after.jpg 는 그 컬러 사진이고 돌리지 않은 원래 방향이다).")


def now_iso():
    return datetime.now().astimezone().isoformat(timespec="milliseconds")


def safe_name(text, limit=40):
    """폴더·파일 이름에 써도 되는 글자만 남긴다 (한글은 된다)."""
    return re.sub(r"[^0-9A-Za-z가-힣._+-]+", "_", str(text or "").strip())[:limit].strip("_.")


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _csv_ends(path):
    """시각표(cam<n>_times.csv)의 첫 장과 끝 장 시각. 못 읽으면 (None, None)."""
    try:
        with open(path, encoding="utf-8") as f:
            rows = [ln.split(",") for ln in f.read().splitlines()[1:] if ln.count(",") >= 2]
        return (rows[0][1], rows[-1][1]) if rows else (None, None)
    except OSError:
        return None, None


def pid_alive(pid):
    try:
        return os.path.exists(f"/proc/{int(pid)}")
    except (TypeError, ValueError):
        return False


# ─────────────────────────── 영상 만들기 (따로 띄운 프로세스) ───────────────────────────

ENCODE_MARK = "ENCODE_RESULT: "
CODECS = (("avc1", ".mp4"), ("mp4v", ".mp4"), ("MJPG", ".avi"))     # 앞의 것이 안 되면 다음 것 (avc1 = 브라우저에서 바로 재생)


def encode_frames(frames_dir, out_stem, fps=VIDEO_FPS, codecs=CODECS):
    """frames_dir 의 사진(이름 순서)을 영상 하나로. {"ok", "file", "codec", "frames", "skipped", "size"} 또는 {"ok": False, "why"}.

    만든 뒤 다시 열어 장수를 센다 (맞아야 ok). 못 읽는 사진은 건너뛰고 이름을 skipped 에 적는다.
    """
    import cv2
    files = sorted(glob.glob(os.path.join(glob.escape(frames_dir), "*.jpg")))
    first = None
    for f in files:
        first = cv2.imread(f)
        if first is not None:
            break
    if first is None:
        return {"ok": False, "why": "읽을 수 있는 사진이 없습니다"}
    h, w = first.shape[:2]
    if w > VIDEO_MAX_WIDTH:
        h, w = int(round(h * VIDEO_MAX_WIDTH / w)), VIDEO_MAX_WIDTH
    w, h = w - w % 2, h - h % 2                             # H.264 는 짝수 크기만 받는다
    why = "영상을 만들 수 있는 방식이 없습니다"
    for fourcc, ext in codecs:
        path = out_stem + ext
        wr = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*fourcc), float(fps), (w, h))
        if not wr.isOpened():
            wr.release()
            _remove(path)
            continue
        written, skipped = 0, []
        for f in files:
            img = cv2.imread(f)
            if img is None:
                skipped.append(os.path.basename(f))
                continue
            if img.shape[:2] != (h, w):                     # 큰 화면을 줄이거나, 도중에 카메라 크기가 바뀌었다
                img = cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA)
            wr.write(cv2.bilateralFilter(img, *VIDEO_DENOISE))
            written += 1
        wr.release()
        cap = cv2.VideoCapture(path)
        got = int(cap.get(cv2.CAP_PROP_FRAME_COUNT)) if cap.isOpened() else 0
        readable = cap.read()[0] if cap.isOpened() else False
        cap.release()
        if written and got == written and readable:
            return {"ok": True, "file": os.path.basename(path), "codec": fourcc, "frames": written,
                    "skipped": skipped, "size": [w, h]}
        why = f"{fourcc}: 쓴 장수 {written}, 다시 읽은 장수 {got}"
        _remove(path)
    return {"ok": False, "why": why}


def _remove(path):
    try:
        os.remove(path)
    except OSError:
        pass


def encode_main(frames_dir, out_stem, fps):
    """따로 띄운 프로세스의 몸통: 우선순위를 낮추고 CPU 를 몇 개만 쓴 뒤 영상을 만든다."""
    try:
        os.nice(ENCODE_NICE)
    except OSError:
        pass
    try:
        cpus = sorted(os.sched_getaffinity(0))
        if len(cpus) > ENCODE_CPUS:
            os.sched_setaffinity(0, set(cpus[-ENCODE_CPUS:]))
    except (AttributeError, OSError):
        pass
    try:
        res = encode_frames(frames_dir, out_stem, fps)
    except Exception as exc:                                # noqa: BLE001  까닭을 부모에게 말하고 끝낸다
        res = {"ok": False, "why": f"{type(exc).__name__}: {exc}"}
    print(ENCODE_MARK + json.dumps(res, ensure_ascii=False), flush=True)
    return 0 if res.get("ok") else 1


def encode_subprocess(frames_dir, out_stem, fps=VIDEO_FPS, timeout=None):
    n = len(glob.glob(os.path.join(glob.escape(frames_dir), "*.jpg")))
    timeout = timeout or 120 + n * 1.0
    try:
        r = subprocess.run([sys.executable, os.path.abspath(__file__), "--encode", frames_dir, out_stem,
                            "--fps", str(fps)], capture_output=True, text=True, timeout=timeout,
                           stdin=subprocess.DEVNULL)
    except subprocess.TimeoutExpired:
        for _c, ext in CODECS:
            _remove(out_stem + ext)
        return {"ok": False, "why": f"{int(timeout)}초 안에 안 끝났습니다"}
    for ln in reversed(r.stdout.splitlines()):
        if ln.startswith(ENCODE_MARK):
            try:
                return json.loads(ln[len(ENCODE_MARK):])
            except ValueError:
                break
    for _c, ext in CODECS:
        _remove(out_stem + ext)
    return {"ok": False, "why": f"영상 프로세스가 죽었습니다 (종료 {r.returncode}): "
                                + (r.stderr.strip().splitlines() or ["까닭 모름"])[-1][:200]}


# ─────────────────────────── 녹화기 (카메라 서버 안에서 돈다) ───────────────────────────

class Run:
    """찍기 한 번 (인쇄 하나)."""

    def __init__(self, rid, folder, rtype="", name="", source="manual", label="", pid=None, log=None):
        self.id, self.dir, self.key = rid, folder, f"{rid}-{secrets.token_hex(3)}"
        self.type, self.name, self.source, self.label = rtype, name, source, label
        self.pid, self.log = pid, log
        self.t0, self.started_at, self.started_epoch = time.monotonic(), now_iso(), time.time()
        self.t_end, self.ended_at, self.duration_s = None, None, None
        self.reason, self.rc, self.with_depth, self.live = "", None, True, True
        self.counts, self.seq, self.first_at, self.last_at, self.info = {}, {}, {}, {}, {}
        self.stills, self.notes, self.flags, self.manifest = {}, [], set(), {}
        self.lock, self.wake = threading.Lock(), threading.Event()    # lock: 사진 쓰기·마무리·폴더 옮기기가 안 겹치게
        self.closed, self.status, self.placed, self.thread = False, "recording", False, None

    def note(self, text):
        if len(self.notes) < 60:
            self.notes.append(f"{datetime.now().strftime('%H:%M:%S')} {text}")

    def state_doc(self):
        return {"id": self.id, "key": self.key, "type": self.type, "name": self.name, "source": self.source,
                "label": self.label, "pid": self.pid, "log": self.log, "started_at": self.started_at,
                "started_epoch": self.started_epoch, "status": "recording"}


class Recorder:
    """인쇄 하나를 찍어 기록 폴더에 넣는다. 한 번에 하나만 찍고, 마무리(영상 만들기)는 뒤에서 차례로 한다.

    cams: {카메라 번호: 서비스}. 서비스는 hold(±1) 켜 두기, grab() → (jpeg, 번호), still(timeout) → BGR 배열,
    status() 를 가진다 (camera_web.CameraService). depth(): 깊이 장면을 찍어 돌려주는 함수 (없으면 안 찍는다).
    enabled(): 자동 찍기가 켜져 있나 (꺼져 있으면 대시보드의 시작 알림을 무시한다. 손으로 시작은 된다).
    """

    def __init__(self, cams, depth=None, runs_dir=RUNS_DIR, archive_dir=ARCHIVE_DIR, period=FRAME_PERIOD_S,
                 video_fps=VIDEO_FPS, encoder=encode_subprocess, alive=pid_alive, max_run_s=MAX_RUN_S,
                 min_free=MIN_FREE_BYTES, enabled=lambda: True, name_of=None, still_wait_s=START_STILL_WAIT_S):
        self.cams = {n: c for n, c in cams.items() if c is not None}
        self.depth, self.runs_dir, self.archive_dir = depth, runs_dir, archive_dir
        self.period, self.video_fps, self.encoder, self.alive = period, video_fps, encoder, alive
        self.max_run_s, self.min_free, self.enabled, self.name_of = max_run_s, min_free, enabled, name_of
        self.still_wait_s = still_wait_s
        self.lock = threading.Lock()            # active, jobs, done, rev, problem
        self.finish_lock = threading.Lock()     # 마무리는 한 번에 하나 (깊이 찍기·영상 만들기가 안 겹치게)
        self.active, self.jobs, self.done, self.rev, self.problem = None, 0, {}, 0, None

    # ── 밖에서 부르는 것
    def start(self, run_id="", rtype="", name="", source="manual", label="", pid=None, log=None):
        """찍기 시작. {"ok": True, "id", "dir"} 또는 {"ok": False, "why"}."""
        source = "launcher" if source == "launcher" else "manual"
        if source == "launcher" and not self.enabled():
            return {"ok": False, "why": "자동 찍기가 꺼져 있습니다", "off": True}
        label = safe_name(label)
        rid = safe_name(run_id, 60)
        if not rid:
            rid = datetime.now().strftime("%Y%m%d_%H%M%S") + ("_" + label if label else "")
        try:
            pid = int(pid) if pid not in (None, "") else None
        except (TypeError, ValueError):
            pid = None
        if source == "launcher" and pid is not None and not self.alive(pid):
            # 인쇄가 바로 끝나서(실패) 끝 알림까지 지나간 뒤에 시작 알림이 왔다: 찍을 것이 없다.
            # 받아 주면 바로 '터미널이 닫힘' 으로 끝나는 빈 기록(깊이 한 장 포함)만 생긴다.
            why = "시작 알림이 왔을 때 인쇄가 이미 끝나 있었습니다 (터미널이 닫힘)"
            with self.lock:
                if self.active is None or self.active.id != rid:
                    self.problem = {"at": now_iso(), "id": rid, "why": why}
            return {"ok": False, "why": why}
        with self.lock:
            old = self.active
            if old is not None and old.id == rid:
                return {"ok": True, "id": rid, "dir": old.dir, "again": True}       # 같은 알림이 두 번 왔다
            if old is not None and source == "manual":
                return {"ok": False, "why": "이미 찍는 중입니다"}
            try:
                os.makedirs(self.runs_dir, exist_ok=True)
                free = shutil.disk_usage(self.runs_dir).free
                if free < self.min_free:
                    raise OSError(f"디스크 여유가 부족합니다 ({free / 1e9:.1f} GB 남음)")
                folder, n = os.path.join(self.runs_dir, rid), 1
                while os.path.exists(folder):
                    n += 1
                    folder = os.path.join(self.runs_dir, f"{rid}_n{n}")
                os.makedirs(folder)
                run = Run(rid, folder, safe_name(rtype), safe_name(name, 60), source, label, pid,
                          str(log) if log else None)
                self._write_json(os.path.join(folder, STATE), run.state_doc())
            except OSError as exc:
                self.problem = {"at": now_iso(), "id": rid, "why": str(exc)}
                return {"ok": False, "why": str(exc)}
            if old is not None:                                                     # 앞의 것은 끝내고 새로 찍는다
                self._end_locked(old, END_REPLACED)
            self.active, self.problem = run, None
            for cam in self.cams.values():
                cam.hold(1)
            run.thread = threading.Thread(target=self._record, args=(run,), daemon=True)
            run.thread.start()
        return {"ok": True, "id": run.id, "dir": run.dir}

    def stop(self, run_id=None, rc=None, log=None, reason=""):
        """찍기 끝. 번호를 주면 그 인쇄만, 안 주면 지금 찍는 것을 끝낸다. 마무리는 뒤에서 한다."""
        rid = safe_name(run_id, 60) if run_id else ""
        try:
            rc = int(rc) if rc not in (None, "") else None
        except (TypeError, ValueError):
            rc = None
        with self.lock:
            run = self.active
            if run is not None and (not rid or run.id == rid):
                if log and not run.log:
                    run.log = str(log)
                self._end_locked(run, reason or (END_SIGNAL if rid else END_MANUAL), rc)
                return {"ok": True, "id": run.id, "dir": run.dir, "dest": self._dest_hint(run)}
            late = self.done.get(rid) if rid else None
        if late is not None:
            return self._late_stop(late, rc, log)
        return {"ok": False, "why": "찍는 중인 것이 없습니다"}

    def state(self):
        with self.lock:
            run, act = self.active, None
            if run is not None:
                act = {"id": run.id, "name": run.name or run.label, "source": run.source,
                       "elapsed_s": round(time.monotonic() - run.t0, 1),
                       "frames": {str(n): c for n, c in sorted(run.counts.items())}}
            return {"enabled": bool(self.enabled()), "active": act, "finishing": self.jobs, "rev": self.rev,
                    "problem": self.problem}

    def recent(self, n=6):
        """최근에 끝난 기록, 새것부터. 폴더가 없어진 것은 뺀다."""
        try:
            with open(os.path.join(self.runs_dir, INDEX), "rb") as f:
                f.seek(0, os.SEEK_END)
                f.seek(max(0, f.tell() - 256 * 1024))
                lines = f.read().decode("utf-8", errors="replace").splitlines()
        except OSError:
            return []
        seen = {}
        for ln in lines:
            try:
                rec = json.loads(ln)
                seen.pop(rec["key"], None)                  # 같은 기록이 다시 적혔으면 (폴더를 옮김) 나중 것
                seen[rec["key"]] = rec
            except (ValueError, KeyError, TypeError):
                continue
        out = [r for r in reversed(list(seen.values())) if os.path.isdir(str(r.get("dir", "")))]
        return out[:n]

    def find(self, key):
        for rec in self.recent(200):
            if rec.get("key") == key:
                return rec
        return None

    def recover(self):
        """찍는 도중에 서버가 꺼졌던 기록을 마무리한다 (서버를 띄울 때 한 번). 찍어 둔 사진으로 영상을 만든다."""
        found = 0
        for st in sorted(glob.glob(os.path.join(glob.escape(self.runs_dir), "*", STATE))):
            try:
                with open(st, encoding="utf-8") as f:
                    d = json.load(f)
                folder = os.path.dirname(st)
                run = Run(safe_name(d.get("id"), 60) or os.path.basename(folder), folder, d.get("type") or "",
                          d.get("name") or "", d.get("source") or "manual", d.get("label") or "",
                          d.get("pid"), d.get("log"))
                run.key = d.get("key") or run.key
                run.started_at = d.get("started_at") or run.started_at
                run.started_epoch = float(d.get("started_epoch") or run.started_epoch)
            except (OSError, ValueError, TypeError, AttributeError):
                continue
            last = run.started_epoch
            for n in (1, 2):
                files = glob.glob(os.path.join(glob.escape(folder), f"cam{n}_frames", "*.jpg"))
                if files:
                    run.counts[n] = len(files)
                    last = max(last, max(os.path.getmtime(p) for p in files))
                    run.first_at[n], run.last_at[n] = _csv_ends(os.path.join(folder, f"cam{n}_times.csv"))
                for which in ("start", "end"):
                    if os.path.isfile(os.path.join(folder, f"cam{n}_{which}.jpg")):
                        run.stills[(n, which)] = f"cam{n}_{which}.jpg"
            run.live, run.closed, run.status, run.reason = False, True, "finishing", END_CRASH
            run.ended_at = datetime.fromtimestamp(last).astimezone().isoformat(timespec="milliseconds")
            run.duration_s = round(max(0.0, last - run.started_epoch), 1)
            with self.lock:
                self.jobs += 1
                self._remember(run)
            threading.Thread(target=self._finish, args=(run,), daemon=True).start()
            found += 1
        return found

    def wait_idle(self, timeout=30.0):
        """찍는 것도 마무리 중인 것도 없을 때까지 기다린다 (시험용)."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                if self.active is None and self.jobs == 0:
                    return True
            time.sleep(0.02)
        return False

    # ── 안쪽
    @staticmethod
    def _write_json(path, doc):
        tmp = path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(doc, f, ensure_ascii=False, indent=2)
        os.replace(tmp, path)

    def _remember(self, run):
        self.done.pop(run.id, None)
        self.done[run.id] = run
        while len(self.done) > KEEP_DONE:
            self.done.pop(next(iter(self.done)))

    def _end_locked(self, run, reason, rc=None):
        """찍기를 닫고 마무리를 뒤에서 시작한다. self.lock 을 쥔 채 부른다."""
        with run.lock:
            run.closed = True
        run.t_end, run.ended_at = time.monotonic(), now_iso()
        run.duration_s = round(run.t_end - run.t0, 1)
        run.reason, run.rc, run.status = reason, rc, "finishing"
        run.with_depth = reason not in (END_REPLACED, END_DISK)     # 다음 인쇄가 이미 돌고 있으면 깊이는 안 찍는다
        run.wake.set()
        if self.active is run:
            self.active = None
        self.jobs += 1
        self._remember(run)
        threading.Thread(target=self._finish, args=(run,), daemon=True).start()

    def _record(self, run):
        """찍는 동안 도는 줄: 시작 사진, 1초에 한 장, 스스로 끝내야 하는지 살피기."""
        need_still, lost, k = dict(self.cams), set(), 0
        while not run.closed:
            elapsed = time.monotonic() - run.t0
            for n in sorted(need_still):                    # 시작 사진: 카메라가 켜지는 대로 한 번
                cam = need_still[n]
                if cam.grab()[0] is not None:
                    self._take_still(run, n, cam, "start")
                    del need_still[n]
                elif elapsed > self.still_wait_s:
                    run.note(f"cam{n} 시작 사진 없음: {cam.status().get('state', '')}")
                    del need_still[n]
            for n, cam in self.cams.items():
                jpeg, seq = cam.grab()
                if jpeg is None:
                    if run.counts.get(n) and n not in lost:
                        lost.add(n)
                        run.note(f"cam{n} 영상이 끊김: {cam.status().get('state', '')}")
                    continue
                if seq == run.seq.get(n):
                    continue
                if n in lost:
                    lost.discard(n)
                    run.note(f"cam{n} 영상이 다시 옴")
                self._write_frame(run, n, cam, jpeg, seq)
            why = ""
            if elapsed > self.max_run_s:
                why = END_TOO_LONG
            elif run.pid and not self.alive(run.pid):
                why = END_GONE
            elif k % 30 == 29 and self._free() < self.min_free / 2:
                why = END_DISK
            if why:
                self.stop(run.id, reason=why)
                return
            k += 1
            delay = run.t0 + k * self.period - time.monotonic()
            if delay < -5 * self.period:                    # 한참 밀렸다 (PC 가 멈췄다 깼다): 지금부터 다시 센다
                k = int((time.monotonic() - run.t0) / self.period) + 1
                delay = run.t0 + k * self.period - time.monotonic()
            if delay > 0:
                run.wake.wait(delay)

    def _free(self):
        try:
            return shutil.disk_usage(self.runs_dir).free
        except OSError:
            return float("inf")

    def _write_frame(self, run, n, cam, jpeg, seq):
        with run.lock:
            if run.closed:
                return
            idx = run.counts.get(n, 0) + 1
            at, el = now_iso(), time.monotonic() - run.t0
            try:
                d = os.path.join(run.dir, f"cam{n}_frames")
                if idx == 1:
                    os.makedirs(d, exist_ok=True)
                with open(os.path.join(d, f"{idx:06d}.jpg"), "wb") as f:
                    f.write(jpeg)
                with open(os.path.join(run.dir, f"cam{n}_times.csv"), "a", encoding="utf-8") as f:
                    if idx == 1:
                        f.write("frame,time,elapsed_s\n")
                    f.write(f"{idx},{at},{el:.3f}\n")
            except OSError as exc:
                if ("write_error", n) not in run.flags:
                    run.flags.add(("write_error", n))
                    run.note(f"cam{n} 사진을 못 씀: {exc}")
                return
            if idx == 1:
                run.first_at[n] = at
                run.info[n] = self._describe(n, cam)
            run.counts[n], run.seq[n], run.last_at[n] = idx, seq, at

    def _describe(self, n, cam):
        st = cam.status()
        d = {"source": st.get("source", ""), "size": [st.get("width", 0), st.get("height", 0)],
             "rotate180": bool(st.get("rotate180"))}
        if self.name_of is not None:
            try:
                d["name"] = self.name_of(n) or ""
            except Exception:                               # noqa: BLE001  이름을 못 얻어도 찍기는 계속
                d["name"] = ""
        return d

    def _take_still(self, run, n, cam, which, timeout=2.0):
        """깨끗한 사진 한 장을 cam<n>_<which>.jpg 로. 남겼으면 True."""
        import cv2
        try:
            frame = cam.still(timeout)
            if frame is None:
                run.note(f"cam{n} {'시작' if which == 'start' else '끝'} 사진 없음: {cam.status().get('state', '')}")
                return False
            ok, buf = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY), STILL_QUALITY])
            if not ok:
                raise OSError("JPEG 로 못 바꿈")
            name = f"cam{n}_{which}.jpg"
            with open(os.path.join(run.dir, name), "wb") as f:
                f.write(buf.tobytes())
            run.stills[(n, which)] = name
            if n not in run.info:
                run.info[n] = self._describe(n, cam)
            return True
        except (OSError, cv2.error) as exc:
            run.note(f"cam{n} {which} 사진을 못 남김: {exc}")
            return False

    def _take_depth(self, run):
        import cv2
        t = time.monotonic()
        try:
            scene = self.depth()
        except Exception as exc:                            # noqa: BLE001  깊이를 못 찍어도 나머지는 남긴다
            run.note(f"깊이를 못 찍음: {exc}")
            return {"error": str(exc)}
        try:
            scene.save(os.path.join(run.dir, "depth_after.npz"))
            rec = {"file": "depth_after.npz", "at": scene.meta.get("at") or now_iso(),
                   "after_end_s": round(t - run.t_end, 1), "camera": scene.meta}
            if scene.color is not None and cv2.imwrite(os.path.join(run.dir, "depth_after.jpg"), scene.color,
                                                       [int(cv2.IMWRITE_JPEG_QUALITY), 92]):
                rec["preview"] = "depth_after.jpg"
            return rec
        except (OSError, cv2.error) as exc:
            run.note(f"깊이를 못 남김: {exc}")
            return {"error": str(exc)}

    def _make_video(self, run, n):
        """모은 사진 → 영상. 잘 됐으면 사진 폴더를 지운다 (영상에 다 들어 있다). 카메라 하나의 기록을 돌려준다."""
        frames_dir = os.path.join(run.dir, f"cam{n}_frames")
        count = len(glob.glob(os.path.join(glob.escape(frames_dir), "*.jpg")))
        rec = dict(run.info.get(n) or {}, frames=count)
        for which in ("start", "end"):
            if (n, which) in run.stills:
                rec[which] = run.stills[(n, which)]
        if count:
            rec.update(first_frame_at=run.first_at.get(n), last_frame_at=run.last_at.get(n))
            if os.path.isfile(os.path.join(run.dir, f"cam{n}_times.csv")):
                rec["times"] = f"cam{n}_times.csv"
        if count < 2:
            if count:
                rec["frames_dir"] = f"cam{n}_frames"
                run.note(f"cam{n} 사진이 {count}장뿐이라 영상은 안 만듦")
            for _c, ext in CODECS:                          # 마무리 도중에 꺼졌다 되살린 기록: 영상은 이미 있다
                if not count and "video" not in rec and os.path.isfile(os.path.join(run.dir, f"cam{n}_timelapse{ext}")):
                    rec["video"] = f"cam{n}_timelapse{ext}"
            return rec
        res = self.encoder(frames_dir, os.path.join(run.dir, f"cam{n}_timelapse"), self.video_fps)
        if res.get("ok") and res.get("frames", 0) + len(res.get("skipped") or []) == count:
            rec.update(video=res["file"], codec=res.get("codec"), video_frames=res["frames"],
                       video_size=res.get("size"))
            if res.get("skipped"):
                rec["skipped"] = res["skipped"]
                run.note(f"cam{n} 영상에서 빠진 사진 (못 읽음): {', '.join(res['skipped'][:5])}")
            shutil.rmtree(frames_dir, ignore_errors=True)
        else:
            why = res.get("why") or f"장수가 안 맞음 (사진 {count}, 영상 {res.get('frames')})"
            if res.get("ok") and res.get("file"):
                _remove(os.path.join(run.dir, res["file"]))
            rec.update(frames_dir=f"cam{n}_frames", video_error=why)
            run.note(f"cam{n} 영상을 못 만듦: {why}. 사진은 cam{n}_frames 에 그대로 있음")
        return rec

    def _finish(self, run):
        """마무리. 끝 사진·깊이는 바로 찍고 (앞 인쇄의 영상을 만드는 중이어도 안 기다린다), 영상 만들기는 차례로 한다."""
        try:
            depth = self._wrap_up(run)
            with self.finish_lock:
                self._pack(run, depth)
        except Exception as exc:                            # noqa: BLE001  마무리가 죽어도 서버는 살고, 찍은 것은 폴더에 남는다
            run.note(f"마무리 중 오류: {type(exc).__name__}: {exc}")
            try:
                self._write_json(os.path.join(run.dir, MANIFEST), self._manifest(run, {}, None))
            except Exception:                               # noqa: BLE001
                pass
        finally:
            with run.lock:
                run.status = "done"
            with self.lock:
                self.jobs -= 1
                self.rev += 1

    def _wrap_up(self, run):
        """끝난 직후의 일: 끝 사진, 깊이 한 장, 카메라 놓기. 깊이 기록(없으면 None)을 돌려준다."""
        if run.thread is not None and run.thread is not threading.current_thread():
            run.thread.join(timeout=10)
        depth = None
        if run.live:
            try:
                short = run.duration_s is not None and run.duration_s < 5.0
                for n, cam in self.cams.items():            # 끝 사진 먼저 (깊이를 찍으면 재는 카메라가 잠깐 꺼진다)
                    if cam.grab()[0] is None and not short:
                        run.note(f"cam{n} 끝 사진 없음: {cam.status().get('state', '')}")
                        continue
                    self._take_still(run, n, cam, "end", timeout=3.0 if short else 2.0)
                if run.with_depth and self.depth is not None:
                    depth = self._take_depth(run)
            finally:
                for cam in self.cams.values():
                    cam.hold(-1)
        return depth

    def _pack(self, run, depth):
        """영상을 만들고 기록(camera.json)을 쓴 뒤 그 인쇄의 기록 폴더로 옮긴다."""
        cams = {f"cam{n}": self._make_video(run, n) for n in sorted(set(self.cams) | set(run.counts))}
        manifest = self._manifest(run, cams, depth)
        self._write_json(os.path.join(run.dir, MANIFEST), manifest)
        _remove(os.path.join(run.dir, STATE))
        with run.lock:
            run.manifest = manifest
            self._place(run)
            self._index(run, manifest)
            run.status = "done"

    def _manifest(self, run, cams, depth):
        files = []
        for name in sorted(os.listdir(run.dir)):
            p = os.path.join(run.dir, name)
            if os.path.isfile(p) and name not in (MANIFEST, STATE) and not name.endswith(".tmp"):
                files.append({"file": name, "bytes": os.path.getsize(p), "sha256": sha256(p)})
        return {"schema": 1,
                "run": {"id": run.id, "key": run.key, "type": run.type, "name": run.name, "source": run.source,
                        "label": run.label, "log": run.log, "exit_code": run.rc},
                "started_at": run.started_at, "ended_at": run.ended_at, "duration_s": run.duration_s,
                "end_reason": run.reason, "frame_period_s": self.period, "video_fps": self.video_fps,
                "speedup": round(self.video_fps * self.period, 2),
                "cameras": cams, "depth_after": depth, "files": files, "notes": run.notes, "note": NOTE}

    def _find_archive(self, run):
        """이 인쇄의 기록 폴더 (archive_run_outputs.py 가 만든 것). 로그 파일 이름으로 확인한다. 없으면 None."""
        base = os.path.join(self.archive_dir, run.id)
        cands = [base] + sorted(glob.glob(glob.escape(base) + "_[0-9][0-9]"))
        logname = os.path.basename(run.log) if run.log else None
        for c in cands:
            if not os.path.isdir(c) or os.path.lexists(os.path.join(c, "camera")):
                continue
            if logname:
                if not os.path.isfile(os.path.join(c, logname)):
                    continue
            elif os.path.getmtime(c) < run.started_epoch - 5:
                continue
            return c
        return None

    def _dest_hint(self, run):
        if run.source == "launcher":
            c = self._find_archive(run)
            if c:
                return os.path.join(c, "camera")
        return run.dir

    def _place(self, run):
        """대시보드가 시작한 인쇄면 그 기록 폴더의 camera/ 로 옮긴다. run.lock 을 쥔 채 부른다. 옮겼으면 True."""
        if run.placed or run.source != "launcher":
            return False
        parent = self._find_archive(run)
        if parent is None:
            return False
        dest = os.path.join(parent, "camera")
        try:
            try:
                os.rename(run.dir, dest)                    # 같은 디스크면 이름만 바뀐다
            except OSError:
                shutil.move(run.dir, dest)
        except (OSError, shutil.Error) as exc:
            run.note(f"기록 폴더로 못 옮김: {exc}")
            return False
        run.dir, run.placed = dest, True
        return True

    def _index(self, run, manifest):
        cams = {}
        for name, c in (manifest.get("cameras") or {}).items():
            cams[name[3:]] = {k: c[k] for k in ("frames", "video", "start", "end") if c.get(k) is not None}
        depth = manifest.get("depth_after") or {}
        rec = {"key": run.key, "id": run.id, "type": run.type, "name": run.name, "source": run.source,
               "label": run.label, "started_at": run.started_at, "duration_s": run.duration_s,
               "reason": run.reason, "dir": run.dir, "placed": run.placed, "cams": cams,
               "depth": bool(depth.get("file")),
               "files": [f["file"] for f in manifest.get("files", [])] + [MANIFEST]}
        try:
            os.makedirs(self.runs_dir, exist_ok=True)
            with open(os.path.join(self.runs_dir, INDEX), "a", encoding="utf-8") as f:
                f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        except OSError:
            pass

    def _late_stop(self, run, rc, log):
        """이미 닫힌 기록에 끝 알림이 왔다 (화면에서 먼저 끝냈거나, 너무 길어 끊겼다): 기록 폴더로 옮기기만 한다."""
        with run.lock:
            if log and not run.log:
                run.log = str(log)
            if run.status != "done":                        # 아직 마무리 중: 끝에서 알아서 옮긴다
                return {"ok": True, "id": run.id, "dir": run.dir, "dest": self._dest_hint(run), "late": True}
            moved = self._place(run)
            if moved:
                self._index(run, run.manifest)
            res = {"ok": True, "id": run.id, "dir": run.dir, "dest": run.dir, "late": True}
        if moved:
            with self.lock:
                self.rev += 1
        return res


# ─────────────────────────── 알림 (대시보드의 런 감싸기가 부른다) ───────────────────────────

def read_key(path=None):
    try:
        with open(path or KEY_FILE, encoding="utf-8") as f:
            return f.read().strip()
    except OSError:
        return ""


def auto_enabled(path=None):
    """자동 찍기 설정. 파일이 없거나 깨졌으면 켜짐 (camera_web.load_settings 와 같은 규칙)."""
    try:
        with open(path or SETTINGS_FILE, encoding="utf-8") as f:
            return json.load(f).get("auto_capture") is not False
    except (OSError, ValueError, AttributeError):
        return True


def port_open(port=PORT, host="127.0.0.1"):
    try:
        with socket.create_connection((host, port), timeout=0.5):
            return True
    except OSError:
        return False


def call(path, body, port=PORT, timeout=5.0, key=None):
    """서버에 JSON 을 보낸다. (상태 코드, 받은 JSON). 연결이 안 되면 (0, {"why": 까닭})."""
    req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", method="POST",
                                 data=json.dumps(body).encode("utf-8"),
                                 headers={"Content-Type": "application/json",
                                          "X-Key": read_key() if key is None else key})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, json.loads(r.read() or b"{}")
    except urllib.error.HTTPError as e:
        try:
            return e.code, json.loads(e.read() or b"{}")
        except ValueError:
            return e.code, {}
    except (OSError, ValueError) as exc:
        return 0, {"why": f"서버 연결 실패: {exc}"}


def spawn_server(port=PORT, wait_s=15.0):
    """관제 카메라 서버를 뒤에서 띄운다 (터미널을 닫아도 산다). 포트가 열리면 True."""
    try:
        os.makedirs(os.path.dirname(LOG_FILE), exist_ok=True)
        with open(LOG_FILE, "a", encoding="utf-8") as log:
            subprocess.Popen([sys.executable, SERVER, "--serve", "--port", str(port)], stdout=log,
                             stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
    except OSError:
        return False
    end = time.monotonic() + wait_s
    while time.monotonic() < end:
        if port_open(port):
            return True
        time.sleep(0.2)
    return False


def _env_port():
    try:
        return int(os.environ.get("CAMERA_WEB_PORT") or PORT)
    except ValueError:
        return PORT


def hook_start(a):
    if not auto_enabled():
        return 0
    if not port_open(a.port) and (a.no_spawn or not spawn_server(a.port)):
        print("[camera] 관제 카메라 서버가 꺼져 있어 못 찍습니다")
        return 0
    code, j = call("/run/start", {"id": a.id, "type": a.type, "name": a.name, "pid": a.pid, "log": a.log,
                                  "source": "launcher"}, a.port)
    if j.get("ok"):
        print(f"[camera] 찍기 시작: {j.get('dir', '')}")
    elif not j.get("off"):
        print(f"[camera] 못 찍습니다: {j.get('why') or j.get('error') or code}")
    return 0


def hook_stop(a):
    if not port_open(a.port):
        if auto_enabled():
            print("[camera] 관제 카메라 서버가 꺼져 있어 이번 인쇄는 찍지 못했습니다")
        return 0
    code, j = call("/run/stop", {"id": a.id, "rc": a.rc, "log": a.log}, a.port)
    if j.get("ok"):
        print(f"[camera] 사진·영상을 정리해 넣는 중 (1~2분): {j.get('dest', '')}")
    elif auto_enabled():
        print(f"[camera] 이번 인쇄는 찍은 것이 없습니다 ({j.get('why') or j.get('error') or code})")
    return 0


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == "--encode":                      # 안에서만 쓴다: 영상 만들기 프로세스
        ap = argparse.ArgumentParser()
        ap.add_argument("--encode", nargs=2, metavar=("FRAMES_DIR", "OUT_STEM"))
        ap.add_argument("--fps", type=float, default=VIDEO_FPS)
        a = ap.parse_args(argv)
        return encode_main(a.encode[0], a.encode[1], a.fps)
    ap = argparse.ArgumentParser(description="인쇄 시작·끝을 관제 카메라 서버에 알린다 (자동 찍기)")
    ap.add_argument("what", choices=("start", "stop"))
    ap.add_argument("--id", required=True, help="런 번호 (대시보드의 run_stamp, 예 20261214_101500)")
    ap.add_argument("--type", default="", help="런 종류 (shape, stacking, stl_test ...)")
    ap.add_argument("--name", default="", help="화면에 보일 이름 (로그 파일 머리말, 예 shape_circle)")
    ap.add_argument("--log", default=None, help="런 로그 경로 (기록 폴더를 찾을 때 쓴다)")
    ap.add_argument("--pid", type=int, default=None, help="런을 돌리는 셸 (사라지면 스스로 마무리한다)")
    ap.add_argument("--rc", type=int, default=None, help="인쇄 명령의 종료 코드")
    ap.add_argument("--port", type=int, default=_env_port(),
                    help="서버 포트 (기본 8766. 환경 변수 CAMERA_WEB_PORT 로도 바꾼다: 시험용 서버에 알릴 때)")
    ap.add_argument("--no-spawn", action="store_true", help="서버가 꺼져 있어도 띄우지 않는다")
    a = ap.parse_args(argv)
    try:
        return hook_start(a) if a.what == "start" else hook_stop(a)
    except Exception as exc:                                # noqa: BLE001  알림이 죽어도 인쇄 쪽 종료 코드를 안 바꾼다
        print(f"[camera] 알림 실패: {type(exc).__name__}: {exc}")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
