#!/usr/bin/env python3
"""관제 카메라, 웹 버전 (2026-11-30).

로봇 PC 에 USB 로 꽂은 카메라(Orbbec Gemini 2 의 컬러 영상)를 같은 공유기의 노트북·휴대폰
브라우저로 실시간으로 본다. 웹 체크리스트와 같은 열쇠를 쓴다.
    http://<로봇PC IP>:8766/?k=<열쇠>

  - 보는 사람이 있을 때만 카메라를 연다. 마지막 사람이 나가고 10초 뒤에 놓는다
    (그래야 OrbbecViewer 같은 다른 프로그램이 카메라를 쓸 수 있고, 평소에 PC 부하가 없다).
  - 카메라가 없거나 다른 프로그램이 잡고 있으면 화면에 그 사정을 글로 보여 주고 2초마다 다시 시도한다.
  - [사진 저장] 은 지금 화면 한 장을 ~/experiment_records/camera_snapshots/ 에 남긴다.
  - [화면 180° 돌리기] 는 카메라가 거꾸로 달렸거나 반대쪽에서 볼 때 쓴다. 서버 설정이라 모든 기기에 같이 적용되고
    (실시간, 저장 사진, 깊이로 재기의 사진) ~/.config/my_robot_operator_tools/camera_web.json 에 남는다.
  - [깊이로 재기] 는 깊이 영상을 찍어(약 10초, 그동안 실시간 화면은 멈춘다) 사진에서 누른 면을 평면으로
    맞춘다. 판과 기준면(테이블)을 누르면 둘 사이 각도·높이·내리막 방향이 나온다 (camera_depth.py).
    [기록 저장] 은 ~/experiment_records/camera_measure/<시각>/ 에 깊이 원본·사진·결과를 남긴다.
    판을 누른 뒤 [높이 지도 만들기]: 판을 정면으로 편 높이 그림. 두 점을 누르면 그 선의 단면(높이·폭·단면적),
    쌓인 부피, 3D 로 돌려 보기. 기록에는 높이 격자(heightmap.npy)와 판 좌표 점구름(cloud.ply)도 남는다.
  - 둘째 카메라 (2026-12-04): USB 카메라를 하나 더 꽂으면 화면이 둘이 된다 (Gemini = 판을 가까이서 재는
    카메라, 둘째 = 전체를 보는 카메라). 둘째는 Orbbec 도 노트북 내장도 아닌 USB 카메라 가운데 첫 번째를
    자동으로 잡는다. 꽂거나 뽑으면 2초 안에 화면이 생기고 사라진다. 사진 저장·180° 돌리기는 카메라마다 따로.
    깊이를 찍는 동안에도 둘째 화면은 안 멈춘다.
  - 인쇄할 때 자동으로 찍기 (2026-12-04, camera_run.py): 대시보드에서 인쇄를 시작하면 시작·끝 사진, 빨리 감기
    영상(1초에 한 장), 끝난 뒤 깊이 한 장을 그 인쇄의 기록 폴더(~/experiment_records/auto/<런 번호>/camera/)에
    넣는다. 찍는 동안에는 보는 사람이 없어도 카메라를 켜 둔다. 화면에서 손으로 시작·끝낼 수도 있고
    (~/experiment_records/camera_runs/), [자동 찍기] 단추로 끌 수 있다.

사용법:
    python3 camera_web.py --open     # 서버가 없으면 뒤에서 띄우고 브라우저를 연다
    python3 camera_web.py --serve    # 앞에서 서버만
    python3 camera_web.py --url      # 노트북·휴대폰용 주소 출력
    python3 camera_web.py --serve --device /dev/video6   # 카메라를 직접 고를 때
    python3 camera_web.py --serve --device2 /dev/video8  # 둘째 카메라를 직접 고를 때

⚠️ 로봇을 움직이는 명령은 없다. 영상 보기·사진 저장·기록만.
⚠️ 실시간 영상은 컬러만 (일반 웹캠처럼 연다). 깊이는 잴 때만 Orbbec SDK 로 찍는다.
"""
import argparse
import glob
import json
import os
import re
import secrets
import subprocess
import sys
import threading
import time
import urllib.parse
from datetime import datetime

import numpy as np
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from my_robot_operator_tools.sweep_web import load_key, lan_ip, port_open  # noqa: E402
from my_robot_operator_tools import camera_depth as CD  # noqa: E402
from my_robot_operator_tools import camera_run as CR  # noqa: E402

PORT = 8766
HOME = os.path.expanduser("~")
LOG_FILE = os.path.join(HOME, ".cache", "my_robot_operator_tools", "camera_web.log")
SNAP_DIR = os.path.join(HOME, "experiment_records", "camera_snapshots")
MEASURE_DIR = os.path.join(HOME, "experiment_records", "camera_measure")
SETTINGS_FILE = os.path.join(HOME, ".config", "my_robot_operator_tools", "camera_web.json")
MEASURE_MSG = "깊이를 찍는 중입니다 (약 10초)"
MAX_PROFILES = 8
WIDTH, HEIGHT = 1280, 720
WIDTH2, HEIGHT2 = 1920, 1080    # 둘째 카메라에 달라고 하는 크기 (가장 가까운 것을 준다: Arducam B0495 는 1920x1200)
STREAM_FPS = 10             # 브라우저로 보내는 속도 (로봇 제어와 같은 PC 라 낮게)
JPEG_QUALITY = 70
IDLE_RELEASE_S = 10.0       # 보는 사람이 없으면 이만큼 뒤에 카메라를 놓는다
RETRY_S = 2.0
STALE_S = 3.0               # 이보다 오래된 화면은 '끊김' 으로 본다
REOPEN_GRACE_S = 6.0        # 깊이를 찍은 뒤 영상 장치가 돌아올 때까지 봐주는 시간
NAME_HINTS = ("orbbec", "gemini")
ORBBEC_VENDOR = "2bc5"      # USB 제조사 번호
BUSY_MSG = "카메라를 다른 프로그램이 쓰고 있습니다 (OrbbecViewer 를 닫으세요)"
BUILTIN_HINTS = ("integrated",)     # 노트북 내장 카메라 이름 (사람을 비추므로 둘째 카메라로 안 잡는다)
CAM2_NONE_MSG = "둘째 카메라가 안 보입니다 (USB 연결 확인)"
CAM2_BUSY_MSG = "둘째 카메라를 다른 프로그램이 쓰고 있습니다"
CAM2_SUFFIX = "_cam2"               # 둘째 카메라로 저장한 사진 이름 끝


# ─────────────────────────── 설정 ───────────────────────────

def load_settings(path=SETTINGS_FILE):
    """{"rotate180": bool, "rotate180_2": bool, "auto_capture": bool}. 파일이 없거나 깨졌으면 기본값.

    _2 = 둘째 카메라. auto_capture = 인쇄할 때 자동으로 찍기 (안 적혀 있으면 켜짐: camera_run.auto_enabled 와 같은 규칙).
    """
    try:
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
        return {"rotate180": d.get("rotate180") is True, "rotate180_2": d.get("rotate180_2") is True,
                "auto_capture": d.get("auto_capture") is not False}
    except (OSError, ValueError, AttributeError):
        return {"rotate180": False, "rotate180_2": False, "auto_capture": True}


def save_settings(settings, path=SETTINGS_FILE):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(settings, f, ensure_ascii=False)
    os.replace(tmp, path)


# ─────────────────────────── 카메라 찾기·열기 ───────────────────────────

def list_candidates(sys_root="/sys/class/video4linux"):
    """이름에 Orbbec 이 들어간 영상 장치 가운데 영상이 나오는 것(index 0)만. [(경로, 이름)]"""
    out = []
    for d in sorted(glob.glob(os.path.join(sys_root, "video*")),
                    key=lambda p: int("".join(c for c in os.path.basename(p) if c.isdigit()) or 0)):
        try:
            with open(os.path.join(d, "name"), encoding="utf-8") as f:
                name = f.read().strip()
            with open(os.path.join(d, "index"), encoding="utf-8") as f:
                index = int(f.read().strip())
        except (OSError, ValueError):
            continue
        if index == 0 and any(h in name.lower() for h in NAME_HINTS):
            out.append(("/dev/" + os.path.basename(d), name))
    return out


def orbbec_on_usb(usb_root="/sys/bus/usb/devices"):
    """Orbbec 카메라가 USB 에 꽂혀 있나 (영상 장치가 안 보여도). OrbbecViewer 같은 SDK 프로그램이
    카메라를 잡으면 커널 드라이버가 떨어져 /dev/video* 가 사라진다. 그때 '안 꽂힘' 과 가른다."""
    for f in glob.glob(os.path.join(usb_root, "*", "idVendor")):
        try:
            with open(f, encoding="ascii") as fh:
                if fh.read().strip().lower() == ORBBEC_VENDOR:
                    return True
        except OSError:
            continue
    return False


def _read_text(path):
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            return f.read().strip()
    except OSError:
        return ""


def list_other_cameras(sys_root="/sys/class/video4linux"):
    """둘째 카메라 후보: USB 로 꽂은 카메라 가운데 Orbbec 도 노트북 내장도 아닌 것. [(경로, 이름)]

    영상이 나오는 장치(index 0)만. USB 가 아닌 것(가상 카메라 등)은 뺀다. 내장 카메라는 USB 에
    '고정'(removable = fixed)으로 나오거나 이름에 Integrated 가 있다. 장치를 열지는 않는다 (가볍다).
    """
    out = []
    for d in sorted(glob.glob(os.path.join(sys_root, "video*")),
                    key=lambda p: int("".join(c for c in os.path.basename(p) if c.isdigit()) or 0)):
        name = _read_text(os.path.join(d, "name"))
        if not name or _read_text(os.path.join(d, "index")) != "0":
            continue
        usb = os.path.dirname(os.path.realpath(os.path.join(d, "device")))     # 영상 장치 → USB 장치 폴더
        vendor = _read_text(os.path.join(usb, "idVendor")).lower()
        if not vendor:                                                          # USB 카메라가 아니다
            continue
        product = _read_text(os.path.join(usb, "product"))
        low = (name + " " + product).lower()
        if vendor == ORBBEC_VENDOR or any(h in low for h in NAME_HINTS):
            continue
        if _read_text(os.path.join(usb, "removable")).lower() == "fixed" or any(h in low for h in BUILTIN_HINTS):
            continue
        out.append(("/dev/" + os.path.basename(d), product or name))
    return out


def _v4l2_capture(path):
    import cv2
    return cv2.VideoCapture(path, cv2.CAP_V4L2)


def open_plain(device=None, find=list_other_cameras, make_cap=_v4l2_capture):
    """둘째 카메라(보통 USB 카메라)를 연다. (cap, 경로) 또는 (None, 못 연 까닭).

    후보를 차례로 열어 영상이 실제로 오는 첫 장치를 쓴다. 켠 직후 몇 장은 빈 화면을 주는 카메라가
    있어서 세 번까지 읽어 본다. 전체를 보는 카메라라 크게(1920x1080 에 가장 가까운 크기) 받는다:
    실측(2026-12-04, Arducam B0495 1920x1200)으로 한 장 돌리기+압축 7.7 ms, 초당 10장이면 한 코어의 8%.
    """
    import cv2
    paths = [device] if device else [p for p, _ in find()]
    if not paths:
        return None, CAM2_NONE_MSG
    for path in paths:
        cap = make_cap(path)
        if cap.isOpened():
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))     # 압축을 못 하는 카메라는 무시한다
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH2)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT2)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            for _ in range(3):
                ok, frame = cap.read()
                if ok and frame is not None:
                    return cap, path
        cap.release()
    return None, CAM2_BUSY_MSG


def open_capture(device=None, candidates=None, make_cap=_v4l2_capture, on_usb=orbbec_on_usb):
    """컬러 영상을 연다. (cap, 경로) 또는 (None, 못 연 까닭).

    Gemini 2 는 영상 장치가 셋(깊이·적외선·컬러)으로 잡힌다. 1280x720 MJPG 를 달라고 하면 컬러만
    그 크기를 그대로 준다 (깊이·적외선은 1280x800 이나 640x400 으로 바꿔 준다). 정확히 맞는 장치가
    없으면 16:10 이 아닌 것, 그것도 없으면 열리는 것 아무거나.
    """
    import cv2
    if candidates is None:
        candidates = [device] if device else [p for p, _ in list_candidates()]
    if not candidates:
        if not device and on_usb():
            return None, BUSY_MSG
        return None, "카메라가 안 보입니다 (USB 연결 확인)"
    opened = []                                         # [(순위, 경로)] 낮을수록 좋다
    for path in candidates:
        cap = make_cap(path)
        if not cap.isOpened():
            continue
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
        w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        cap.release()
        if (w, h) == (WIDTH, HEIGHT):
            rank = 0
        elif h and abs(w / h - 1.6) > 0.01:
            rank = 1
        else:
            rank = 2
        opened.append((rank, path))
        if rank == 0:
            break
    if device and opened:
        opened = [(0, device)]
    for _rank, path in sorted(opened, key=lambda t: t[0]):
        cap = make_cap(path)
        if cap.isOpened():
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, WIDTH)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, HEIGHT)
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            ok, _ = cap.read()
            if ok:
                return cap, path
        cap.release()
    return None, BUSY_MSG


# ─────────────────────────── 서비스 (화면과 무관, 시험 가능) ───────────────────────────

class CameraService:
    """보는 사람이 있을 때만 (또는 자동 찍기가 켜 두라고 한 동안) 카메라를 열어 최신 JPEG 한 장을 들고 있는다."""

    def __init__(self, opener=open_capture, device=None, fps=STREAM_FPS,
                 idle_release_s=IDLE_RELEASE_S, retry_s=RETRY_S, snap_dir=SNAP_DIR, rotate180=False,
                 snap_suffix=""):
        self.opener, self.device = opener, device
        self.snap_suffix = snap_suffix      # 저장 사진 이름 끝 (둘째 카메라는 "_cam2")
        self.rotate180 = bool(rotate180)    # 화면을 180° 돌린다 (시각 글자는 돌린 뒤에 찍어 바로 선다)
        self.period = 1.0 / fps
        self.idle_release_s, self.retry_s, self.snap_dir = idle_release_s, retry_s, snap_dir
        self.cond = threading.Condition()
        self.jpeg, self.seq, self.frame_t = None, 0, 0.0
        self.viewers, self.last_want = 0, 0.0
        self.holds = 0              # 자동 찍기가 켜 두라고 한 수 (보는 기기 수에는 안 넣는다)
        self.clean_want, self.clean, self.clean_seq = 0, None, -1     # 시각 글자를 넣기 전의 화면 (still 이 달랄 때만 복사)
        self.state, self.source, self.size = "꺼짐", "", (0, 0)
        self.fails = 0              # 카메라를 못 열었거나 영상이 끊긴 횟수 (기다리는 쪽이 까닭을 바로 안다)
        self.paused, self.cap_open = None, False   # 깊이를 찍는 동안 카메라를 놓는다 (까닭 글)
        self.resumed_t = -1e9                      # 다시 열기 시작한 때 (영상 장치가 돌아오는 데 1~2초 걸린다)
        self.stop_flag = False
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    # 보는 쪽
    def want(self):
        with self.cond:
            self.last_want = time.monotonic()
            self.cond.notify_all()

    def add_viewer(self, n):
        with self.cond:
            self.viewers += n
            self.last_want = time.monotonic()
            self.cond.notify_all()

    def hold(self, n):
        """보는 사람이 없어도 카메라를 켜 둔다 (+1) / 그만 켜 둔다 (-1). 인쇄를 찍는 동안 쓴다."""
        with self.cond:
            self.holds = max(0, self.holds + n)
            self.cond.notify_all()

    def grab(self):
        """지금 화면을 기다리지 않고 준다 (카메라를 켜지는 않는다). (jpeg, 번호) 또는 영상이 없으면 (None, 번호)."""
        with self.cond:
            return (self.jpeg, self.seq) if self._live() else (None, self.seq)

    def still(self, timeout=2.0):
        """시각 글자가 없는 깨끗한 화면 한 장 (BGR 배열, 180° 돌리기는 적용). 못 받으면 None.

        부른 뒤에 새로 읽은 화면을 준다. 카메라를 못 열면 timeout 을 다 채우지 않고 바로 None.
        """
        end = time.monotonic() + timeout
        with self.cond:
            fails, seq0 = self.fails, self.seq
            self.clean_want += 1
            try:
                while True:
                    self.last_want = time.monotonic()
                    self.cond.notify_all()
                    if self.clean is not None and self.clean_seq > seq0:
                        return self.clean
                    if self.fails != fails or time.monotonic() >= end:
                        return None
                    self.cond.wait(0.05)
            finally:
                self.clean_want -= 1
                if self.clean_want == 0:
                    self.clean = None                       # 큰 배열을 들고 있지 않는다

    def wait_frame(self, after_seq, timeout=2.0):
        """after_seq 보다 새 화면이 올 때까지 기다린다. (jpeg, seq) 또는 (None, after_seq)"""
        self.want()
        with self.cond:
            self.cond.wait_for(lambda: self.seq != after_seq and self.jpeg is not None, timeout)
            if self.seq != after_seq and self.jpeg is not None:
                return self.jpeg, self.seq
            return None, after_seq

    def latest(self, timeout=4.0):
        """지금 화면 한 장. (jpeg, "") 또는 (None, 못 준 까닭).

        카메라가 꺼져 있으면 켜질 때까지 기다린다. 못 열면 timeout 을 다 채우지 않고 바로 까닭을 준다.
        """
        end = time.monotonic() + timeout
        with self.cond:
            fails = self.fails
            while True:
                self.last_want = time.monotonic()          # 기다리는 동안은 계속 '보는 중'
                self.cond.notify_all()
                if self._live():
                    return self.jpeg, ""
                if self.fails != fails:
                    return None, self.state
                if time.monotonic() >= end:
                    return None, "카메라가 응답하지 않습니다"
                self.cond.wait(0.1)

    def status(self):
        with self.cond:
            live = self._live()
            age = time.monotonic() - self.frame_t if self.jpeg is not None else None
            return {"state": self.state, "live": live, "source": self.source,
                    "width": self.size[0], "height": self.size[1], "viewers": self.viewers,
                    "age_s": None if age is None else round(age, 2), "rotate180": self.rotate180}

    def save_snapshot(self):
        jpeg, why = self.latest()
        if jpeg is None:
            raise RuntimeError(why)
        os.makedirs(self.snap_dir, exist_ok=True)
        stem = os.path.join(self.snap_dir, datetime.now().strftime("%Y%m%d_%H%M%S") + self.snap_suffix)
        path, n = stem + ".jpg", 1
        while os.path.exists(path):
            n += 1
            path = f"{stem}_n{n}.jpg"
        with open(path, "wb") as f:
            f.write(jpeg)
        return path

    def pause(self, why, timeout=8.0):
        """카메라를 놓고 resume() 까지 안 연다. 실제로 놓일 때까지 기다린다 (놓였으면 True)."""
        with self.cond:
            self.paused = why
            self.cond.notify_all()
            return self.cond.wait_for(lambda: not self.cap_open, timeout)

    def resume(self):
        with self.cond:
            self.paused, self.resumed_t = None, time.monotonic()
            self.cond.notify_all()

    def close(self):
        with self.cond:
            self.stop_flag = True
            self.cond.notify_all()
        self.thread.join(timeout=3)

    # 카메라 쪽
    def _live(self):
        return self.jpeg is not None and time.monotonic() - self.frame_t < STALE_S

    def _wanted(self):
        return self.viewers > 0 or self.holds > 0 or time.monotonic() - self.last_want < self.idle_release_s

    def _failed(self, why):
        """못 열었거나 끊겼다: 까닭을 남기고, 다시 해 보기 전에 잠깐 쉰다."""
        with self.cond:
            if time.monotonic() - self.resumed_t < REOPEN_GRACE_S:      # 깊이를 찍고 돌아오는 중: 실패가 아니다
                self.state, self.jpeg, self.source = "카메라를 켜는 중…", None, ""
                self.cond.wait_for(lambda: self.stop_flag, min(0.5, self.retry_s))
                return
            self.state, self.jpeg, self.source = why, None, ""
            self.fails += 1
            self.cond.notify_all()
            self.cond.wait_for(lambda: self.stop_flag, self.retry_s)

    def _loop(self):
        import cv2
        cap = None
        enc = [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY]
        while True:
            with self.cond:
                if self.stop_flag:
                    break
                wanted = self._wanted() and not self.paused
                if self.paused and cap is None:
                    self.state, self.jpeg, self.source = self.paused, None, ""
                    self.cap_open = False
                    self.cond.notify_all()
                    self.cond.wait(0.2)
                    continue
                if not wanted and cap is None:
                    self.state = "꺼짐"
                    self.cond.wait(1.0)
                    continue
                if wanted and cap is None and self.state == "꺼짐":
                    self.state = "카메라를 켜는 중…"
            if not wanted:
                cap.release()
                cap = None
                with self.cond:
                    self.jpeg, self.source, self.cap_open = None, "", False
                    self.cond.notify_all()
                continue
            if cap is None:
                cap, info = self.opener(self.device)
                if cap is None:
                    self._failed(info)
                    continue
                with self.cond:
                    self.source, self.state, self.cap_open = info, "켜짐", True
            t0 = time.monotonic()
            ok, frame = cap.read()
            if not ok or frame is None:
                cap.release()
                cap = None
                with self.cond:
                    self.cap_open = False
                self._failed("영상이 끊겼습니다 (다시 연결 중)")
                continue
            if self.rotate180:
                frame = cv2.rotate(frame, cv2.ROTATE_180)
            clean = frame.copy() if self.clean_want else None      # 글자를 넣기 전에 (달라는 쪽이 있을 때만)
            h, w = frame.shape[:2]
            stamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
            k = max(1.0, h / 720.0)                 # 큰 화면에서는 시각 글자도 같이 키운다
            at, font = (int(12 * k), h - int(14 * k)), cv2.FONT_HERSHEY_SIMPLEX
            cv2.putText(frame, stamp, at, font, 0.7 * k, (0, 0, 0), int(round(4 * k)), cv2.LINE_AA)
            cv2.putText(frame, stamp, at, font, 0.7 * k, (255, 255, 255), int(round(k)), cv2.LINE_AA)
            ok, buf = cv2.imencode(".jpg", frame, enc)
            if ok:
                with self.cond:
                    self.jpeg, self.seq, self.frame_t = buf.tobytes(), self.seq + 1, time.monotonic()
                    self.size, self.state = (w, h), "켜짐"
                    if clean is not None:
                        self.clean, self.clean_seq = clean, self.seq
                    self.cond.notify_all()
            rest = self.period - (time.monotonic() - t0)
            if rest > 0:
                time.sleep(rest)
        if cap is not None:
            cap.release()


# ─────────────────────────── 깊이로 재기 (판 평면, 기울기, 높이 지도) ───────────────────────────

ARROWS = "→↘↓↙←↖↑↗"            # 화면에서 0° = 오른쪽, 시계 방향 (화면 y 는 아래로 자란다)


class MeasureBusy(Exception):
    pass


class MeasureStale(Exception):
    """누른 사진이 지금 사진과 다르다 (다른 기기가 면을 바꿨거나 화면을 돌렸다)."""


class Measure:
    """깊이를 한 번 찍어 두고, 사진에서 누른 면(판·기준면)을 맞춰 비교한다. 한 번에 한 장면만 들고 있는다."""

    ROLES = ("plate", "ref")

    def __init__(self, cam, capturer=CD.capture_subprocess, save_root=MEASURE_DIR):
        self.cam, self.capturer, self.save_root = cam, capturer, save_root
        self.busy = threading.Lock()        # 찍기·누르기·저장은 한 번에 하나
        self.scene, self.id, self.planes, self.taps = None, None, {}, {}
        self.result, self.overlay, self.rev = None, None, 0
        self.view_rot = False               # 지금 보여 주는 사진이 180° 돌린 것인가 (누른 자리를 되돌릴 때 쓴다)
        self.hmap, self.hmap_img, self.hmap_scale, self.hmap_hmax = None, None, 1, 0.0   # 높이 지도 (판 기준)
        self.hmap_rev, self.profiles = 0, []                                              # 그은 선들

    def _need(self, mid):
        if self.scene is None or mid != self.id:
            raise CD.DepthError("찍은 장면이 없습니다 (다른 기기에서 다시 찍었을 수 있습니다). [다시 찍기] 를 누르세요")

    def _lock(self):
        if not self.busy.acquire(blocking=False):
            raise MeasureBusy("다른 기기에서 재는 중입니다. 잠시 뒤에 다시 하세요")

    def capture(self):
        self._lock()
        try:
            if not self.cam.pause(MEASURE_MSG):
                raise CD.DepthError("실시간 카메라가 안 놓입니다. 잠시 뒤에 다시 하세요")
            try:
                scene = self.capturer()
            finally:
                self.cam.resume()
            self.scene, self.id, self.planes, self.taps = scene, secrets.token_hex(4), {}, {}
            self._drop_hmap()
            self._render()
            return self.result
        finally:
            self.busy.release()

    def capture_scene(self, wait_s=30.0):
        """깊이 한 장을 찍어 장면을 그대로 돌려준다 (자동 찍기용). 화면에서 재던 장면·누른 면은 건드리지 않는다.

        다른 기기가 재는 중이면 wait_s 까지 기다린다. 찍는 동안 실시간 화면이 멈추는 것은 capture 와 같다.
        """
        if not self.busy.acquire(timeout=wait_s):
            raise MeasureBusy("다른 기기에서 재는 중이라 깊이를 못 찍었습니다")
        try:
            if not self.cam.pause(MEASURE_MSG):
                raise CD.DepthError("실시간 카메라가 안 놓입니다")
            try:
                return self.capturer()
            finally:
                self.cam.resume()
        finally:
            self.busy.release()

    def _drop_hmap(self):
        self.hmap, self.hmap_img, self.profiles = None, None, []

    def _draw_hmap(self):
        """높이 지도 그림을 다시 그린다 (그은 선과 번호 포함)."""
        import cv2
        img, self.hmap_scale, self.hmap_hmax = CD.render_height_map(self.hmap)
        for k, pr in enumerate(self.profiles, 1):
            a = tuple(int(round(v * self.hmap_scale)) for v in pr["p0"])
            b = tuple(int(round(v * self.hmap_scale)) for v in pr["p1"])
            cv2.line(img, a, b, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.line(img, a, b, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.circle(img, a, 5, (255, 255, 255), -1, cv2.LINE_AA)
            cv2.putText(img, str(k), (a[0] + 8, a[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(img, str(k), (a[0] + 8, a[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
        self.hmap_img = (buf.tobytes() if ok else None, img.shape[1], img.shape[0])
        self.hmap_rev += 1

    def make_hmap(self, mid):
        """판 기준 높이 지도를 만든다 (판을 먼저 눌러야 한다)."""
        self._lock()
        try:
            self._need(mid)
            if "plate" not in self.planes:
                raise CD.DepthError("판을 먼저 누르세요 (높이는 판에서 잰다)")
            self.profiles = []
            self.hmap = CD.height_map(self.scene, self.planes["plate"], rot180=bool(getattr(self.cam, "rotate180", False)))
            self._draw_hmap()
            self._render()
            return self.result
        finally:
            self.busy.release()

    def add_profile(self, mid, x0, y0, x1, y1, hrev=None):
        """높이 지도 그림에서 누른 두 점 (그림 전체에 대한 0~1) 을 잇는 선의 단면."""
        self._lock()
        try:
            self._need(mid)
            if self.hmap is None:
                raise CD.DepthError("높이 지도를 먼저 만드세요")
            if hrev is not None and hrev != self.hmap_rev:
                raise MeasureStale("높이 지도가 바뀌었습니다. 새 지도에서 다시 누르세요")
            _, iw, ih = self.hmap_img
            rows, cols = self.hmap["h"].shape
            p0 = (x0 * iw / self.hmap_scale, y0 * ih / self.hmap_scale)
            p1 = (x1 * iw / self.hmap_scale, y1 * ih / self.hmap_scale)
            for px, py in (p0, p1):
                if not (0 <= px <= cols - 1 and 0 <= py <= rows - 1):
                    raise CD.DepthError("지도 밖(색 눈금)을 눌렀습니다")
            sarr, harr = CD.profile(self.hmap, p0, p1)
            met = CD.profile_metrics(sarr, harr)
            pr = {"p0": [round(v, 2) for v in p0], "p1": [round(v, 2) for v in p1], "metrics": met,
                  "s": [round(float(v), 3) for v in sarr],
                  "h": [None if not np.isfinite(v) else round(float(v), 3) for v in harr]}
            self.profiles = (self.profiles + [pr])[-MAX_PROFILES:]
            self._draw_hmap()
            self._render()
            return self.result
        finally:
            self.busy.release()

    def clear_profiles(self, mid):
        self._lock()
        try:
            self._need(mid)
            self.profiles = []
            if self.hmap is not None:
                self._draw_hmap()
            self._render()
            return self.result
        finally:
            self.busy.release()

    def hmap_image(self, mid):
        if self.scene is None or mid != self.id or self.hmap_img is None:
            return None
        return self.hmap_img[0]

    def surface(self, mid):
        if self.scene is None or mid != self.id or self.hmap is None:
            return None
        import cv2
        sv = CD.surface_for_view(self.hmap)
        lut = cv2.applyColorMap(np.arange(0, 256, 8, dtype=np.uint8).reshape(-1, 1), cv2.COLORMAP_TURBO)
        sv["lut"] = [[int(c[2]), int(c[1]), int(c[0])] for c in lut[:, 0]]       # RGB 32단계
        return sv

    def tap(self, mid, role, x, y, rev=None):
        """보여 준 사진에서 누른 자리 (0~1 로 잰 가로·세로) 의 면을 role 로 잡는다.

        rev 는 누를 때 보고 있던 사진의 번호다. 그 사이 사진이 바뀌었으면(다른 기기가 눌렀거나 화면을 돌림)
        누른 자리가 다른 곳을 가리키므로 거부한다 (MeasureStale).
        """
        if role not in self.ROLES:
            raise CD.DepthError("역할은 plate 또는 ref")
        if not (0.0 <= x <= 1.0 and 0.0 <= y <= 1.0):
            raise CD.DepthError("사진 밖을 눌렀습니다")
        self._lock()
        try:
            self._need(mid)
            if rev is not None and rev != self.rev:
                raise MeasureStale("사진이 바뀌었습니다. 새 사진에서 다시 누르세요")
            if self.view_rot:                               # 돌려서 보여 줬으면 원래 사진의 자리로 되돌린다
                x, y = 1.0 - x, 1.0 - y
            h, w = self.scene.color.shape[:2]
            self.planes[role] = self.scene.plane_at(x * (w - 1), y * (h - 1), compact=(role == "plate"))
            self.taps[role] = [round(x, 4), round(y, 4)]
            if role == "plate":
                self._drop_hmap()                           # 높이의 기준(판 평면)이 바뀌었다
            self._render()
            return self.result
        finally:
            self.busy.release()

    def clear(self, mid, role):
        self._lock()
        try:
            self._need(mid)
            self.planes.pop(role, None)
            self.taps.pop(role, None)
            if role == "plate":
                self._drop_hmap()
            self._render()
            return self.result
        finally:
            self.busy.release()

    def rerender(self):
        """화면 돌리기가 바뀌었을 때 사진을 다시 그린다 (재는 중이면 그쪽이 끝나며 새 설정으로 그린다)."""
        if not self.busy.acquire(timeout=0.2):
            return
        try:
            if self.scene is not None:
                self._render()
        finally:
            self.busy.release()

    def state(self, mid):
        return self.result if (self.scene is not None and mid == self.id) else None

    def _render(self):
        import cv2
        sc, plate, ref = self.scene, self.planes.get("plate"), self.planes.get("ref")
        rot = bool(getattr(self.cam, "rotate180", False))
        if self.hmap is not None and self.hmap["rot180"] != rot:        # 화면을 돌렸다: 지도도 같은 방향으로 다시
            self.profiles = []
            self.hmap = CD.height_map(sc, plate, rot180=rot)
            self._draw_hmap()
        res = {"id": self.id, "width": sc.color.shape[1], "height": sc.color.shape[0], "rotated": rot,
               "at": sc.meta.get("at"), "frames": sc.meta.get("frames"),
               "noise_mm": sc.meta.get("temporal_noise_median_mm"), "has_level": sc.up is not None,
               "plate": plate and CD.plane_summary(sc, plate), "ref": ref and CD.plane_summary(sc, ref),
               "taps": dict(self.taps), "tilt_deg": None, "height_mm": None, "downhill_screen": None,
               "downhill_basis": None, "warnings": []}
        down, caption = None, ""
        if plate and ref:
            c = CD.compare(plate, ref)
            res["tilt_deg"], res["height_mm"] = round(c["tilt_deg"], 2), round(c["height_mm"], 1)
            down, res["downhill_basis"] = c["downhill"], "ref"
            caption = "tilt %.2f deg vs ref | height %.1f mm | rms %.2f mm | n %d" % (
                c["tilt_deg"], c["height_mm"], plate["rms"], plate["points"])
            if c["tilt_deg"] < 0.3 and abs(c["height_mm"]) < 2.0:
                res["warnings"].append("판과 기준면이 같은 면으로 보입니다. 다른 면을 눌렀는지 확인하세요")
        elif plate and sc.up is not None:
            down, res["downhill_basis"] = CD.downhill_from_up(plate, sc.up), "level"
            caption = "tilt %.1f deg vs level (accel, rough) | rms %.2f mm | n %d" % (
                sc.tilt_from_level(plate), plate["rms"], plate["points"])
        if down is not None and (res["tilt_deg"] if plate and ref else sc.tilt_from_level(plate)) >= 0.5:
            a, b = sc.to_color(np.array([plate["tap"], plate["tap"] + 30.0 * down]))
            ang = (np.degrees(np.arctan2(b[1] - a[1], b[0] - a[0])) + (180 if rot else 0)) % 360
            res["downhill_screen"] = ARROWS[int((ang + 22.5) // 45) % 8]
        else:
            down = None                                     # 거의 평평하면 방향은 뜻이 없다
        if plate:
            if plate["distance_mm"] > 1000:
                res["warnings"].append("판이 카메라에서 %.0f cm 입니다. 40~80 cm 로 가까이 두면 더 정확합니다"
                                       % (plate["distance_mm"] / 10))
            if plate["points"] < 1500:
                res["warnings"].append("판에서 잡힌 점이 %d개로 적습니다. 더 가까이서 찍으세요" % plate["points"])
            if plate["rms"] > 1.5:
                res["warnings"].append("판 맞춤 잔차가 %.1f mm 로 큽니다 (면이 반짝이거나 평평하지 않거나 멉니다)"
                                       % plate["rms"])
        res["hmap"], res["profiles"] = None, []
        if self.hmap is not None:
            hm = self.hmap
            res["hmap"] = {"rev": self.hmap_rev, "img_w": self.hmap_img[1], "img_h": self.hmap_img[2],
                           "grid_mm": hm["g"], "color_max_mm": self.hmap_hmax, "noise_mm": round(hm["noise_mm"], 3),
                           "foot_mm": round(hm["foot_mm"], 3), "volume_mm3": round(hm["volume_mm3"], 1),
                           "area_mm2": round(hm["area_mm2"], 1), "max_mm": round(hm["max_mm"], 2),
                           "filled": round(hm["filled"], 3), "view_deg": round(hm["view_deg"], 1),
                           "size_mm": [round((hm["h"].shape[1] - 1) * hm["g"], 1), round((hm["h"].shape[0] - 1) * hm["g"], 1)]}
            res["profiles"] = [{"p0": pr["p0"], "p1": pr["p1"], "metrics": pr["metrics"], "s": pr["s"], "h": pr["h"]}
                               for pr in self.profiles]
            if hm["view_deg"] > 20:
                res["warnings"].append("카메라가 판을 정면에서 %.0f° 비껴 봅니다. 높은 것 뒤쪽이 가려져 폭·부피가 실제보다 "
                                       "작게 나옵니다 (높이 2 mm 면 약 %.1f mm 가 가려짐). 판 정면 가까이에서 찍으세요"
                                       % (hm["view_deg"], 2.0 * np.tan(np.radians(hm["view_deg"]))))
            if hm["noise_mm"] > 0.3:
                res["warnings"].append("판 높이 잡음이 %.2f mm 입니다. %.1f mm 보다 낮은 것은 구분하지 못합니다. "
                                       "더 가까이(20~30 cm)에서 찍으면 줄어듭니다" % (hm["noise_mm"], hm["foot_mm"]))
            if hm["g"] >= 1.0:
                res["warnings"].append("카메라가 멀어 지도 한 칸이 1 mm 입니다. 폭 3~4 mm 인 압출선은 서너 칸뿐입니다")
            if hm["filled"] < 0.9:
                res["warnings"].append("판의 %.0f%% 에서 높이를 못 쟀습니다 (가려짐·반짝임). 지도의 회색이 못 잰 곳입니다"
                                       % (100 * (1 - hm["filled"])))
        if ref and (ref["distance_mm"] > 1200 or ref["rms"] > 3.0):
            res["warnings"].append("기준면이 카메라에서 %.0f cm 로 멀어 거칩니다 (잔차 %.1f mm). 판 가까이의 테이블 면을 "
                                   "기준으로 누르면 더 정확합니다" % (ref["distance_mm"] / 10, ref["rms"]))
        img = CD.draw_overlay(sc, plate, ref, down, "")
        if rot:
            img = cv2.rotate(img, cv2.ROTATE_180)
        CD.put_caption(img, caption)
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
        self.overlay = buf.tobytes() if ok else None
        self.view_rot = rot
        self.rev += 1
        res["rev"] = self.rev
        self.result = res

    def image(self, mid):
        if self.scene is None or mid != self.id:
            return None
        return self.overlay

    def save(self, mid, label=""):
        """깊이 원본·사진·겹친 그림·결과를 한 폴더에 남긴다 (보고서 원천자료)."""
        import cv2
        self._lock()
        try:
            self._need(mid)
            if "plate" not in self.planes:
                raise CD.DepthError("판을 먼저 누르세요")
            label = re.sub(r"[^0-9A-Za-z가-힣._+-]+", "_", label.strip())[:40].strip("_.")
            stamp = (self.scene.meta.get("at") or datetime.now().isoformat(timespec="seconds"))
            name = re.sub(r"[^0-9]", "", stamp)[:14] or datetime.now().strftime("%Y%m%d%H%M%S")
            name = name[:8] + "_" + name[8:] + ("_" + label if label else "")
            folder, n = os.path.join(self.save_root, name), 1
            while os.path.exists(folder):
                n += 1
                folder = os.path.join(self.save_root, f"{name}_n{n}")
            os.makedirs(folder)
            self.scene.save(os.path.join(folder, "scene.npz"))
            cv2.imwrite(os.path.join(folder, "color.jpg"), self.scene.color, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
            with open(os.path.join(folder, "overlay.jpg"), "wb") as f:
                f.write(self.overlay or b"")
            if self.hmap is not None:                       # 높이 지도: 격자 원본, 그림, 판 좌표 점구름
                np.save(os.path.join(folder, "heightmap.npy"), self.hmap["h"])
                with open(os.path.join(folder, "heightmap.jpg"), "wb") as f:
                    f.write(self.hmap_img[0] or b"")
                CD.write_ply(os.path.join(folder, "cloud.ply"), self.scene, self.hmap)
            rec = dict(self.result, label=label, camera=self.scene.meta, saved_at=datetime.now().isoformat(timespec="seconds"),
                       note="좌표는 깊이 카메라 기준 mm (로봇 좌표 아님). 수평 대비 기울기는 가속도계 값이라 대략 ±1°. "
                            "taps 는 돌리기 전 원래 사진(color.jpg) 기준 0~1 좌표. rotated 가 참이면 overlay.jpg 와 "
                            "downhill_screen 은 180° 돌린 화면 기준. heightmap.npy 는 판에서의 높이 [mm] 격자 "
                            "(칸 크기 hmap.grid_mm, NaN = 못 잰 곳), profiles 의 p0·p1 은 그 격자의 (열, 행). "
                            "cloud.ply 는 판 좌표 점구름 (x 오른쪽, y 아래, z 높이, mm).",
                       settings={"tol_min_mm": CD.TOL_MIN_MM, "tol_k": CD.TOL_K, "tol_sigma_lo": CD.TOL_SIGMA_LO,
                                 "tol_sigma_hi": CD.TOL_SIGMA_HI, "erode_px": CD.ERODE_PX,
                                 "disc_margin_mm": CD.DISC_MARGIN_MM, "local_radius_mm": CD.LOCAL_RADIUS_MM,
                                 "tol_mm": {k: round(v["tol_mm"], 3) for k, v in self.planes.items()}})
            with open(os.path.join(folder, "result.json"), "w", encoding="utf-8") as f:
                json.dump(rec, f, ensure_ascii=False, indent=2)
            return folder
        finally:
            self.busy.release()


# ─────────────────────────── HTTP ───────────────────────────

BOUNDARY = "frame"


RUN_FILE_TYPES = {".mp4": "video/mp4", ".avi": "video/x-msvideo", ".jpg": "image/jpeg",
                  ".csv": "text/csv; charset=utf-8", ".json": "application/json; charset=utf-8"}
RUN_LIST_KEYS = ("key", "id", "name", "label", "source", "started_at", "duration_s", "dir", "cams", "depth")


def make_handler(svc, key, lan_url, measure=None, settings_path=None, svc2=None, find2=None, recorder=None):
    """svc2 = 둘째 카메라 서비스 (없으면 화면 하나), find2() = 지금 꽂힌 둘째 카메라 후보 [(경로, 이름)],
    recorder = 인쇄를 찍는 녹화기 (camera_run.Recorder, 없으면 그 카드가 안 보인다)."""
    def cam2_status():
        if svc2 is None:
            return None
        try:
            found = find2() if find2 else []
        except OSError:
            found = []
        return dict(svc2.status(), present=bool(found), name=found[0][1] if found else "")

    def pick(n):
        """카메라 번호(1 또는 2) → 서비스. 없는 번호면 None."""
        return svc if n == 1 else svc2 if n == 2 else None

    class H(BaseHTTPRequestHandler):
        server_version = "CameraWeb/1"
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *args):
            pass

        def _q(self):
            u = urllib.parse.urlparse(self.path)
            return u.path, {k: v[0] for k, v in urllib.parse.parse_qs(u.query).items()}

        def _authed(self, q):
            return secrets.compare_digest(q.get("k", "") or self.headers.get("X-Key", ""), key)

        def _send(self, code, body, ctype="application/json; charset=utf-8"):
            if isinstance(body, (dict, list)):
                body = json.dumps(body, ensure_ascii=False).encode("utf-8")
            elif isinstance(body, str):
                body = body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _send_file(self, path, ctype):
            """기록 파일 하나. 영상을 휴대폰에서 틀 수 있게 일부만 달라는 요청(Range)을 받는다."""
            try:
                f = open(path, "rb")
            except OSError:
                return self._send(404, {"error": "파일이 없습니다"})
            with f:
                size = os.fstat(f.fileno()).st_size
                start, end, code = 0, size - 1, 200
                m = re.match(r"bytes=(\d*)-(\d*)$", (self.headers.get("Range") or "").strip())
                if m and (m.group(1) or m.group(2)):
                    if m.group(1):
                        start = int(m.group(1))
                        end = min(int(m.group(2)), size - 1) if m.group(2) else size - 1
                    else:
                        start = max(0, size - int(m.group(2)))
                    if start > end:
                        self.send_response(416)
                        self.send_header("Content-Range", f"bytes */{size}")
                        self.send_header("Content-Length", "0")
                        self.end_headers()
                        return None
                    code = 206
                self.send_response(code)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(end - start + 1))
                self.send_header("Accept-Ranges", "bytes")
                if code == 206:
                    self.send_header("Content-Range", f"bytes {start}-{end}/{size}")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                f.seek(start)
                left = end - start + 1
                try:
                    while left > 0:
                        chunk = f.read(min(1 << 16, left))
                        if not chunk:
                            break
                        self.wfile.write(chunk)
                        left -= len(chunk)
                except (BrokenPipeError, ConnectionResetError, OSError):
                    self.close_connection = True
            return None

        def _stream(self, cam):
            self.send_response(200)
            self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            self.close_connection = True
            cam.add_viewer(1)
            seq = -1
            try:
                while True:
                    jpeg, seq = cam.wait_frame(seq)
                    if jpeg is None:                     # 카메라 없음: 연결은 두고 기다린다
                        self.wfile.write(b"\r\n")        # 끊긴 브라우저를 여기서 알아챈다
                        self.wfile.flush()
                        continue
                    self.wfile.write(f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\n"
                                     f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii"))
                    self.wfile.write(jpeg)
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                cam.add_viewer(-1)

        def do_GET(self):
            path, q = self._q()
            if not self._authed(q):
                return self._send(401, LOCKED_HTML, "text/html; charset=utf-8")
            if path == "/":
                return self._send(200, PAGE_HTML.replace("__LAN_URL__", lan_url).replace("__UI__", UI_VERSION),
                                  "text/html; charset=utf-8")
            if path == "/stream.mjpg":
                return self._stream(svc)
            if path == "/stream2.mjpg" and svc2 is not None:
                return self._stream(svc2)
            if path == "/status":                    # 상태만 본다 (카메라를 켜 두는 건 영상 연결이다)
                return self._send(200, dict(svc.status(), ui=UI_VERSION, cam2=cam2_status(),
                                            run=None if recorder is None else recorder.state()))
            if path == "/run/list" and recorder is not None:
                runs = []
                for r in recorder.recent():
                    runs.append({k: r.get(k) for k in RUN_LIST_KEYS})
                    runs[-1]["note"] = "" if r.get("reason") in CR.NORMAL_ENDS else (r.get("reason") or "")
                return self._send(200, {"runs": runs})
            if path == "/run/file" and recorder is not None:
                rec, name = recorder.find(q.get("key", "")), q.get("name", "")
                if rec is None or name != os.path.basename(name) or name not in (rec.get("files") or []):
                    return self._send(404, {"error": "그런 기록 파일이 없습니다"})
                return self._send_file(os.path.join(rec["dir"], name),
                                       RUN_FILE_TYPES.get(os.path.splitext(name)[1].lower(),
                                                          "application/octet-stream"))
            if path == "/snapshot.jpg" or (path == "/snapshot2.jpg" and svc2 is not None):
                jpeg, why = (svc if path == "/snapshot.jpg" else svc2).latest()
                if jpeg is None:
                    return self._send(503, {"error": why})
                return self._send(200, jpeg, "image/jpeg")
            if path == "/measure/image.jpg" and measure is not None:
                jpeg = measure.image(q.get("id", ""))
                if jpeg is None:
                    return self._send(404, {"error": "찍은 장면이 없습니다"})
                return self._send(200, jpeg, "image/jpeg")
            if path == "/measure/heightmap.jpg" and measure is not None:
                jpeg = measure.hmap_image(q.get("id", ""))
                if jpeg is None:
                    return self._send(404, {"error": "높이 지도가 없습니다"})
                return self._send(200, jpeg, "image/jpeg")
            if path == "/measure/surface.json" and measure is not None:
                sv = measure.surface(q.get("id", ""))
                if sv is None:
                    return self._send(404, {"error": "높이 지도가 없습니다"})
                return self._send(200, sv)
            if path == "/measure/state" and measure is not None:
                res = measure.state(q.get("id", ""))
                if res is None:
                    return self._send(404, {"error": "찍은 장면이 없습니다"})
                return self._send(200, res)
            return self._send(404, {"error": "없는 주소"})

        def _body(self):
            n = int(self.headers.get("Content-Length") or 0)
            if n <= 0:
                return {}
            if n > 4096:
                self.rfile.read(n) if n < 1 << 20 else None
                raise ValueError("요청이 너무 큽니다")
            data = json.loads(self.rfile.read(n).decode("utf-8") or "{}")
            if not isinstance(data, dict):
                raise ValueError("요청 형식이 틀립니다")
            return data

        def do_POST(self):
            path, q = self._q()
            if not self._authed(q):
                return self._send(401, {"error": "열쇠가 틀립니다"})
            try:
                body = self._body()
            except (ValueError, UnicodeDecodeError) as exc:
                return self._send(400, {"error": f"요청을 못 읽었습니다: {exc}"})
            if path in ("/save", "/rotate"):
                n = body.get("cam", 1)                      # 1 = 재는 카메라(Gemini), 2 = 둘째 카메라
                target = pick(n) if isinstance(n, int) and not isinstance(n, bool) else None
                if target is None:
                    return self._send(400, {"error": "cam 은 1 또는 2 (2 는 둘째 카메라가 있을 때)"})
            if path == "/save":
                try:
                    return self._send(200, {"saved": target.save_snapshot(), "cam": n})
                except (RuntimeError, OSError) as exc:
                    return self._send(503, {"error": str(exc)})
            if path == "/rotate":
                on = body.get("on")
                if not isinstance(on, bool):
                    return self._send(400, {"error": "on 은 true 또는 false"})
                target.rotate180 = on
                kept = True
                if settings_path:
                    try:
                        cur = load_settings(settings_path)  # 다른 카메라의 설정은 그대로 둔다
                        cur["rotate180" if n == 1 else "rotate180_2"] = on
                        save_settings(cur, settings_path)
                    except OSError:
                        kept = False                        # 화면은 돌아가지만 다시 켜면 잊는다
                if n == 1 and measure is not None:
                    measure.rerender()
                return self._send(200, {"rotate180": on, "kept": kept, "cam": n})
            if path in ("/run/start", "/run/stop", "/run/auto") and recorder is not None:
                if path == "/run/auto":
                    on = body.get("on")
                    if not isinstance(on, bool):
                        return self._send(400, {"error": "on 은 true 또는 false"})
                    kept = bool(settings_path)
                    if settings_path:
                        try:
                            cur = load_settings(settings_path)
                            cur["auto_capture"] = on
                            save_settings(cur, settings_path)
                        except OSError:
                            kept = False
                    return self._send(200, {"enabled": on, "kept": kept, "run": recorder.state()})
                if path == "/run/start":
                    if body.get("source") == "launcher":    # 대시보드의 런 감싸기가 보낸 알림 (camera_run.py start)
                        res = recorder.start(run_id=str(body.get("id") or ""), rtype=str(body.get("type") or ""),
                                             name=str(body.get("name") or ""), source="launcher",
                                             pid=body.get("pid"), log=body.get("log"))
                    else:                                   # 화면의 [지금부터 찍기]
                        res = recorder.start(label=str(body.get("label") or ""))
                else:
                    res = recorder.stop(run_id=str(body.get("id") or "") or None, rc=body.get("rc"),
                                        log=body.get("log"))
                res["run"] = recorder.state()
                if not res.get("ok"):
                    res["error"] = res.get("why", "")
                return self._send(200 if res.get("ok") else 409, res)
            if path.startswith("/measure/") and measure is not None:
                try:
                    mid = str(body.get("id", ""))
                    if path == "/measure/capture":
                        return self._send(200, measure.capture())
                    if path == "/measure/tap":
                        rev = body.get("rev")
                        return self._send(200, measure.tap(mid, str(body.get("role", "")),
                                                           float(body.get("x", -1)), float(body.get("y", -1)),
                                                           rev=None if rev is None else int(rev)))
                    if path == "/measure/clear":
                        return self._send(200, measure.clear(mid, str(body.get("role", ""))))
                    if path == "/measure/heightmap":
                        return self._send(200, measure.make_hmap(mid))
                    if path == "/measure/profile":
                        hrev = body.get("hrev")
                        return self._send(200, measure.add_profile(
                            mid, float(body.get("x0", -1)), float(body.get("y0", -1)),
                            float(body.get("x1", -1)), float(body.get("y1", -1)),
                            hrev=None if hrev is None else int(hrev)))
                    if path == "/measure/profile_clear":
                        return self._send(200, measure.clear_profiles(mid))
                    if path == "/measure/save":
                        return self._send(200, {"saved": measure.save(mid, str(body.get("label", "")))})
                except MeasureBusy as exc:
                    return self._send(409, {"error": str(exc)})
                except MeasureStale as exc:
                    return self._send(409, {"error": str(exc), "result": measure.state(mid)})
                except CD.DepthError as exc:
                    return self._send(422, {"error": str(exc)})
                except (TypeError, ValueError) as exc:
                    return self._send(400, {"error": f"요청 값이 틀립니다: {exc}"})
                except OSError as exc:
                    return self._send(500, {"error": f"저장 실패: {exc}"})
            return self._send(404, {"error": "없는 주소"})
    return H


def make_server(svc, key, host="0.0.0.0", port=PORT, measure=None, settings_path=None, svc2=None, find2=None,
                recorder=None):
    lan_url = f"http://{lan_ip()}:{port}/?k={key}"
    httpd = ThreadingHTTPServer((host, port),
                                make_handler(svc, key, lan_url, measure, settings_path, svc2, find2, recorder))
    httpd.daemon_threads = True
    return httpd, lan_url


LOCKED_HTML = """<!doctype html><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>관제 카메라</title>
<body style="font-family:Pretendard,system-ui,sans-serif;padding:32px;color:#171717">
<h2>열쇠가 필요합니다</h2>
<p>로봇 PC 에서 <code>python3 camera_web.py --url</code> 로 나온 주소로 들어오세요.</p>"""

PAGE_HTML = """<!doctype html>
<html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>관제 카메라</title>
<style>
  :root { --lav100:#E8E2F3; --lav200:#D7CAE9; --purple:#9558B2; --ink:#171717; --gray700:#4A515A;
          --gray100:#EEEEF1; --gray300:#D5D7DB; --green:#43B66F; --coral:#EB5548; }
  * { box-sizing: border-box; }
  [hidden] { display:none !important; }     /* display 를 정한 요소(.msg, .pill, canvas)도 hidden 이면 숨긴다 */
  body { margin:0; background:#fff; color:var(--ink);
         font-family: Pretendard, "Pretendard Variable", "Noto Sans KR", system-ui, sans-serif; }
  .bar { height:6px; background:linear-gradient(90deg, var(--lav200), #fff); }
  main { max-width:1100px; margin:0 auto; padding:16px; }
  main.two { max-width:1700px; }            /* 카메라가 둘이면 넓게, 화면을 나란히 */
  main.two #mcard, main.two #rcard { max-width:1068px; }
  .views { display:grid; gap:14px; grid-template-columns:minmax(0,1fr); }
  @media (min-width:900px) { main.two .views { grid-template-columns:minmax(0,1fr) minmax(0,1fr); } }
  .vt { font-size:15px; font-weight:600; margin:2px 2px 8px; }
  .vt small { font-weight:400; color:var(--gray700); margin-left:6px; }
  h1 { font-size:22px; margin:8px 0 12px; }
  .card { background:var(--lav100); border-radius:16px; padding:12px; }
  .view { position:relative; background:#111; border-radius:12px; overflow:hidden; aspect-ratio:16/9; }
  .view img { width:100%; height:100%; object-fit:contain; display:block; }
  .msg { position:absolute; inset:0; display:flex; align-items:center; justify-content:center;
         color:#fff; text-align:center; padding:16px; font-size:16px; line-height:1.5; }
  .row { display:flex; flex-wrap:wrap; gap:8px; align-items:center; margin-top:12px; }
  .pill { display:inline-flex; align-items:center; gap:6px; background:#fff; border-radius:999px;
          padding:6px 12px; font-size:14px; color:var(--gray700); }
  .dot { width:10px; height:10px; border-radius:50%; background:var(--gray300); }
  .dot.on { background:var(--green); } .dot.bad { background:var(--coral); }
  button { font:inherit; font-size:15px; border:0; border-radius:10px; padding:10px 16px;
           background:var(--purple); color:#fff; cursor:pointer; }
  button.sub { background:#fff; color:var(--ink); border:1px solid var(--gray300); }
  button.sub.active { border:2px solid var(--purple); background:#F5EEFA; padding:9px 15px; }
  button:disabled { opacity:.5; cursor:default; }
  .note { font-size:13px; color:var(--gray700); margin-top:10px; word-break:break-all; }
  #saved, #saved2, #msaved { font-size:14px; color:var(--gray700); word-break:break-all; }
  #rlist a { color:var(--purple); font-weight:600; text-decoration:none; }
  #rlist td { word-break:break-all; }
  h2 { font-size:18px; margin:0 0 6px; }
  .card + .card { margin-top:16px; }
  .steps { display:flex; flex-wrap:wrap; gap:8px; margin:10px 0; }
  button.role { background:#fff; color:var(--ink); border:2px solid var(--gray300); }
  button.role.on { border-color:var(--purple); background:#F5EEFA; }
  button.role.done::after { content:" ✓"; color:var(--green); font-weight:700; }
  #mimg { cursor:crosshair; touch-action:manipulation; }
  .big { font-size:34px; font-weight:700; line-height:1.1; }
  .big small { font-size:15px; font-weight:400; color:var(--gray700); margin-left:6px; }
  .res { background:#fff; border-radius:12px; padding:12px 14px; margin-top:12px; }
  .res table { border-collapse:collapse; width:100%; font-size:14px; margin-top:8px; }
  .res td { padding:5px 4px; border-top:1px solid var(--gray100); vertical-align:top; }
  .res td:first-child { color:var(--gray700); white-space:nowrap; width:1%; padding-right:14px; }
  .warn { color:var(--coral); font-size:14px; margin-top:6px; }
  #hview { background:#EEEEF1; aspect-ratio:auto; }
  #himg { cursor:crosshair; touch-action:manipulation; }
  .pin { position:absolute; width:14px; height:14px; border-radius:50%; background:#fff; border:3px solid #171717;
         transform:translate(-50%,-50%); pointer-events:none; }
  canvas.plot { width:100%; background:#fff; border-radius:12px; margin-top:12px; display:block; }
  #hcanvas { touch-action:none; cursor:grab; }
  .sw { display:inline-block; width:12px; height:12px; border-radius:3px; margin-right:6px; vertical-align:-1px; }
  input[type=text] { font:inherit; font-size:15px; padding:9px 10px; border:1px solid var(--gray300);
                     border-radius:10px; min-width:0; flex:1 1 140px; max-width:260px; }
  :fullscreen .view, .view:fullscreen { border-radius:0; aspect-ratio:auto; }
</style></head>
<body><div class="bar"></div><main>
<h1>관제 카메라</h1>
<div class="warn" id="uinote" hidden>서버가 새 버전으로 바뀌었습니다. <button class="sub" onclick="location.reload()">새로고침</button></div>
<div class="card">
  <div class="views">
    <div class="cell">
      <div class="vt" id="t1" hidden>재는 카메라<small>Gemini 2 (깊이)</small></div>
      <div class="view" id="view">
        <img id="cam" alt="카메라 화면">
        <div class="msg" id="msg">카메라를 켜는 중…</div>
      </div>
      <div class="row">
        <span class="pill"><span class="dot" id="dot"></span><span id="state">확인 중</span></span>
        <span class="pill" id="info" hidden></span>
        <button id="save">사진 저장</button>
        <button class="sub" id="full">전체 화면</button>
        <button class="sub" id="rot">화면 180° 돌리기</button>
        <span id="saved"></span>
      </div>
    </div>
    <div class="cell" id="cell2" hidden>
      <div class="vt">전체 보기 카메라<small id="name2"></small></div>
      <div class="view" id="view2">
        <img id="cam2" alt="둘째 카메라 화면">
        <div class="msg" id="msg2">카메라를 켜는 중…</div>
      </div>
      <div class="row">
        <span class="pill"><span class="dot" id="dot2"></span><span id="state2">확인 중</span></span>
        <span class="pill" id="info2" hidden></span>
        <button id="save2">사진 저장</button>
        <button class="sub" id="full2">전체 화면</button>
        <button class="sub" id="rot2">화면 180° 돌리기</button>
        <span id="saved2"></span>
      </div>
    </div>
  </div>
  <div class="note">다른 기기에서 볼 주소: __LAN_URL__<br>
  이 화면을 닫으면 10초 뒤 카메라가 꺼집니다. 로봇을 움직이는 기능은 없습니다.<br>
  USB 카메라를 하나 더 꽂으면 '전체 보기' 화면이 옆에 생깁니다 (노트북 내장 카메라는 안 씁니다).</div>
</div>

<div class="card" id="rcard" hidden>
  <h2>인쇄할 때 자동으로 찍기</h2>
  <div class="note" style="margin-top:0">대시보드에서 인쇄를 시작하면 시작·끝 사진, 빨리 감기 영상(1초에 한 장, 10배속), 끝난 뒤 깊이 한 장을
  그 인쇄의 기록 폴더(experiment_records/auto/런 번호/camera)에 넣습니다. 찍는 동안에는 이 화면을 닫아도 카메라가 켜져 있습니다.
  로봇 없이 찍으려면 [지금부터 찍기] 를 누르세요 (experiment_records/camera_runs 에 남습니다).</div>
  <div class="row">
    <span class="pill"><span class="dot" id="rdot"></span><span id="rstate">확인 중</span></span>
    <button class="sub" id="rauto">자동 찍기</button>
    <input type="text" id="rlabel" placeholder="이름표 (예: 손으로 짜기)" maxlength="40">
    <button id="rstart">지금부터 찍기</button>
    <button id="rstop" hidden>그만 찍기</button>
    <span id="rmsg" class="note" style="margin:0"></span>
  </div>
  <div class="warn" id="rwarn" hidden></div>
  <div class="res" id="rlist" hidden></div>
</div>

<div class="card" id="mcard">
  <h2>깊이로 재기</h2>
  <div class="note" style="margin-top:0">깊이 영상을 찍어 판 위에 쌓인 것의 높이·폭·부피를 잽니다 (찍는 약 10초 동안 실시간 화면이 멈춥니다).
  ① 찍은 사진에서 판의 <b>빈 곳</b>을 누르면 그 면이 높이의 기준이 됩니다 (보라색 원 안의 점으로 평면을 맞춥니다).
  이어서 [높이 지도 만들기]. 압출선처럼 낮은 것을 재려면 카메라를 판 <b>정면 20~30 cm</b> 에 두세요.
  ② 기준면(테이블)까지 누르면 판의 기울기도 나옵니다.</div>
  <div class="row"><button id="mstart">깊이 찍기</button><span id="mbusy" class="note" style="margin:0"></span></div>
  <div id="mwork" hidden>
    <div class="steps">
      <button class="role on" data-role="plate">① 판의 빈 곳 누르기</button>
      <button class="role" data-role="ref">② 기준면 누르기 (기울기를 볼 때)</button>
    </div>
    <div class="view"><img id="mimg" alt="찍은 사진"><div class="msg" id="mmsg" hidden></div></div>
    <div class="warn" id="merr"></div>
    <div class="res" id="mres" hidden></div>
    <div class="row"><button class="sub" id="hmake" hidden>높이 지도 만들기</button>
      <span class="note" id="hnote" style="margin:0"></span></div>
    <div id="hwork" hidden>
      <div class="note" style="margin-top:8px">판을 정면으로 편 그림입니다. 색은 판에서의 높이, 회색은 못 잰 곳, 흰 테두리는 판입니다.
      두 점을 누르면 그 선의 단면(높이·폭·단면적)이 나옵니다. 압출선은 가로질러 긋고, 선은 판 위에서 시작해 판 위에서 끝내세요.</div>
      <div class="view" id="hview"><img id="himg" alt="높이 지도"><div class="pin" id="hpin" hidden></div></div>
      <div class="res" id="hres"></div>
      <canvas class="plot" id="hchart" width="900" height="260"></canvas>
      <div class="row"><button class="sub" id="hclear">선 지우기</button><button class="sub" id="h3d">3D 로 보기</button>
        <label class="note" id="hexl" style="margin:0" hidden>높이 과장 <input type="range" id="hex" min="1" max="10" value="3"></label></div>
      <canvas class="plot" id="hcanvas" width="900" height="520" hidden></canvas>
    </div>
    <div class="row">
      <input type="text" id="mlabel" placeholder="이름표 (예: 쐐기20도)" maxlength="40">
      <button id="msave">기록 저장</button>
      <button class="sub" id="mclose">닫기</button>
      <span id="msaved"></span>
    </div>
  </div>
</div>
</main>
<script>
const K = new URLSearchParams(location.search).get('k') || '';
const UI = '__UI__';
const $ = (id) => document.getElementById(id);
let DOWN = false;
// 화면 하나(카메라 하나)의 영상·상태·단추. n = 카메라 번호, sfx = 요소 이름 끝 ('' 또는 '2')
function mkView(n, sfx) {
  const v = {n: n, on: false, rot: null, cam: $('cam' + sfx), msg: $('msg' + sfx), dot: $('dot' + sfx),
             state: $('state' + sfx), info: $('info' + sfx), saved: $('saved' + sfx), rotb: $('rot' + sfx)};
  v.start = () => { v.on = true; v.cam.src = '/stream' + sfx + '.mjpg?k=' + encodeURIComponent(K) + '&t=' + Date.now(); };
  v.stop = () => { v.on = false; v.cam.src = ''; };
  v.cam.onerror = () => setTimeout(() => { if (v.on && !document.hidden) v.start(); }, 2000);   // 끈 화면은 다시 안 잇는다
  v.setRot = (on) => {
    const changed = v.rot !== null && v.rot !== on;
    v.rot = on;
    v.rotb.classList.toggle('active', on);
    v.rotb.textContent = on ? '화면 180° 돌림 (켜짐)' : '화면 180° 돌리기';
    if (changed && n === 1) mrefresh();                    // 재는 카메라를 돌리면 찍어 둔 사진도 돈다
  };
  v.show = (s) => {
    const starting = s.state === '꺼짐' || s.state.startsWith('카메라를 켜는 중');
    v.dot.className = 'dot ' + (s.live ? 'on' : (starting ? '' : 'bad'));
    v.state.textContent = s.live ? '켜짐' : (starting ? '켜는 중' : s.state);
    v.msg.hidden = s.live; if (!s.live) v.msg.textContent = starting ? '카메라를 켜는 중…' : s.state;
    v.info.hidden = !s.live;
    if (s.live) v.info.textContent = s.width + '×' + s.height + ' · 보는 기기 ' + s.viewers;
    v.setRot(!!s.rotate180);
  };
  v.down = () => {
    v.dot.className = 'dot bad'; v.state.textContent = '서버 연결 끊김'; v.info.hidden = true;
    v.msg.hidden = false; v.msg.textContent = '로봇 PC 의 카메라 서버에 연결할 수 없습니다';
  };
  $('save' + sfx).onclick = async (ev) => {
    ev.target.disabled = true; v.saved.textContent = '저장 중…';
    try {
      const r = await fetch('/save?k=' + encodeURIComponent(K), {method: 'POST',
        headers: {'Content-Type': 'application/json'}, body: JSON.stringify({cam: n})});
      const j = await r.json();
      v.saved.textContent = r.ok ? '저장: ' + j.saved : '저장 실패: ' + j.error;
    } catch (e) { v.saved.textContent = '저장 실패: 서버 연결 끊김'; }
    ev.target.disabled = false;
  };
  $('full' + sfx).onclick = () => {
    const box = $('view' + sfx);
    if (document.fullscreenElement) document.exitFullscreen(); else if (box.requestFullscreen) box.requestFullscreen();
  };
  v.rotb.onclick = async (ev) => {
    ev.target.disabled = true;
    try {
      const r = await fetch('/rotate?k=' + encodeURIComponent(K), {method: 'POST',
        headers: {'Content-Type': 'application/json'}, body: JSON.stringify({on: !v.rot, cam: n})});
      const j = await r.json();
      if (r.ok) { v.setRot(j.rotate180); v.saved.textContent = j.kept ? '' : '돌렸지만 설정을 저장하지 못했습니다'; }
      else v.saved.textContent = '돌리기 실패: ' + (j.error || r.status);
    } catch (e) { v.saved.textContent = '돌리기 실패: 서버 연결 끊김'; }
    ev.target.disabled = false;
  };
  return v;
}
const V1 = mkView(1, ''), V2 = mkView(2, '2');
function setTwo(c2) {                    // 둘째 카메라가 꽂혔나: 화면을 나란히 놓거나 하나로 되돌린다
  const cell = $('cell2'), on = !!c2;
  if (on) $('name2').textContent = c2.name || '';
  if (on === !cell.hidden) return;
  cell.hidden = !on; $('t1').hidden = !on;
  document.querySelector('main').classList.toggle('two', on);
  if (on) { if (!document.hidden) V2.start(); } else V2.stop();
}
async function poll() {
  if (document.hidden) return;
  try {
    const r = await fetch('/status?k=' + encodeURIComponent(K), {cache:'no-store'});
    const s = await r.json();
    if (DOWN) { DOWN = false; for (const v of [V1, V2]) if (v.on) v.start(); }   // 서버가 돌아왔다: 끊긴 영상을 다시 잇는다
    if (s.ui && s.ui !== UI) $('uinote').hidden = false;
    V1.show(s);
    const c2 = s.cam2 && s.cam2.present ? s.cam2 : null;
    setTwo(c2);
    if (c2) V2.show(c2);
    rshow(s.run);
  } catch (e) {
    DOWN = true;
    V1.down(); V2.down();
  }
}
document.addEventListener('visibilitychange', () => {
  if (document.hidden) { V1.stop(); V2.stop(); }
  else { V1.start(); if (!$('cell2').hidden) V2.start(); poll(); }
});
V1.start(); poll(); setInterval(poll, 2000);

// ── 깊이로 재기
const M = {id: null, role: 'plate', res: null, busy: false};
const esc = (t) => String(t).replace(/[&<>"]/g, (c) => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c]));
async function mpost(path, body) {
  const r = await fetch(path + '?k=' + encodeURIComponent(K), {method: 'POST',
    headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body || {})});
  let j = {}; try { j = await r.json(); } catch (e) {}
  if (!r.ok) { const err = new Error(j.error || ('서버 오류 ' + r.status)); err.data = j; throw err; }
  return j;
}
async function mrefresh() {              // 화면을 돌렸거나 다른 기기가 바꿨을 때 사진·결과를 다시 받는다
  if (!M.id) return;
  try {
    const r = await fetch('/measure/state?k=' + encodeURIComponent(K) + '&id=' + M.id, {cache: 'no-store'});
    if (r.ok) mshow(await r.json());
  } catch (e) {}
}
function mrole(role) {
  M.role = role;
  document.querySelectorAll('button.role').forEach((b) => b.classList.toggle('on', b.dataset.role === role));
}
function planeRow(name, color, p) {
  if (!p) return '';
  const size = p.disc ? '잰 자리 지름 약 ' + ((p.size_mm[0] + p.size_mm[1]) / 2).toFixed(0) + ' mm 원'
                      : '크기 약 ' + p.size_mm[0].toFixed(0) + '×' + p.size_mm[1].toFixed(0) + ' mm';
  return '<tr><td><span class="sw" style="background:' + color + '"></span>' + name + '</td><td>점 ' +
    p.points.toLocaleString() + '개 · 맞춤 잔차 ' + p.rms_mm.toFixed(2) + ' mm · ' + size +
    ' · 카메라에서 ' + (p.distance_mm / 10).toFixed(0) + ' cm</td></tr>';
}
function mshow(res) {
  M.res = res; M.id = res.id;
  $('mimg').src = '/measure/image.jpg?k=' + encodeURIComponent(K) + '&id=' + res.id + '&r=' + res.rev;
  document.querySelectorAll('button.role').forEach((b) => b.classList.toggle('done', !!res[b.dataset.role]));
  hshow(res);
  const box = $('mres');
  if (!res.plate && !res.ref) { box.hidden = true; return; }
  let h = '';
  if (res.tilt_deg !== null) {
    h += '<div class="big">' + res.tilt_deg.toFixed(1) + '°<small>판 기울기 (기준면 대비)</small></div>';
  } else if (res.plate && res.plate.tilt_from_level_deg !== null) {
    h += '<div class="big">약 ' + res.plate.tilt_from_level_deg.toFixed(0) +
         '°<small>판 기울기 (수평 대비, 가속도계라 ±1° 쯤). 기준면을 누르면 정확해집니다</small></div>';
  }
  h += '<table>';
  if (res.height_mm !== null) h += '<tr><td>누른 자리 높이</td><td>기준면에서 ' + res.height_mm.toFixed(1) + ' mm <span style="color:var(--gray700)">(판에서 누른 곳)</span></td></tr>';
  if (res.downhill_screen) h += '<tr><td>내리막 방향</td><td>화면의 ' + res.downhill_screen + ' 쪽 (사진의 화살표)</td></tr>';
  if (res.has_level && (res.plate || res.ref)) {
    const a = [];
    if (res.plate) a.push('판 ' + res.plate.tilt_from_level_deg.toFixed(1) + '°');
    if (res.ref) a.push('기준면 ' + res.ref.tilt_from_level_deg.toFixed(1) + '°');
    h += '<tr><td>수평 대비 (대략)</td><td>' + a.join(' · ') + ' <span style="color:var(--gray700)">가속도계 기준, ±1° 쯤</span></td></tr>';
  }
  h += planeRow('판', '#9558B2', res.plate) + planeRow('기준면', '#43B66F', res.ref);
  h += '</table>';
  for (const w of res.warnings) h += '<div class="warn">⚠ ' + esc(w) + '</div>';
  box.innerHTML = h; box.hidden = false;
}
async function mcapture() {
  if (M.busy) return;
  M.busy = true; $('mstart').disabled = true; $('merr').textContent = ''; $('msaved').textContent = '';
  $('mbusy').textContent = '깊이를 찍는 중… (약 10초)';
  try {
    const res = await mpost('/measure/capture');
    $('mwork').hidden = false; $('mstart').textContent = '다시 찍기';
    mrole('plate'); mshow(res);
    $('mbusy').textContent = '사진에서 판의 빈 곳을 누르세요';
  } catch (e) { $('mbusy').textContent = '실패: ' + e.message; }
  M.busy = false; $('mstart').disabled = false;
}
$('mstart').onclick = mcapture;
document.querySelectorAll('button.role').forEach((b) => { b.onclick = () => mrole(b.dataset.role); });
$('mimg').onclick = async (ev) => {
  if (M.busy || !M.id) return;
  const img = $('mimg'), r = img.getBoundingClientRect();
  const s = Math.min(r.width / img.naturalWidth, r.height / img.naturalHeight);   // object-fit: contain
  const w = img.naturalWidth * s, h = img.naturalHeight * s;
  const x = (ev.clientX - r.left - (r.width - w) / 2) / w, y = (ev.clientY - r.top - (r.height - h) / 2) / h;
  if (x < 0 || x > 1 || y < 0 || y > 1) return;
  M.busy = true; $('merr').textContent = ''; $('mbusy').textContent = '면을 찾는 중…';
  try {
    const res = await mpost('/measure/tap', {id: M.id, role: M.role, x: x, y: y, rev: M.res ? M.res.rev : null});
    mshow(res);
    if (M.role === 'plate' && !res.ref) { mrole('ref'); $('mbusy').textContent = '[높이 지도 만들기] 를 누르거나, 기울기를 보려면 기준면(테이블)을 누르세요'; }
    else $('mbusy').textContent = '다른 자리를 누르면 그 면으로 바뀝니다';
  } catch (e) {
    if (e.data && e.data.result) mshow(e.data.result);
    $('merr').textContent = '⚠ ' + e.message; $('mbusy').textContent = '';
  }
  M.busy = false;
};
$('msave').onclick = async () => {
  if (M.busy || !M.id) return;
  M.busy = true; $('msaved').textContent = '저장 중…';
  try {
    const j = await mpost('/measure/save', {id: M.id, label: $('mlabel').value});
    $('msaved').textContent = '저장: ' + j.saved;
  } catch (e) { $('msaved').textContent = '저장 실패: ' + e.message; }
  M.busy = false;
};
$('mclose').onclick = () => { $('mwork').hidden = true; $('mbusy').textContent = ''; $('mstart').textContent = '깊이 찍기'; };

// ── 인쇄할 때 자동으로 찍기: 상태, 켜고 끄기, 손으로 시작·끝, 최근 기록
const R = {rev: -1, active: null, busy: false};
function rdur(s) { s = Math.round(s || 0); const m = Math.floor(s / 60); return (m ? m + '분 ' : '') + (s % 60) + '초'; }
function rwhen(iso) { return String(iso || '').slice(5, 16).replace('T', ' '); }
function rshow(run) {
  $('rcard').hidden = !run;
  if (!run) return;
  const a = run.active;
  R.active = a;
  let t = '쉬는 중';
  if (a) {
    const n = Object.values(a.frames).reduce((x, y) => Math.max(x, y), 0);
    t = '찍는 중 · ' + (a.name || a.id) + ' · ' + rdur(a.elapsed_s) + ' · 사진 ' + n + '장';
  } else if (run.finishing) t = '정리 중 (영상을 만들고 있습니다)';
  $('rdot').className = 'dot ' + (a || run.finishing ? 'on' : '');
  $('rstate').textContent = t;
  $('rauto').classList.toggle('active', run.enabled);
  $('rauto').textContent = run.enabled ? '자동 찍기 켜짐' : '자동 찍기 꺼짐';
  $('rstart').hidden = !!a; $('rlabel').hidden = !!a; $('rstop').hidden = !a;
  $('rwarn').hidden = !run.problem;
  if (run.problem) $('rwarn').textContent = '⚠ ' + rwhen(run.problem.at) + ' 인쇄는 못 찍었습니다: ' + run.problem.why;
  if (run.rev !== R.rev) { R.rev = run.rev; rlist(); }
}
async function rlist() {
  let runs;
  try {
    const r = await fetch('/run/list?k=' + encodeURIComponent(K), {cache: 'no-store'});
    if (!r.ok) return;
    runs = (await r.json()).runs;
  } catch (e) { return; }
  const box = $('rlist');
  box.hidden = !runs.length;
  if (!runs.length) return;
  const link = (run, name, text) => name ? '<a target="_blank" rel="noopener" href="/run/file?k=' + encodeURIComponent(K) +
    '&key=' + encodeURIComponent(run.key) + '&name=' + encodeURIComponent(name) + '">' + text + '</a>' : '';
  let h = '<b>최근 기록</b><table>';
  for (const run of runs) {
    const rows = [];
    for (const n of ['2', '1']) {                          // 전체 보기 카메라를 먼저
      const c = (run.cams || {})[n];
      if (!c) continue;
      const p = [link(run, c.video, '영상'), link(run, c.start, '시작 사진'), link(run, c.end, '끝 사진')].filter(Boolean);
      if (p.length) rows.push((n === '1' ? '재는 카메라' : '전체 보기') + ': ' + p.join(' · '));
    }
    if (run.depth) rows.push('깊이 한 장 있음 (depth_after.npz)');
    h += '<tr><td>' + esc(rwhen(run.started_at)) + '</td><td><b>' + esc(run.name || run.label || run.id) + '</b> · ' +
         rdur(run.duration_s) + (run.note ? ' · <span style="color:var(--coral)">' + esc(run.note) + '</span>' : '') +
         (rows.length ? '<br>' + rows.join('<br>') : '') +
         '<br><span style="color:var(--gray700)">' + esc(run.dir) + '</span></td></tr>';
  }
  box.innerHTML = h + '</table>';
}
async function rdo(path, body, doing) {
  if (R.busy) return;
  R.busy = true; $('rmsg').textContent = doing;
  try {
    const j = await mpost(path, body);
    $('rmsg').textContent = '';
    if (j.run) rshow(j.run);
    return j;
  } catch (e) {
    $('rmsg').textContent = '⚠ ' + e.message;
    if (e.data && e.data.run) rshow(e.data.run);
  } finally { R.busy = false; }
}
$('rauto').onclick = async () => {
  const j = await rdo('/run/auto', {on: !$('rauto').classList.contains('active')}, '');
  if (j && !j.kept) $('rmsg').textContent = '바꿨지만 설정을 저장하지 못했습니다';
};
$('rstart').onclick = async () => {
  const j = await rdo('/run/start', {label: $('rlabel').value}, '시작하는 중…');
  if (j) $('rlabel').value = '';
};
$('rstop').onclick = async () => {
  if (R.active && R.active.source === 'launcher' && !confirm('대시보드가 시작한 인쇄를 찍는 중입니다. 그만 찍을까요?')) return;
  const j = await rdo('/run/stop', {}, '끝내는 중…');
  if (j) $('rmsg').textContent = '정리해서 넣는 중: ' + (j.dest || j.dir || '');
};

// ── 높이 지도: 판을 정면으로 편 그림, 선을 그으면 단면, 3D 로 돌려 보기
const H = {p0: null, surf: null, surfKey: '', yaw: -0.5, el: 0.95, ex: 3, drag: null};
const LINE_COLORS = ['#9558B2', '#3C91BE', '#43B66F', '#EF9231', '#EB5548', '#31485E', '#69328A', '#4A515A'];
function hshow(res) {
  const hm = res.hmap;
  $('hmake').hidden = !res.plate;
  $('hmake').textContent = hm ? '높이 지도 다시 만들기' : '높이 지도 만들기';
  H.p0 = null; $('hpin').hidden = true;
  if (!hm) { $('hwork').hidden = true; H.surf = null; H.surfKey = ''; return; }
  $('hwork').hidden = false;
  const img = $('himg');
  img.onload = () => { $('hview').style.aspectRatio = img.naturalWidth + ' / ' + img.naturalHeight; };
  img.src = '/measure/heightmap.jpg?k=' + encodeURIComponent(K) + '&id=' + res.id + '&r=' + hm.rev;
  let h = '<table>';
  h += '<tr><td>쌓인 것</td><td>부피 ' + (hm.volume_mm3 / 1000).toFixed(2) + ' mL (' + hm.volume_mm3.toFixed(0) +
       ' mm³) · 넓이 ' + hm.area_mm2.toFixed(0) + ' mm² · 가장 높은 곳 ' + hm.max_mm.toFixed(2) + ' mm</td></tr>';
  h += '<tr><td>지도</td><td>' + hm.size_mm[0].toFixed(0) + '×' + hm.size_mm[1].toFixed(0) + ' mm · 한 칸 ' + hm.grid_mm +
       ' mm · 판 높이 잡음 ' + hm.noise_mm.toFixed(2) + ' mm (' + hm.foot_mm.toFixed(2) + ' mm 보다 높아야 셉니다) · 보는 각도 ' +
       hm.view_deg.toFixed(0) + '°</td></tr>';
  res.profiles.forEach((p, i) => {
    const m = p.metrics;
    let t;
    if (m.width_half_mm === null) {
      t = '바닥 잡음과 구분되는 것이 없습니다 (가장 높은 곳 ' + m.peak_mm.toFixed(2) + ' mm, 길이 ' + m.length_mm.toFixed(1) + ' mm)';
    } else {
      t = '높이 <b>' + m.peak_mm.toFixed(2) + ' mm</b>' + (m.plateau_mm !== null ? ' (윗면 ' + m.plateau_mm.toFixed(2) + ')' : '') +
          ' · 폭 <b>' + m.width_half_mm.toFixed(2) + ' mm</b> (반높이), ' + m.width_base_mm.toFixed(2) + ' mm (바닥) · 단면적 ' +
          m.area_mm2.toFixed(2) + ' mm²';
      if (m.hidden_mm > 0.3) t += ' <span style="color:var(--coral)">· 가려진 구간 ' + m.hidden_mm.toFixed(1) +
                                  ' mm (폭·단면적은 그만큼 더 클 수 있음)</span>';
    }
    h += '<tr><td><span class="sw" style="background:' + LINE_COLORS[i % 8] + '"></span>선 ' + (i + 1) + '</td><td>' + t + '</td></tr>';
  });
  $('hres').innerHTML = h + '</table>';
  hchart(res.profiles);
  if (!$('hcanvas').hidden) hload3d();
}
function fitCanvas(c, hpx) {
  const dpr = window.devicePixelRatio || 1, w = Math.max(300, c.clientWidth || 900);
  c.width = Math.round(w * dpr); c.height = Math.round(hpx * dpr); c.style.height = hpx + 'px';
  const g = c.getContext('2d'); g.setTransform(dpr, 0, 0, dpr, 0, 0);
  return [g, w, hpx];
}
function hchart(profiles) {
  const c = $('hchart');
  c.hidden = !profiles.length;
  if (!profiles.length) return;
  const [g, W, Hh] = fitCanvas(c, 260);
  g.fillStyle = '#fff'; g.fillRect(0, 0, W, Hh);
  let smax = 1, hmin = -0.5, hmax = 1;
  for (const p of profiles) {
    smax = Math.max(smax, p.s[p.s.length - 1]);
    for (const v of p.h) if (v !== null) { hmin = Math.min(hmin, v - p.metrics.base_mm); hmax = Math.max(hmax, v - p.metrics.base_mm); }
  }
  hmax += 0.3;
  const L = 44, R = 12, T = 12, B = 30, X = (s) => L + s / smax * (W - L - R), Y = (v) => T + (hmax - v) / (hmax - hmin) * (Hh - T - B);
  g.strokeStyle = '#D5D7DB'; g.fillStyle = '#4A515A'; g.font = '12px sans-serif'; g.lineWidth = 1;
  const ystep = hmax - hmin > 6 ? 2 : hmax - hmin > 3 ? 1 : 0.5;
  for (let v = Math.ceil(hmin / ystep) * ystep; v <= hmax; v += ystep) {
    g.beginPath(); g.moveTo(L, Y(v)); g.lineTo(W - R, Y(v)); g.stroke(); g.fillText(v.toFixed(1), 6, Y(v) + 4);
  }
  const xstep = smax > 60 ? 20 : smax > 30 ? 10 : smax > 12 ? 5 : 2;
  for (let v = 0; v <= smax; v += xstep) { g.fillText(String(v), X(v) - 6, Hh - 10); }
  g.fillText('mm', W - 28, Hh - 10); g.fillText('높이 mm', 6, 12);
  g.strokeStyle = '#171717'; g.beginPath(); g.moveTo(L, Y(0)); g.lineTo(W - R, Y(0)); g.stroke();
  profiles.forEach((p, i) => {
    g.strokeStyle = LINE_COLORS[i % 8]; g.lineWidth = 2; g.beginPath();
    let pen = false;
    for (let k = 0; k < p.s.length; k++) {
      if (p.h[k] === null) { pen = false; continue; }
      const x = X(p.s[k]), y = Y(p.h[k] - p.metrics.base_mm);
      if (pen) g.lineTo(x, y); else g.moveTo(x, y);
      pen = true;
    }
    g.stroke();
  });
}
async function hload3d() {
  if (!M.res || !M.res.hmap) return;
  const key = M.id + ':' + M.res.hmap.rev;
  if (H.surfKey !== key) {
    try {
      const r = await fetch('/measure/surface.json?k=' + encodeURIComponent(K) + '&id=' + M.id, {cache: 'no-store'});
      if (!r.ok) return;
      H.surf = await r.json(); H.surfKey = key;
    } catch (e) { return; }
  }
  hdraw();
}
function hdraw() {
  const S = H.surf, c = $('hcanvas');
  if (!S || c.hidden) return;
  const [g, W, Hh] = fitCanvas(c, Math.min(560, Math.max(320, Math.round((c.clientWidth || 900) * 0.6))));
  g.fillStyle = '#fff'; g.fillRect(0, 0, W, Hh);
  const cy = Math.cos(H.yaw), sy = Math.sin(H.yaw), ce = Math.cos(H.el), se = Math.sin(H.el);
  const sc = 0.92 * Math.min(W, Hh * 1.5) / (Math.hypot(S.nx, S.ny) * S.step_mm);
  const pts = [];
  for (let iy = 0; iy < S.ny; iy++) for (let ix = 0; ix < S.nx; ix++) {
    const hv = S.h[iy * S.nx + ix];
    if (hv === null) continue;
    const x = (ix - S.nx / 2) * S.step_mm, y = (iy - S.ny / 2) * S.step_mm, z = Math.max(hv, -1) * H.ex;
    const xr = x * cy - y * sy, yr = x * sy + y * cy;
    pts.push([yr * ce + z * se, W / 2 + xr * sc, Hh / 2 + (yr * se - z * ce) * sc, hv]);
  }
  pts.sort((a, b) => a[0] - b[0]);                       // 먼 것부터 그려 가까운 것이 덮는다
  const ps = Math.max(2, Math.ceil(S.step_mm * sc) + 1);
  for (const p of pts) {
    const col = S.lut[Math.min(31, Math.max(0, Math.floor(p[3] / S.hmax * 31.999)))];
    g.fillStyle = 'rgb(' + col[0] + ',' + col[1] + ',' + col[2] + ')';
    g.fillRect(p[1] - ps / 2, p[2] - ps / 2, ps, ps);
  }
  g.fillStyle = '#4A515A'; g.font = '12px sans-serif';
  g.fillText('끌어서 돌리기 · 높이 ' + H.ex + '배 과장 · 색 눈금 0~' + S.hmax + ' mm', 10, Hh - 10);
}
$('hmake').onclick = async () => {
  if (M.busy || !M.id) return;
  M.busy = true; $('hnote').textContent = '높이 지도를 만드는 중…';
  try { mshow(await mpost('/measure/heightmap', {id: M.id})); $('hnote').textContent = '지도에서 두 점을 누르면 단면이 나옵니다'; }
  catch (e) { $('hnote').textContent = '⚠ ' + e.message; }
  M.busy = false;
};
$('himg').onclick = async (ev) => {
  if (M.busy || !M.id || !M.res || !M.res.hmap) return;
  const r = $('himg').getBoundingClientRect();
  const x = (ev.clientX - r.left) / r.width, y = (ev.clientY - r.top) / r.height;
  if (x < 0 || x > 1 || y < 0 || y > 1) return;
  if (!H.p0) {
    H.p0 = {x: x, y: y};
    const pin = $('hpin'); pin.style.left = (x * 100) + '%'; pin.style.top = (y * 100) + '%'; pin.hidden = false;
    $('hnote').textContent = '끝점을 누르세요';
    return;
  }
  M.busy = true;
  const p0 = H.p0;
  try {
    const res = await mpost('/measure/profile', {id: M.id, x0: p0.x, y0: p0.y, x1: x, y1: y, hrev: M.res.hmap.rev});
    mshow(res); $('hnote').textContent = '선을 더 그을 수 있습니다 (최대 8개)';
  } catch (e) {
    if (e.data && e.data.result) mshow(e.data.result); else { H.p0 = null; $('hpin').hidden = true; }
    $('hnote').textContent = '⚠ ' + e.message;
  }
  M.busy = false;
};
$('hclear').onclick = async () => {
  if (M.busy || !M.id) return;
  M.busy = true;
  try { mshow(await mpost('/measure/profile_clear', {id: M.id})); $('hnote').textContent = ''; } catch (e) { $('hnote').textContent = '⚠ ' + e.message; }
  M.busy = false;
};
$('h3d').onclick = () => {
  const c = $('hcanvas');
  c.hidden = !c.hidden; $('hexl').hidden = c.hidden;
  $('h3d').textContent = c.hidden ? '3D 로 보기' : '3D 닫기';
  if (!c.hidden) hload3d();
};
$('hex').oninput = (ev) => { H.ex = Number(ev.target.value); hdraw(); };
(function () {
  const c = $('hcanvas');
  c.addEventListener('pointerdown', (ev) => { H.drag = {x: ev.clientX, y: ev.clientY}; c.setPointerCapture(ev.pointerId); c.style.cursor = 'grabbing'; });
  c.addEventListener('pointermove', (ev) => {
    if (!H.drag) return;
    H.yaw += (ev.clientX - H.drag.x) * 0.01;
    H.el = Math.min(1.5708, Math.max(0.15, H.el + (ev.clientY - H.drag.y) * 0.01));
    H.drag = {x: ev.clientX, y: ev.clientY};
    hdraw();
  });
  const end = () => { H.drag = null; c.style.cursor = 'grab'; };
  c.addEventListener('pointerup', end); c.addEventListener('pointercancel', end);
})();
window.addEventListener('resize', () => { if (M.res) { hchart(M.res.profiles || []); hdraw(); } });
</script></body></html>"""


UI_VERSION = __import__("hashlib").sha1(PAGE_HTML.encode("utf-8")).hexdigest()[:8]    # 서버를 고쳐 띄우면 열린 페이지가 안다


# ─────────────────────────── 실행 ───────────────────────────

def serve(port=PORT, host="0.0.0.0", device=None, device2=None):
    key = load_key()
    conf = load_settings()
    svc = CameraService(device=device, rotate180=conf["rotate180"])
    svc2 = CameraService(opener=open_plain, device=device2, rotate180=conf["rotate180_2"], snap_suffix=CAM2_SUFFIX)
    if device2:                                     # 직접 고른 장치: 그 파일이 있으면 '꽂혀 있다'
        def find2():
            return [(device2, os.path.basename(device2))] if os.path.exists(device2) else []
    else:
        find2 = list_other_cameras
    measure = Measure(svc)

    def cam_name(n):                                # 기록에 남길 카메라 이름
        found = list_candidates() if n == 1 else find2()
        return found[0][1] if found else ""

    recorder = CR.Recorder({1: svc, 2: svc2}, depth=measure.capture_scene, name_of=cam_name,
                           enabled=lambda: load_settings()["auto_capture"])
    httpd, lan_url = make_server(svc, key, host, port, measure=measure, settings_path=SETTINGS_FILE,
                                 svc2=svc2, find2=find2, recorder=recorder)
    print(f"관제 카메라 웹: {lan_url}  (이 PC: http://localhost:{port}/?k={key})", flush=True)
    left = recorder.recover()                       # 찍는 도중에 꺼졌던 기록이 있으면 뒤에서 마무리한다
    if left:
        print(f"찍다 만 기록 {left}개를 마무리합니다", flush=True)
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
    subprocess.Popen(["xdg-open", f"http://localhost:{port}/?k={key}"],
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--serve", action="store_true", help="서버를 앞에서 돌린다")
    ap.add_argument("--open", action="store_true", help="서버가 없으면 뒤에서 띄우고 브라우저를 연다")
    ap.add_argument("--url", action="store_true", help="노트북·휴대폰용 주소를 출력")
    ap.add_argument("--port", type=int, default=PORT)
    ap.add_argument("--device", default=None, help="카메라 장치 경로 (기본: Orbbec 컬러를 자동으로 찾음)")
    ap.add_argument("--device2", default=None,
                    help="둘째 카메라 장치 경로 (기본: Orbbec·노트북 내장이 아닌 USB 카메라를 자동으로 찾음)")
    a = ap.parse_args(argv)
    if a.url:
        print(f"http://{lan_ip()}:{a.port}/?k={load_key()}")
        return 0
    if a.serve:
        serve(a.port, device=a.device, device2=a.device2)
        return 0
    open_ui(a.port)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
