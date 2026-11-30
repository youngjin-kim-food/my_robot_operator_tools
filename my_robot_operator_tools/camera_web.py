#!/usr/bin/env python3
"""관제 카메라, 웹 버전 (2026-11-30).

로봇 PC 에 USB 로 꽂은 카메라(Orbbec Gemini 2 의 컬러 영상)를 같은 공유기의 노트북·휴대폰
브라우저로 실시간으로 본다. 웹 체크리스트와 같은 열쇠를 쓴다.
    http://<로봇PC IP>:8766/?k=<열쇠>

  - 보는 사람이 있을 때만 카메라를 연다. 마지막 사람이 나가고 10초 뒤에 놓는다
    (그래야 OrbbecViewer 같은 다른 프로그램이 카메라를 쓸 수 있고, 평소에 PC 부하가 없다).
  - 카메라가 없거나 다른 프로그램이 잡고 있으면 화면에 그 사정을 글로 보여 주고 2초마다 다시 시도한다.
  - [사진 저장] 은 지금 화면 한 장을 ~/experiment_records/camera_snapshots/ 에 남긴다.

사용법:
    python3 camera_web.py --open     # 서버가 없으면 뒤에서 띄우고 브라우저를 연다
    python3 camera_web.py --serve    # 앞에서 서버만
    python3 camera_web.py --url      # 노트북·휴대폰용 주소 출력
    python3 camera_web.py --serve --device /dev/video6   # 카메라를 직접 고를 때

⚠️ 로봇을 움직이는 명령은 없다. 영상 보기·사진 저장만.
⚠️ 깊이 영상은 안 쓴다 (Orbbec SDK 필요). 컬러 영상은 일반 웹캠(UVC)처럼 열린다.
"""
import argparse
import glob
import json
import os
import secrets
import subprocess
import sys
import threading
import time
import urllib.parse
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from my_robot_operator_tools.sweep_web import load_key, lan_ip, port_open  # noqa: E402

PORT = 8766
HOME = os.path.expanduser("~")
LOG_FILE = os.path.join(HOME, ".cache", "my_robot_operator_tools", "camera_web.log")
SNAP_DIR = os.path.join(HOME, "experiment_records", "camera_snapshots")
WIDTH, HEIGHT = 1280, 720
STREAM_FPS = 10             # 브라우저로 보내는 속도 (로봇 제어와 같은 PC 라 낮게)
JPEG_QUALITY = 70
IDLE_RELEASE_S = 10.0       # 보는 사람이 없으면 이만큼 뒤에 카메라를 놓는다
RETRY_S = 2.0
STALE_S = 3.0               # 이보다 오래된 화면은 '끊김' 으로 본다
NAME_HINTS = ("orbbec", "gemini")
ORBBEC_VENDOR = "2bc5"      # USB 제조사 번호
BUSY_MSG = "카메라를 다른 프로그램이 쓰고 있습니다 (OrbbecViewer 를 닫으세요)"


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


def _v4l2_capture(path):
    import cv2
    return cv2.VideoCapture(path, cv2.CAP_V4L2)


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
    """보는 사람이 있을 때만 카메라를 열어 최신 JPEG 한 장을 들고 있는다."""

    def __init__(self, opener=open_capture, device=None, fps=STREAM_FPS,
                 idle_release_s=IDLE_RELEASE_S, retry_s=RETRY_S, snap_dir=SNAP_DIR):
        self.opener, self.device = opener, device
        self.period = 1.0 / fps
        self.idle_release_s, self.retry_s, self.snap_dir = idle_release_s, retry_s, snap_dir
        self.cond = threading.Condition()
        self.jpeg, self.seq, self.frame_t = None, 0, 0.0
        self.viewers, self.last_want = 0, 0.0
        self.state, self.source, self.size = "꺼짐", "", (0, 0)
        self.fails = 0              # 카메라를 못 열었거나 영상이 끊긴 횟수 (기다리는 쪽이 까닭을 바로 안다)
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
                    "age_s": None if age is None else round(age, 2)}

    def save_snapshot(self):
        jpeg, why = self.latest()
        if jpeg is None:
            raise RuntimeError(why)
        os.makedirs(self.snap_dir, exist_ok=True)
        path = os.path.join(self.snap_dir, datetime.now().strftime("%Y%m%d_%H%M%S") + ".jpg")
        n = 1
        while os.path.exists(path):
            n += 1
            path = path[:-4].split("_n")[0] + f"_n{n}.jpg"
        with open(path, "wb") as f:
            f.write(jpeg)
        return path

    def close(self):
        with self.cond:
            self.stop_flag = True
            self.cond.notify_all()
        self.thread.join(timeout=3)

    # 카메라 쪽
    def _live(self):
        return self.jpeg is not None and time.monotonic() - self.frame_t < STALE_S

    def _wanted(self):
        return self.viewers > 0 or time.monotonic() - self.last_want < self.idle_release_s

    def _failed(self, why):
        """못 열었거나 끊겼다: 까닭을 남기고, 다시 해 보기 전에 잠깐 쉰다."""
        with self.cond:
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
                wanted = self._wanted()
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
                    self.jpeg, self.source = None, ""
                continue
            if cap is None:
                cap, info = self.opener(self.device)
                if cap is None:
                    self._failed(info)
                    continue
                with self.cond:
                    self.source, self.state = info, "켜짐"
            t0 = time.monotonic()
            ok, frame = cap.read()
            if not ok or frame is None:
                cap.release()
                cap = None
                self._failed("영상이 끊겼습니다 (다시 연결 중)")
                continue
            h, w = frame.shape[:2]
            stamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S")
            cv2.putText(frame, stamp, (12, h - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(frame, stamp, (12, h - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1, cv2.LINE_AA)
            ok, buf = cv2.imencode(".jpg", frame, enc)
            if ok:
                with self.cond:
                    self.jpeg, self.seq, self.frame_t = buf.tobytes(), self.seq + 1, time.monotonic()
                    self.size, self.state = (w, h), "켜짐"
                    self.cond.notify_all()
            rest = self.period - (time.monotonic() - t0)
            if rest > 0:
                time.sleep(rest)
        if cap is not None:
            cap.release()


# ─────────────────────────── HTTP ───────────────────────────

BOUNDARY = "frame"


def make_handler(svc, key, lan_url):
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

        def _stream(self):
            self.send_response(200)
            self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            self.close_connection = True
            svc.add_viewer(1)
            seq = -1
            try:
                while True:
                    jpeg, seq = svc.wait_frame(seq)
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
                svc.add_viewer(-1)

        def do_GET(self):
            path, q = self._q()
            if not self._authed(q):
                return self._send(401, LOCKED_HTML, "text/html; charset=utf-8")
            if path == "/":
                return self._send(200, PAGE_HTML.replace("__LAN_URL__", lan_url), "text/html; charset=utf-8")
            if path == "/stream.mjpg":
                return self._stream()
            if path == "/status":                    # 상태만 본다 (카메라를 켜 두는 건 영상 연결이다)
                return self._send(200, svc.status())
            if path == "/snapshot.jpg":
                jpeg, why = svc.latest()
                if jpeg is None:
                    return self._send(503, {"error": why})
                return self._send(200, jpeg, "image/jpeg")
            return self._send(404, {"error": "없는 주소"})

        def do_POST(self):
            path, q = self._q()
            if not self._authed(q):
                return self._send(401, {"error": "열쇠가 틀립니다"})
            n = int(self.headers.get("Content-Length") or 0)
            if n:
                self.rfile.read(min(n, 4096))
            if path == "/save":
                try:
                    return self._send(200, {"saved": svc.save_snapshot()})
                except (RuntimeError, OSError) as exc:
                    return self._send(503, {"error": str(exc)})
            return self._send(404, {"error": "없는 주소"})
    return H


def make_server(svc, key, host="0.0.0.0", port=PORT):
    lan_url = f"http://{lan_ip()}:{port}/?k={key}"
    httpd = ThreadingHTTPServer((host, port), make_handler(svc, key, lan_url))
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
  body { margin:0; background:#fff; color:var(--ink);
         font-family: Pretendard, "Pretendard Variable", "Noto Sans KR", system-ui, sans-serif; }
  .bar { height:6px; background:linear-gradient(90deg, var(--lav200), #fff); }
  main { max-width:1100px; margin:0 auto; padding:16px; }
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
  button:disabled { opacity:.5; cursor:default; }
  .note { font-size:13px; color:var(--gray700); margin-top:10px; word-break:break-all; }
  #saved { font-size:14px; color:var(--gray700); }
  :fullscreen .view, .view:fullscreen { border-radius:0; aspect-ratio:auto; }
</style></head>
<body><div class="bar"></div><main>
<h1>관제 카메라</h1>
<div class="card">
  <div class="view" id="view">
    <img id="cam" alt="카메라 화면">
    <div class="msg" id="msg">카메라를 켜는 중…</div>
  </div>
  <div class="row">
    <span class="pill"><span class="dot" id="dot"></span><span id="state">확인 중</span></span>
    <span class="pill" id="info" hidden></span>
    <button id="save">사진 저장</button>
    <button class="sub" id="full">전체 화면</button>
    <span id="saved"></span>
  </div>
  <div class="note">다른 기기에서 볼 주소: __LAN_URL__<br>
  이 화면을 닫으면 10초 뒤 카메라가 꺼집니다. 로봇을 움직이는 기능은 없습니다.</div>
</div>
</main>
<script>
const K = new URLSearchParams(location.search).get('k') || '';
const cam = document.getElementById('cam'), msg = document.getElementById('msg');
const dot = document.getElementById('dot'), state = document.getElementById('state');
const info = document.getElementById('info'), saved = document.getElementById('saved');
function start() { cam.src = '/stream.mjpg?k=' + encodeURIComponent(K) + '&t=' + Date.now(); }
cam.onerror = () => setTimeout(start, 2000);
async function poll() {
  if (document.hidden) return;
  try {
    const r = await fetch('/status?k=' + encodeURIComponent(K), {cache:'no-store'});
    const s = await r.json();
    const starting = s.state === '꺼짐' || s.state.startsWith('카메라를 켜는 중');
    dot.className = 'dot ' + (s.live ? 'on' : (starting ? '' : 'bad'));
    state.textContent = s.live ? '켜짐' : (starting ? '켜는 중' : s.state);
    msg.hidden = s.live; if (!s.live) msg.textContent = starting ? '카메라를 켜는 중…' : s.state;
    info.hidden = !s.live;
    if (s.live) info.textContent = s.width + '×' + s.height + ' · 보는 기기 ' + s.viewers;
  } catch (e) {
    dot.className = 'dot bad'; state.textContent = '서버 연결 끊김';
    msg.hidden = false; msg.textContent = '로봇 PC 의 카메라 서버에 연결할 수 없습니다';
  }
}
document.getElementById('save').onclick = async (ev) => {
  ev.target.disabled = true; saved.textContent = '저장 중…';
  try {
    const r = await fetch('/save?k=' + encodeURIComponent(K), {method:'POST'});
    const j = await r.json();
    saved.textContent = r.ok ? '저장: ' + j.saved : '저장 실패: ' + j.error;
  } catch (e) { saved.textContent = '저장 실패: 서버 연결 끊김'; }
  ev.target.disabled = false;
};
document.getElementById('full').onclick = () => {
  const v = document.getElementById('view');
  if (document.fullscreenElement) document.exitFullscreen(); else if (v.requestFullscreen) v.requestFullscreen();
};
document.addEventListener('visibilitychange', () => {
  if (document.hidden) cam.src = ''; else { start(); poll(); }
});
start(); poll(); setInterval(poll, 2000);
</script></body></html>"""


# ─────────────────────────── 실행 ───────────────────────────

def serve(port=PORT, host="0.0.0.0", device=None):
    key = load_key()
    svc = CameraService(device=device)
    httpd, lan_url = make_server(svc, key, host, port)
    print(f"관제 카메라 웹: {lan_url}  (이 PC: http://localhost:{port}/?k={key})", flush=True)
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
    a = ap.parse_args(argv)
    if a.url:
        print(f"http://{lan_ip()}:{a.port}/?k={load_key()}")
        return 0
    if a.serve:
        serve(a.port, device=a.device)
        return 0
    open_ui(a.port)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
