#!/usr/bin/env python3
"""관제 카메라 웹 시험: 가짜 카메라로 진짜 서버를 띄워 HTTP 로 친다 (카메라·로봇 불필요).

  1. 카메라 찾기: 이름에 Orbbec 이 있고 index 0 인 장치만
  2. 보는 사람이 없으면 카메라를 안 연다. 보면 열고, 나가면 놓는다
  3. 카메라를 못 열면 까닭을 상태로 보여 주고 다시 시도해서 붙는다. 영상이 끊겨도 다시 붙는다
  4. 열쇠 없으면 401, 있으면 화면
  5. 실시간 영상: 경계와 JPEG 가 번갈아 오고, 보는 기기 수가 맞다
  6. 한 장 받기·사진 저장 (같은 초에 두 번 눌러도 안 덮는다), 카메라가 없으면 503
"""
import json
import os
import shutil
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from my_robot_operator_tools import camera_web as CW  # noqa: E402

OK = FAIL = 0
KEY = "testk7"


def check(name, cond, extra=""):
    global OK, FAIL
    if cond:
        OK += 1
        print(f"  ok   {name}")
    else:
        FAIL += 1
        print(f"  FAIL {name} {extra}")


class FakeCap:
    def __init__(self, world):
        self.world, self.released = world, False

    def read(self):
        time.sleep(0.01)
        if self.world.break_once:
            self.world.break_once = False
            return False, None
        self.world.reads += 1
        f = np.zeros((120, 160, 3), np.uint8)
        f[:, :, 1] = self.world.reads % 255
        return True, f

    def release(self):
        self.released = True
        self.world.releases += 1


class World:
    """가짜 카메라 세상: available 을 끄면 못 연다."""

    def __init__(self):
        self.available, self.opens, self.releases, self.reads = True, 0, 0, 0
        self.break_once, self.caps = False, []

    def opener(self, device=None):
        if not self.available:
            return None, "카메라가 안 보입니다 (USB 연결 확인)"
        self.opens += 1
        cap = FakeCap(self)
        self.caps.append(cap)
        return cap, device or "/dev/fake0"


def wait(cond, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.02)
    return False


def get(url, key=KEY, method="GET"):
    req = urllib.request.Request(url + ("&" if "?" in url else "?") + "k=" + key, method=method,
                                 data=b"" if method == "POST" else None)
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, r.read(), r.headers.get("Content-Type", "")
    except urllib.error.HTTPError as e:
        return e.code, e.read(), e.headers.get("Content-Type", "")


def main():
    tmp = tempfile.mkdtemp(prefix="camweb_")
    try:
        print("1. 카메라 찾기")
        root = os.path.join(tmp, "sys")
        for n, name, idx in [(0, "Integrated Camera", 0), (2, "Orbbec(R) Gemini(TM): Orbbec Ge", 0),
                             (3, "Orbbec(R) Gemini(TM): Orbbec Ge", 1), (10, "Orbbec(R) Gemini(TM): Orbbec Ge", 0)]:
            d = os.path.join(root, f"video{n}")
            os.makedirs(d)
            open(os.path.join(d, "name"), "w").write(name + "\n")
            open(os.path.join(d, "index"), "w").write(f"{idx}\n")
        os.makedirs(os.path.join(root, "video99"))            # 파일이 없는 장치는 건너뛴다
        c = CW.list_candidates(root)
        check("Orbbec index 0 만, 번호 순서", [p for p, _ in c] == ["/dev/video2", "/dev/video10"], str(c))

        print("1b. 컬러 장치 고르기")
        import cv2
        sizes = {"/dev/depth": (1280, 800), "/dev/ir": (640, 400), "/dev/color": (1280, 720),
                 "/dev/vga": (640, 480)}
        log = []

        class Node:
            def __init__(self, path, dead=()):
                self.path, self.ok, self.props = path, path in sizes and path not in dead, {}
                log.append(("open", path))

            def isOpened(self):
                return self.ok

            def set(self, prop, val):
                self.props[prop] = val
                return True

            def get(self, prop):
                w, h = sizes[self.path]
                return {cv2.CAP_PROP_FRAME_WIDTH: w, cv2.CAP_PROP_FRAME_HEIGHT: h}.get(prop, 0)

            def read(self):
                return (self.ok and self.path not in noread), None

            def release(self):
                log.append(("release", self.path))

        noread = set()
        pick = lambda cands, **kw: CW.open_capture(candidates=cands, make_cap=Node, **kw)  # noqa: E731
        cap, path = pick(["/dev/depth", "/dev/ir", "/dev/color"])
        check("1280x800 깊이를 컬러로 안 잡는다", cap is not None and path == "/dev/color", str(path))
        check("컬러에 1280x720 MJPG 를 요청", cap.props.get(cv2.CAP_PROP_FRAME_HEIGHT) == 720
              and cap.props.get(cv2.CAP_PROP_FOURCC) == cv2.VideoWriter_fourcc(*"MJPG"))
        check("안 쓰는 장치는 놓는다", ("release", "/dev/depth") in log and ("release", "/dev/ir") in log)
        cap, path = pick(["/dev/depth", "/dev/vga", "/dev/ir"])
        check("딱 맞는 게 없으면 16:10 아닌 것", path == "/dev/vga", str(path))
        cap, path = pick(["/dev/ir", "/dev/depth"])
        check("그것도 없으면 열리는 것", path == "/dev/ir", str(path))
        noread = {"/dev/color"}
        cap, path = pick(["/dev/color"])
        check("열리는데 영상이 안 오면 '다른 프로그램'", cap is None and "다른 프로그램" in path, str(path))
        noread = set()
        cap, path = pick(["/dev/gone"])
        check("안 열리면 '다른 프로그램'", cap is None and "다른 프로그램" in path, str(path))
        cap, path = CW.open_capture(candidates=[], make_cap=Node, on_usb=lambda: True)
        check("장치는 없는데 USB 에 있으면 '다른 프로그램'", cap is None and "OrbbecViewer" in path, str(path))
        cap, path = CW.open_capture(candidates=[], make_cap=Node, on_usb=lambda: False)
        check("USB 에도 없으면 '안 보입니다'", cap is None and "안 보입니다" in path, str(path))
        cap, path = CW.open_capture(device="/dev/depth", make_cap=Node)
        check("직접 고른 장치는 크기를 안 따진다", cap is not None and path == "/dev/depth", str(path))
        usb = os.path.join(tmp, "usb")
        for name, vid in [("1-3", "174f"), ("2-2", "2BC5")]:
            os.makedirs(os.path.join(usb, name))
            open(os.path.join(usb, name, "idVendor"), "w").write(vid + "\n")
        check("USB 제조사 번호로 찾는다", CW.orbbec_on_usb(usb) is True)
        os.remove(os.path.join(usb, "2-2", "idVendor"))
        check("없으면 없다", CW.orbbec_on_usb(usb) is False)

        print("2. 볼 때만 연다")
        w = World()
        svc = CW.CameraService(opener=w.opener, fps=50, idle_release_s=0.4, retry_s=0.1,
                               snap_dir=os.path.join(tmp, "snaps"))
        time.sleep(0.3)
        check("아무도 안 보면 안 연다", w.opens == 0 and svc.status()["state"] == "꺼짐", str(svc.status()))
        jpeg, seq = svc.wait_frame(-1)
        check("보면 열린다", jpeg is not None and jpeg[:2] == b"\xff\xd8" and w.opens == 1)
        st = svc.status()
        check("상태: 켜짐·크기", st["live"] and st["state"] == "켜짐" and (st["width"], st["height"]) == (160, 120), str(st))
        j2, seq2 = svc.wait_frame(seq)
        check("다음 화면은 새 번호", j2 is not None and seq2 != seq)
        check("안 보면 놓는다", wait(lambda: w.releases == 1) and wait(lambda: svc.status()["state"] == "꺼짐"),
              str(svc.status()))
        check("놓은 뒤 옛 화면을 안 준다", svc.status()["live"] is False and svc.jpeg is None
              and svc.status()["age_s"] is None, str(svc.status()))

        print("3. 못 열면 까닭을 보이고 다시 붙는다")
        w.available = False
        jpeg, _ = svc.wait_frame(-1, timeout=0.3)
        check("못 열면 화면 없음 + 까닭", jpeg is None and "안 보입니다" in svc.status()["state"], str(svc.status()))
        w.available = True
        svc.add_viewer(1)
        check("다시 꽂으면 붙는다", wait(lambda: svc.status()["live"]), str(svc.status()))
        opens = w.opens
        w.break_once = True
        check("영상이 끊기면 다시 연다", wait(lambda: w.opens == opens + 1) and wait(lambda: svc.status()["live"]),
              f"opens {w.opens}")
        svc.add_viewer(-1)
        wait(lambda: svc.status()["state"] == "꺼짐")

        print("4. 열쇠")
        httpd, lan_url = CW.make_server(svc, KEY, host="127.0.0.1", port=0)
        port = httpd.server_address[1]
        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        base = f"http://127.0.0.1:{port}"
        code, body, _ = get(base + "/", key="wrong1")
        check("열쇠 틀리면 401", code == 401 and "열쇠가 필요" in body.decode())
        for path in ("/stream.mjpg", "/snapshot.jpg", "/status"):
            check(f"{path} 도 401", get(base + path, key="")[0] == 401)
        check("POST /save 도 401", get(base + "/save", key="x", method="POST")[0] == 401)
        code, body, ctype = get(base + "/")
        check("열쇠 맞으면 화면", code == 200 and "관제 카메라" in body.decode() and "text/html" in ctype)
        check("없는 주소 404", get(base + "/nope")[0] == 404)
        code, body, _ = get(base + "/status")
        check("상태만 봐서는 카메라를 안 켠다", code == 200 and json.loads(body)["state"] == "꺼짐"
              and not wait(lambda: svc.status()["live"], 0.5), body.decode())

        print("5. 실시간 영상")
        opens = w.opens
        r = urllib.request.urlopen(f"{base}/stream.mjpg?k={KEY}", timeout=5)
        check("multipart 머리말", "multipart/x-mixed-replace" in r.headers.get("Content-Type", ""))
        buf = b""
        while buf.count(b"--frame") < 4 and len(buf) < 400000:
            buf += r.read(2048)
        parts = buf.split(b"--frame\r\n")[1:4]
        good = all(b"Content-Type: image/jpeg" in p and p.split(b"\r\n\r\n", 1)[1][:2] == b"\xff\xd8" for p in parts)
        check("경계마다 JPEG", len(parts) == 3 and good)
        n = int(parts[0].split(b"Content-Length: ")[1].split(b"\r\n")[0])
        check("길이 머리말이 실제 JPEG 와 같다", parts[0].split(b"\r\n\r\n", 1)[1][:n][-2:] == b"\xff\xd9")
        check("보는 기기 1, 카메라 한 번 열림", json.loads(get(base + "/status")[1])["viewers"] == 1
              and w.opens == opens + 1)
        r2 = urllib.request.urlopen(f"{base}/stream.mjpg?k={KEY}", timeout=5)
        r2.read(1024)
        check("둘이 봐도 카메라는 하나", wait(lambda: svc.status()["viewers"] == 2) and w.opens == opens + 1)

        print("6. 한 장·저장")
        code, body, ctype = get(base + "/snapshot.jpg")
        check("한 장 받기", code == 200 and ctype == "image/jpeg" and body[:2] == b"\xff\xd8")
        s1 = json.loads(get(base + "/save", method="POST")[1])
        s2 = json.loads(get(base + "/save", method="POST")[1])
        s3 = json.loads(get(base + "/save", method="POST")[1])
        paths = [s.get("saved") for s in (s1, s2, s3)]
        check("저장된 파일이 있다", all(p and os.path.isfile(p) and open(p, "rb").read(2) == b"\xff\xd8" for p in paths),
              str(paths))
        check("같은 초에 눌러도 따로 저장", len(set(paths)) == 3, str(paths))
        check("저장 폴더는 정한 곳", all(os.path.dirname(p) == os.path.join(tmp, "snaps") for p in paths))

        r.close()
        r2.close()
        check("나가면 보는 기기 0", wait(lambda: svc.status()["viewers"] == 0, 5), str(svc.status()))
        check("그리고 카메라를 놓는다", wait(lambda: svc.status()["state"] == "꺼짐", 5), str(svc.status()))
        w.available = False
        t0 = time.monotonic()
        code, body, _ = get(base + "/snapshot.jpg")
        check("카메라 없으면 한 장 503 + 까닭", code == 503 and "안 보입니다" in json.loads(body)["error"], body.decode())
        check("까닭을 오래 안 기다리고 준다", time.monotonic() - t0 < 1.5, f"{time.monotonic() - t0:.1f}s")
        code, body, _ = get(base + "/save", method="POST")
        check("카메라 없으면 저장 503", code == 503 and "안 보입니다" in json.loads(body)["error"], body.decode())

        httpd.shutdown()
        svc.close()
        check("닫으면 스레드가 끝난다", not svc.thread.is_alive())
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print(f"\n{OK} 통과, {FAIL} 실패")
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
