#!/usr/bin/env python3
"""관제 카메라 웹 시험: 가짜 카메라로 진짜 서버를 띄워 HTTP 로 친다 (카메라·로봇 불필요).

  1. 카메라 찾기: 이름에 Orbbec 이 있고 index 0 인 장치만
  2. 보는 사람이 없으면 카메라를 안 연다. 보면 열고, 나가면 놓는다
  3. 카메라를 못 열면 까닭을 상태로 보여 주고 다시 시도해서 붙는다. 영상이 끊겨도 다시 붙는다
  4. 열쇠 없으면 401, 있으면 화면
  5. 실시간 영상: 경계와 JPEG 가 번갈아 오고, 보는 기기 수가 맞다
  6. 한 장 받기·사진 저장 (같은 초에 두 번 눌러도 안 덮는다), 카메라가 없으면 503
  7. 판 기울기 재기: 찍는 동안 실시간 카메라를 놓았다가 다시 연다, 판·기준면을 누르면 기울기·높이·내리막,
     장면 번호가 다르면 거부, 동시에 재면 409, 찍기 실패는 까닭과 함께 422 (카메라는 다시 열린다),
     기록 저장 (깊이 원본·사진·겹친 그림·결과, 같은 이름이면 따로)
  8. 화면 180° 돌리기: 실시간이 돌아가고 시각 글자는 바로 선다, 설정 파일에 남고 다시 켜면 읽는다,
     재기 사진도 돌아가고 돌린 사진에서 누른 자리가 같은 면을 찾는다 (내리막 화살표도 반대로),
     사진이 바뀐 뒤의 옛 누름은 409 + 새 결과
  9. 높이 지도: 판을 누른 뒤에만 만든다, 그림·부피·잡음, 두 점을 누르면 단면 (압출선 높이·폭), 지도가 바뀐 뒤의 옛
     누름은 409, 색 눈금을 누르면 거부, 선은 8개까지, 3D 보기 자료, 판을 다시 누르면 지도가 사라진다,
     화면을 돌리면 지도도 돌고 선은 지워진다, 기록 저장에 격자·그림·점구름이 들어간다
 10. 둘째 카메라: Orbbec·노트북 내장·가상 카메라가 아닌 USB 카메라만 찾는다, 영상이 오는 첫 장치를 연다,
     꽂으면 상태에 보이고(상태만 봐서는 안 켠다) 뽑으면 사라진다, 영상·한 장·사진 저장(_cam2)·돌리기가 카메라마다
     따로이고 설정 파일에 둘 다 남는다, 깊이를 찍는 동안에도 둘째는 안 멈춘다, 페이지가 찾는 요소가 다 있다
"""
import json
import os
import re
import shutil
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from my_robot_operator_tools import camera_web as CW  # noqa: E402
from my_robot_operator_tools import camera_depth as CD  # noqa: E402
from my_robot_operator_tools import test_camera_depth as TD  # noqa: E402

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
        f[:30, :40, 2] = 255                                # 왼쪽 위 빨간 표시 (화면 돌리기 시험용)
        return True, f

    def release(self):
        self.released = True
        self.world.releases += 1


class World:
    """가짜 카메라 세상: available 을 끄면 못 연다."""

    def __init__(self, why="카메라가 안 보입니다 (USB 연결 확인)"):
        self.available, self.opens, self.releases, self.reads = True, 0, 0, 0
        self.break_once, self.caps, self.why = False, [], why

    def opener(self, device=None):
        if not self.available:
            return None, self.why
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


def post(url, body=None, key=KEY):
    """JSON 을 보내고 (상태, 받은 JSON)"""
    req = urllib.request.Request(url + "?k=" + key, method="POST", data=json.dumps(body or {}).encode("utf-8"),
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=20) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b"{}")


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

        print("7. 판 기울기 재기")
        w.available = True
        scene, truth = TD.make_scene(20, height=60.0)
        seen = {}

        def fake_capture():
            seen["cam_state"] = svc.status()["state"]
            seen["releases"], seen["opens"] = w.releases, w.opens
            time.sleep(seen.get("slow", 0))
            if seen.get("fail"):
                raise CD.DepthError("카메라를 못 열었습니다 (시험)")
            seen["n"] = seen.get("n", 0) + 1
            return scene

        mdir = os.path.join(tmp, "measure")
        meas = CW.Measure(svc, capturer=fake_capture, save_root=mdir)
        httpd, _ = CW.make_server(svc, KEY, host="127.0.0.1", port=0, measure=meas)
        base = f"http://127.0.0.1:{httpd.server_address[1]}"
        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        check("열쇠 없으면 401", post(base + "/measure/capture", key="nope")[0] == 401)
        code, body = post(base + "/measure/tap", {"id": "x", "role": "plate", "x": 0.5, "y": 0.5})
        check("찍기 전에 누르면 422", code == 422 and "찍은 장면이 없습니다" in body["error"], str(body))
        live = urllib.request.urlopen(f"{base}/stream.mjpg?k={KEY}", timeout=5)      # 누가 실시간으로 보는 중
        live.read(2048)
        check("실시간이 켜져 있다", wait(lambda: svc.status()["live"]))
        opens, releases = w.opens, w.releases
        code, res = post(base + "/measure/capture")
        mid = res.get("id")
        check("찍기 200 + 장면 번호", code == 200 and mid and res["width"] == 1280 and res["height"] == 720
              and res["plate"] is None and res["tilt_deg"] is None, str(res)[:200])
        check("찍는 동안 실시간 카메라는 놓여 있었다", seen["cam_state"] == CW.MEASURE_MSG and seen["releases"] == releases + 1
              and seen["opens"] == opens, str(seen))
        check("찍고 나면 실시간이 다시 켜진다", wait(lambda: svc.status()["live"]) and w.opens == opens + 1, str(svc.status()))
        code, body, ctype = get(base + f"/measure/image.jpg?id={mid}")
        check("찍은 사진", code == 200 and ctype == "image/jpeg" and body[:2] == b"\xff\xd8")
        check("번호가 다르면 사진 404", get(base + "/measure/image.jpg?id=zzzz")[0] == 404)
        u, v = TD.tap(scene, truth["c_p"])
        code, res = post(base + "/measure/tap", {"id": mid, "role": "plate", "x": u / 1279, "y": v / 719})
        check("판만 누르면 수평 대비(가속도계) 기울기 + 화살표", code == 200 and res["tilt_deg"] is None
              and abs(res["plate"]["tilt_from_level_deg"] - 20) < 0.5 and res["plate"]["disc"] is True
              and res["downhill_basis"] == "level" and res["downhill_screen"] in CW.ARROWS, str(res)[:300])
        u2, v2 = TD.tap(scene, truth["c_t"] - 120 * truth["e1"] + 60 * truth["e2"])
        code, res = post(base + "/measure/tap", {"id": mid, "role": "ref", "x": u2 / 1279, "y": v2 / 719})
        check(f"기준면까지 누르면 기울기 {res.get('tilt_deg')}·높이 {res.get('height_mm')}", code == 200
              and abs(res["tilt_deg"] - 20) < 0.3 and abs(res["height_mm"] - 60) < 1.5 and res["downhill_basis"] == "ref"
              and res["ref"]["disc"] is False and res["warnings"] == [], str(res)[:400])
        a, b = scene.to_color(np.array([truth["c_p"], truth["c_p"] + 30 * truth["down"]]))
        want = CW.ARROWS[int((np.degrees(np.arctan2(b[1] - a[1], b[0] - a[0])) % 360 + 22.5) // 45) % 8]
        check(f"내리막 방향 {res['downhill_screen']} (참 {want})", res["downhill_screen"] == want)
        code, body, _ = get(base + f"/measure/image.jpg?id={mid}")
        import cv2
        img = cv2.imdecode(np.frombuffer(body, np.uint8), cv2.IMREAD_COLOR)
        px = img[int(round(v)) + 12, int(round(u)) + 12].astype(int)
        check("겹친 그림에 판이 보라로", abs(px - np.array(CD.PLATE_BGR)).sum() < 200 and img.shape == (720, 1280, 3), str(px))
        code, res2 = post(base + "/measure/tap", {"id": mid, "role": "ref", "x": u / 1279, "y": v / 719})
        check("판을 기준면으로도 누르면 경고", code == 200 and any("같은 면" in x for x in res2["warnings"]), str(res2["warnings"]))
        post(base + "/measure/tap", {"id": mid, "role": "ref", "x": u2 / 1279, "y": v2 / 719})
        for bad, why in (({"id": mid, "role": "plate", "x": 1.4, "y": 0.5}, "사진 밖"), ({"id": mid, "role": "x", "x": .5, "y": .5}, "역할"),
                         ({"id": "old1", "role": "plate", "x": .5, "y": .5}, "찍은 장면이 없습니다")):
            code, body = post(base + "/measure/tap", bad)
            check(f"거부: {why}", code == 422 and why in body["error"], str(body))
        code, body = post(base + "/measure/tap", {"id": mid, "role": "plate", "x": "abc", "y": 0.5})
        check("숫자가 아니면 400", code == 400, str(body))
        req = urllib.request.Request(f"{base}/measure/tap?k={KEY}", method="POST", data=b"{not json")
        try:
            urllib.request.urlopen(req, timeout=5)
            check("JSON 이 아니면 400", False)
        except urllib.error.HTTPError as e:
            check("JSON 이 아니면 400", e.code == 400)
        code, body = post(base + "/measure/save", {"id": mid, "label": "쐐기 20도/../x"})
        folder = body.get("saved", "")
        files = sorted(os.listdir(folder)) if os.path.isdir(folder) else []
        check("기록 저장: 파일 넷", code == 200 and files == ["color.jpg", "overlay.jpg", "result.json", "scene.npz"], f"{body} {files}")
        check("폴더는 정한 곳, 이름표는 안전하게", os.path.dirname(folder) == mdir and "/" not in os.path.basename(folder)
              and os.path.basename(folder).startswith("20261130_210000_쐐기_20도"), folder)
        rec = json.load(open(os.path.join(folder, "result.json"), encoding="utf-8")) if files else {}
        check("결과 기록 내용", abs(rec.get("tilt_deg", 0) - 20) < 0.3 and rec["plate"]["points"] > 1000 and rec["camera"]["Kd"]
              and rec["taps"]["plate"] and rec["settings"]["tol_min_mm"] == CD.TOL_MIN_MM and rec["label"].startswith("쐐기"), str(rec)[:200])
        sc2 = CD.Scene.load(os.path.join(folder, "scene.npz")) if files else None
        again = sc2.plane_at(u, v, compact=True) if sc2 is not None else None
        check("저장한 깊이로 다시 재면 같은 답", again is not None and
              float(np.degrees(np.arccos(min(1.0, abs(again["n"] @ np.array(rec["plate"]["normal"])))))) < 0.01
              and again["points"] == rec["plate"]["points"])
        code, body = post(base + "/measure/save", {"id": mid, "label": "쐐기 20도/../x"})
        check("같은 이름이면 따로", code == 200 and body["saved"] != folder and os.path.isdir(body["saved"]), str(body))
        code, res = post(base + "/measure/clear", {"id": mid, "role": "plate"})
        check("판 지우기", code == 200 and res["plate"] is None and res["ref"] is not None and res["tilt_deg"] is None)
        code, body = post(base + "/measure/save", {"id": mid})
        check("판 없이 저장하면 422", code == 422 and "판을 먼저" in body["error"], str(body))
        seen["slow"] = 0.8
        with ThreadPoolExecutor(2) as ex:
            f1 = ex.submit(post, base + "/measure/capture")
            time.sleep(0.2)
            f2 = ex.submit(post, base + "/measure/capture")
            r1, r2 = f1.result(), f2.result()
        check("동시에 재면 하나는 409", sorted([r1[0], r2[0]]) == [200, 409], f"{r1[0]} {r2[0]}")
        new_id = (r1 if r1[0] == 200 else r2)[1]["id"]
        check("다시 찍으면 번호가 바뀌고 옛 번호는 거부", new_id != mid
              and post(base + "/measure/tap", {"id": mid, "role": "plate", "x": .5, "y": .5})[0] == 422)
        seen["slow"], seen["fail"] = 0, True
        code, body = post(base + "/measure/capture")
        check("찍기 실패는 까닭과 함께 422", code == 422 and "못 열었습니다 (시험)" in body["error"], str(body))
        check("실패해도 실시간 카메라는 다시 열린다", svc.paused is None and wait(lambda: svc.status()["live"]), str(svc.status()))
        check("실패해도 앞 장면은 남는다", post(base + "/measure/tap", {"id": new_id, "role": "plate", "x": u / 1279, "y": v / 719})[0] == 200)
        live.close()

        print("8. 화면 180° 돌리기")
        import cv2

        def red_corner():
            code, body, _ = get(base + "/snapshot.jpg")
            im = cv2.imdecode(np.frombuffer(body, np.uint8), cv2.IMREAD_COLOR)
            tl, br = im[:25, :35, 2].mean(), im[-25:, -35:, 2].mean()
            return "왼쪽 위" if tl > 150 > br else "오른쪽 아래" if br > 150 > tl else f"? {tl:.0f} {br:.0f}", im

        conf = os.path.join(tmp, "conf", "camera_web.json")
        httpd.shutdown()
        httpd, _ = CW.make_server(svc, KEY, host="127.0.0.1", port=0, measure=meas, settings_path=conf)
        base = f"http://127.0.0.1:{httpd.server_address[1]}"
        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        check("처음엔 안 돌림", red_corner()[0] == "왼쪽 위" and json.loads(get(base + "/status")[1])["rotate180"] is False)
        check("열쇠 없으면 401", post(base + "/rotate", {"on": True}, key="nope")[0] == 401 and svc.rotate180 is False)
        check("on 이 참·거짓이 아니면 400", post(base + "/rotate", {"on": "yes"})[0] == 400 and post(base + "/rotate")[0] == 400)
        code, body = post(base + "/rotate", {"on": True})
        check("돌리기 켬", code == 200 and body == {"rotate180": True, "kept": True, "cam": 1}, str(body))
        time.sleep(0.2)
        where, im = red_corner()
        check("실시간 화면이 돌아간다 (표시가 오른쪽 아래로)", where == "오른쪽 아래", where)
        check("시각 글자는 그대로 왼쪽 아래 (바로 선다)", im[-30:-5, 5:150].max() > 200, str(im[-30:-5, 5:150].max()))
        check("상태에 보인다", json.loads(get(base + "/status")[1])["rotate180"] is True)
        check("설정 파일에 남는다", CW.load_settings(conf) == {"rotate180": True, "rotate180_2": False, "auto_capture": True},
              str(CW.load_settings(conf)))
        svc2 = CW.CameraService(opener=w.opener, fps=50, idle_release_s=0.4, retry_s=0.1,
                                rotate180=CW.load_settings(conf)["rotate180"])
        jpeg, _ = svc2.latest()
        im2 = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        check("다시 켜도 돌린 채로", im2[-25:, -35:, 2].mean() > 150)
        svc2.close()
        open(os.path.join(tmp, "bad.json"), "w").write("{깨짐")
        off = {"rotate180": False, "rotate180_2": False, "auto_capture": True}     # 자동 찍기는 안 적혀 있으면 켜짐
        check("설정 파일이 없거나 깨졌으면 안 돌림", CW.load_settings(os.path.join(tmp, "none.json")) == off
              and CW.load_settings(os.path.join(tmp, "bad.json")) == off)

        seen["fail"] = False
        code, res = post(base + "/measure/capture")
        mid = res["id"]
        check("돌린 채로 찍으면 결과에 rotated", code == 200 and res["rotated"] is True)
        code, res = post(base + "/measure/tap", {"id": mid, "role": "plate", "x": 1 - u / 1279, "y": 1 - v / 719, "rev": res["rev"]})
        code, res = post(base + "/measure/tap", {"id": mid, "role": "ref", "x": 1 - u2 / 1279, "y": 1 - v2 / 719, "rev": res["rev"]})
        check(f"돌린 사진에서 누른 자리가 같은 면: 기울기 {res.get('tilt_deg')}", code == 200 and abs(res["tilt_deg"] - 20) < 0.3
              and abs(res["height_mm"] - 60) < 1.5, str(res)[:200])
        flip = CW.ARROWS[(CW.ARROWS.index(want) + 4) % 8]
        check(f"내리막 화살표도 반대로 {res['downhill_screen']} (안 돌렸을 때 {want})", res["downhill_screen"] == flip)
        check("누른 자리 기록은 원래 사진 기준", abs(res["taps"]["plate"][0] - u / 1279) < 1e-3 and abs(res["taps"]["plate"][1] - v / 719) < 1e-3,
              str(res["taps"]))
        code, body, _ = get(base + f"/measure/image.jpg?id={mid}")
        img = cv2.imdecode(np.frombuffer(body, np.uint8), cv2.IMREAD_COLOR)
        ru, rv = 1279 - int(round(u)), 719 - int(round(v))
        px = img[rv - 12, ru - 12].astype(int)
        check("재기 사진도 돌아간다 (판 보라가 돌린 자리에)", abs(px - np.array(CD.PLATE_BGR)).sum() < 200, str(px))
        check("사진 글자는 왼쪽 위에 바로", img[8:34, 10:300].max() > 200 and img[-34:-8, -300:-10].max() < 200)
        old_rev = res["rev"]
        code, body = post(base + "/rotate", {"on": False})
        code, st = get(base + f"/measure/state?id={mid}")[0], json.loads(get(base + f"/measure/state?id={mid}")[1])
        check("돌리기를 끄면 재기 사진이 다시 그려진다", code == 200 and st["rotated"] is False and st["rev"] == old_rev + 1
              and st["downhill_screen"] == want and abs(st["tilt_deg"] - res["tilt_deg"]) < 1e-6, str(st)[:200])
        code, body = post(base + "/measure/tap", {"id": mid, "role": "plate", "x": 1 - u / 1279, "y": 1 - v / 719, "rev": old_rev})
        check("바뀌기 전 사진에서 누른 것은 409 + 새 결과", code == 409 and "사진이 바뀌었습니다" in body["error"]
              and body["result"]["rev"] == st["rev"], str(body)[:200])
        code, res = post(base + "/measure/tap", {"id": mid, "role": "plate", "x": u / 1279, "y": v / 719, "rev": st["rev"]})
        check("새 사진에서 누르면 된다", code == 200 and abs(res["tilt_deg"] - 20) < 0.3)
        check("번호가 다르면 상태 404", get(base + "/measure/state?id=zzzz")[0] == 404)
        post(base + "/rotate", {"on": True})
        code, body = post(base + "/measure/save", {"id": mid, "label": "돌림"})
        rec = json.load(open(os.path.join(body["saved"], "result.json"), encoding="utf-8"))
        ov = cv2.imread(os.path.join(body["saved"], "overlay.jpg"))
        raw = cv2.imread(os.path.join(body["saved"], "color.jpg"))
        check("저장: rotated 표시, 겹친 그림은 돌린 것, 원본 사진은 그대로", rec["rotated"] is True
              and abs(ov[rv - 12, ru - 12].astype(int) - np.array(CD.PLATE_BGR)).sum() < 200
              and np.abs(raw.astype(int) - scene.color.astype(int)).max() < 12, str(rec["rotated"]))
        check("돌리기 설정은 마지막 값으로", CW.load_settings(conf)["rotate180"] is True)

        print("9. 높이 지도")
        post(base + "/rotate", {"on": False})

        def deposit(a, b):
            block = np.where((np.abs(a - 15) <= 5) & (np.abs(b + 10) <= 5), 3.0, 0.0)
            bead = np.where(np.abs(a) <= 20, 2.0 * np.sqrt(np.clip(1 - ((b - 15) / 2.0) ** 2, 0, None)), 0.0)
            return np.maximum(block, bead)
        vol = 300 + np.pi * 2 * 2 / 2 * 40
        scene, truth = TD.make_scene(20, height=60.0, dist=300.0, noise=0.15, deposit=deposit, face=0)
        code, res = post(base + "/measure/capture")
        mid = res["id"]
        check("찍은 직후에는 지도 없음", code == 200 and res["hmap"] is None and res["profiles"] == [])
        code, body = post(base + "/measure/heightmap", {"id": mid})
        check("판을 누르기 전에는 422", code == 422 and "판을 먼저" in body["error"], str(body))
        check("지도가 없으면 그림·3D 자료 404", get(base + f"/measure/heightmap.jpg?id={mid}")[0] == 404
              and get(base + f"/measure/surface.json?id={mid}")[0] == 404)
        pu, pv = TD.tap(scene, truth["c_p"] - 20 * truth["axis"] - 5 * truth["pb"])
        code, res = post(base + "/measure/tap", {"id": mid, "role": "plate", "x": pu / 1279, "y": pv / 719, "rev": res["rev"]})
        code, res = post(base + "/measure/heightmap", {"id": mid})
        hm = res.get("hmap") or {}
        check(f"지도 만들기: 부피 {hm.get('volume_mm3')} (참 {vol:.0f}), 잡음 {hm.get('noise_mm')}, 보는 각도 {hm.get('view_deg')}",
              code == 200 and abs(hm["volume_mm3"] - vol) < 0.12 * vol and hm["grid_mm"] == 0.5 and hm["noise_mm"] < 0.3
              and hm["view_deg"] < 15 and hm["filled"] > 0.95, str(hm))
        check("정면·가까이면 경고 없음", res["warnings"] == [], str(res["warnings"]))
        tu, tv = TD.tap(scene, truth["c_t"] - 120 * truth["e1"] + 60 * truth["e2"])
        code, r2 = post(base + "/measure/tap", {"id": mid, "role": "ref", "x": tu / 1279, "y": tv / 719, "rev": res["rev"]})
        check("지도를 만든 뒤에도 기준면(판 밖)을 누를 수 있다", code == 200 and r2["ref"] is not None and r2["hmap"] is not None
              and abs(r2["tilt_deg"] - 20) < 0.5, str(r2.get("error") or r2.get("tilt_deg")))
        res = r2 if code == 200 else res
        code, body, ctype = get(base + f"/measure/heightmap.jpg?id={mid}")
        him = cv2.imdecode(np.frombuffer(body, np.uint8), cv2.IMREAD_COLOR)
        check("지도 그림 크기가 결과와 같다", code == 200 and ctype == "image/jpeg" and him.shape[:2] == (hm["img_h"], hm["img_w"]),
              f"{him.shape} {hm.get('img_w')} {hm.get('img_h')}")

        def norm(a, b):
            m = meas.hmap
            p = truth["c_p"] + a * truth["axis"] + b * truth["pb"]
            cx, cy = ((p - m["o"]) @ m["e1"] - m["x0"]) / m["g"], ((p - m["o"]) @ m["e2"] - m["y0"]) / m["g"]
            return cx * meas.hmap_scale / meas.hmap_img[1], cy * meas.hmap_scale / meas.hmap_img[2]
        (x0, y0), (x1, y1) = norm(0, 7), norm(0, 23)
        code, res = post(base + "/measure/profile", {"id": mid, "x0": x0, "y0": y0, "x1": x1, "y1": y1, "hrev": hm["rev"]})
        met = res["profiles"][0]["metrics"] if code == 200 else {}
        check(f"압출선 단면: 높이 {met.get('peak_mm')} (참 2.0), 반높이 폭 {met.get('width_half_mm')} (참 3.46), 단면적 {met.get('area_mm2')} (참 6.28)",
              code == 200 and abs(met["peak_mm"] - 2.0) < 0.3 and abs(met["width_half_mm"] - 3.46) < 0.6
              and abs(met["area_mm2"] - 6.28) < 1.0 and abs(met["length_mm"] - 16) < 0.6, str(met))
        pr = res["profiles"][0]
        check("단면 자료: 거리·높이 배열이 같이 온다", len(pr["s"]) == len(pr["h"]) > 20 and pr["s"][0] == 0 and res["hmap"]["rev"] == hm["rev"] + 1)
        code, body, _ = get(base + f"/measure/heightmap.jpg?id={mid}")
        him2 = cv2.imdecode(np.frombuffer(body, np.uint8), cv2.IMREAD_COLOR)
        lx, ly = int((x0 + x1) / 2 * hm["img_w"]), int((y0 + y1) / 2 * hm["img_h"])
        check("그은 선이 지도에 그려진다", him2[ly, lx].min() > 200 and np.abs(him2.astype(int) - him.astype(int)).max() > 100, str(him2[ly, lx]))
        code, body = post(base + "/measure/profile", {"id": mid, "x0": x0, "y0": y0, "x1": x1, "y1": y1, "hrev": hm["rev"]})
        check("바뀌기 전 지도에서 누른 것은 409 + 새 결과", code == 409 and "지도가 바뀌었습니다" in body["error"]
              and body["result"]["hmap"]["rev"] == res["hmap"]["rev"], str(body)[:160])
        code, body = post(base + "/measure/profile", {"id": mid, "x0": 0.5, "y0": 0.5, "x1": 0.995, "y1": 0.5, "hrev": res["hmap"]["rev"]})
        check("색 눈금을 누르면 거부", code == 422 and "지도 밖" in body["error"], str(body))
        code, body = post(base + "/measure/profile", {"id": mid, "x0": x0, "y0": y0, "x1": x0 + 0.001, "y1": y0, "hrev": res["hmap"]["rev"]})
        check("너무 짧은 선은 거부", code == 422 and "짧습니다" in body["error"], str(body))
        (bx0, by0), (bx1, by1) = norm(3, -10), norm(27, -10)
        for _ in range(9):
            code, res = post(base + "/measure/profile", {"id": mid, "x0": bx0, "y0": by0, "x1": bx1, "y1": by1, "hrev": res["hmap"]["rev"]})
        mb = res["profiles"][-1]["metrics"]
        check(f"블록 단면: 윗면 {mb['plateau_mm']} (참 3.0), 폭 {mb['width_half_mm']} (참 10)", abs(mb["plateau_mm"] - 3.0) < 0.2
              and abs(mb["width_half_mm"] - 10) < 0.8)
        check("선은 8개까지 (오래된 것부터 빠진다)", len(res["profiles"]) == CW.MAX_PROFILES == 8
              and all(abs(p["metrics"]["plateau_mm"] - 3.0) < 0.3 for p in res["profiles"]))
        code, body, _ = get(base + f"/measure/surface.json?id={mid}")
        sv = json.loads(body)
        check("3D 보기 자료: 격자·색표", code == 200 and sv["nx"] * sv["ny"] == len(sv["h"]) <= 20000 and len(sv["lut"]) == 32
              and len(sv["lut"][0]) == 3 and sv["step_mm"] >= 0.5 and max(v for v in sv["h"] if v is not None) > 2.5)
        code, body = post(base + "/measure/save", {"id": mid, "label": "높이지도"})
        files = sorted(os.listdir(body["saved"])) if code == 200 else []
        check("기록 저장: 격자·그림·점구름이 더 들어간다", files == ["cloud.ply", "color.jpg", "heightmap.jpg", "heightmap.npy",
                                                                    "overlay.jpg", "result.json", "scene.npz"], str(files))
        rec = json.load(open(os.path.join(body["saved"], "result.json"), encoding="utf-8")) if files else {}
        grid = np.load(os.path.join(body["saved"], "heightmap.npy")) if files else np.zeros((1, 1))
        check("저장한 격자·결과가 화면과 같다", abs(rec["hmap"]["volume_mm3"] - res["hmap"]["volume_mm3"]) < 1e-6
              and len(rec["profiles"]) == 8 and len(rec["profiles"][0]["s"]) > 20
              and abs(float(np.nanpercentile(grid, 99.9)) - 3.0) < 0.5
              and grid.shape == (round(hm["size_mm"][1] / 0.5) + 1, round(hm["size_mm"][0] / 0.5) + 1), f"{grid.shape}")
        head = open(os.path.join(body["saved"], "cloud.ply"), "rb").read(400) if files else b""
        check("점구름 머리말", head.startswith(b"ply\nformat binary_little_endian") and b"element vertex" in head)
        code, res = post(base + "/measure/profile_clear", {"id": mid})
        check("선 지우기", code == 200 and res["profiles"] == [] and res["hmap"] is not None)
        code, res = post(base + "/measure/profile", {"id": mid, "x0": x0, "y0": y0, "x1": x1, "y1": y1, "hrev": res["hmap"]["rev"]})
        r0 = res["hmap"]["rev"]
        post(base + "/rotate", {"on": True})
        st = json.loads(get(base + f"/measure/state?id={mid}")[1])
        check("화면을 돌리면 지도도 돌고 선은 지워진다", st["rotated"] is True and st["profiles"] == [] and st["hmap"]["rev"] > r0
              and meas.hmap["rot180"] is True and abs(st["hmap"]["volume_mm3"] - hm["volume_mm3"]) < 0.03 * vol, str(st["hmap"]))
        (x0r, y0r), (x1r, y1r) = norm(0, 7), norm(0, 23)
        check("돌린 지도에서는 같은 압출선이 반대편에", abs(x0r - (1 - x0)) > 0.02 or abs(y0r - (1 - y0)) > 0.02)
        code, res = post(base + "/measure/profile", {"id": mid, "x0": x0r, "y0": y0r, "x1": x1r, "y1": y1r, "hrev": st["hmap"]["rev"]})
        check(f"돌린 지도에서도 같은 단면 (높이 {res['profiles'][0]['metrics']['peak_mm']})", code == 200
              and abs(res["profiles"][0]["metrics"]["peak_mm"] - met["peak_mm"]) < 0.1)
        post(base + "/rotate", {"on": False})
        st = json.loads(get(base + f"/measure/state?id={mid}")[1])
        code, res = post(base + "/measure/tap", {"id": mid, "role": "plate", "x": pu / 1279, "y": pv / 719, "rev": st["rev"]})
        check("판을 다시 누르면 지도가 사라진다 (기준이 바뀌었으니)", code == 200 and res["hmap"] is None and res["profiles"] == []
              and get(base + f"/measure/heightmap.jpg?id={mid}")[0] == 404)
        code, body = post(base + "/measure/profile", {"id": mid, "x0": x0, "y0": y0, "x1": x1, "y1": y1})
        check("지도 없이 선을 그으면 422", code == 422 and "높이 지도를 먼저" in body["error"], str(body))
        scene_o, truth_o = TD.make_scene(20, height=60.0, dist=600.0, noise=0.4, deposit=deposit, face=40)
        scene, truth = scene_o, truth_o
        code, res = post(base + "/measure/capture")
        pu, pv = TD.tap(scene, truth["c_p"] - 20 * truth["axis"] - 5 * truth["pb"])
        post(base + "/measure/tap", {"id": res["id"], "role": "plate", "x": pu / 1279, "y": pv / 719})
        code, res = post(base + "/measure/heightmap", {"id": res["id"]})
        wtxt = " ".join(res.get("warnings", []))
        check("멀고 비스듬하면 경고 (비껴 봄·잡음·1 mm 칸)", code == 200 and "비껴 봅니다" in wtxt and "1 mm" in wtxt, wtxt[:200])

        httpd.shutdown()

        print("10. 둘째 카메라")
        sysr = os.path.join(tmp, "sys2")

        def usb_dev(port, vendor, product, removable):
            """가짜 USB 장치 폴더를 만들고 그 안의 영상 인터페이스 경로를 준다."""
            d = os.path.join(sysr, "devices", "usb1", port)
            os.makedirs(os.path.join(d, port + ":1.0"))
            for k, val in (("idVendor", vendor), ("product", product), ("removable", removable)):
                if val is not None:
                    open(os.path.join(d, k), "w").write(val + "\n")
            return os.path.join(d, port + ":1.0")

        def video(nr, name, idx, target=None):
            d = os.path.join(sysr, "class", f"video{nr}")
            os.makedirs(d)
            open(os.path.join(d, "name"), "w").write(name + "\n")
            open(os.path.join(d, "index"), "w").write(f"{idx}\n")
            if target:
                os.symlink(target, os.path.join(d, "device"))

        builtin = usb_dev("1-6", "174f", "Integrated Camera", "fixed")
        orb = usb_dev("2-2", "2BC5", "Orbbec(R) Gemini(TM)", "removable")
        ardu = usb_dev("2-3.1", "0c45", "Arducam USB Camera", "removable")
        other = usb_dev("1-4", "1234", "USB 2.0 Camera", "unknown")
        lid = usb_dev("1-7", "5986", "Integrated Webcam", "unknown")       # 내장인데 '고정' 표시가 없는 노트북
        fixed = usb_dev("1-9", "04f2", "HD Webcam", "fixed")               # 이름은 평범한데 '고정'
        bare = usb_dev("1-8", "abcd", None, "removable")                   # 제품 이름이 없는 카메라
        video(0, "Integrated Camera: Integrated C", 0, builtin)
        video(1, "Integrated Camera: Integrated C", 1, builtin)
        video(2, "Orbbec(R) Gemini(TM): Orbbec Ge", 0, orb)
        video(3, "USB Camera", 0, orb)                                      # 이름은 평범해도 제조사가 Orbbec
        video(12, "Arducam USB Camera: Arducam USB", 0, ardu)
        video(13, "Arducam USB Camera: Arducam USB", 1, ardu)               # 보조 장치 (영상이 안 나온다)
        video(8, "USB 2.0 Camera: USB 2.0 Camera", 0, other)
        video(9, "Integrated Webcam: Integrated W", 0, lid)
        video(10, "HD Webcam: HD Webcam", 0, fixed)
        video(20, "OBS Virtual Camera", 0)                                  # USB 가 아니다
        video(21, "UVC Camera (abcd:0001)", 0, bare)
        os.makedirs(os.path.join(sysr, "class", "video99"))
        found = CW.list_other_cameras(os.path.join(sysr, "class"))
        check("Orbbec·내장·가상·보조 장치는 빼고 번호 순서",
              [pth for pth, _ in found] == ["/dev/video8", "/dev/video12", "/dev/video21"], str(found))
        check("이름은 USB 제품 이름, 없으면 장치 이름",
              [nm for _, nm in found] == ["USB 2.0 Camera", "Arducam USB Camera", "UVC Camera (abcd:0001)"], str(found))
        check("장치가 하나도 없어도 빈 목록", CW.list_other_cameras(os.path.join(tmp, "nowhere")) == [])

        alive, skip, log2 = {"/dev/b"}, {}, []

        class Cam2Node:
            def __init__(self, path):
                self.path, self.props, self.n = path, {}, 0
                log2.append(("open", path))

            def isOpened(self):
                return self.path in alive

            def set(self, prop, val):
                self.props[prop] = val
                return True

            def read(self):
                self.n += 1
                ok = self.n > skip.get(self.path, 0)
                return ok, (np.zeros((4, 4, 3), np.uint8) if ok else None)

            def release(self):
                log2.append(("release", self.path))

        two = lambda: [("/dev/a", "A"), ("/dev/b", "B")]  # noqa: E731
        cap, why = CW.open_plain(find=lambda: [], make_cap=Cam2Node)
        check("후보가 없으면 '안 보입니다'", cap is None and why == CW.CAM2_NONE_MSG, str(why))
        cap, path = CW.open_plain(find=two, make_cap=Cam2Node)
        check("안 열리는 장치는 건너뛰고 놓는다", cap is not None and path == "/dev/b" and ("release", "/dev/a") in log2
              and ("release", "/dev/b") not in log2, str(log2))
        check("둘째는 크게 달라고 한다 (1920x1080 MJPG)", cap.props.get(cv2.CAP_PROP_FRAME_WIDTH) == 1920
              and cap.props.get(cv2.CAP_PROP_FRAME_HEIGHT) == 1080
              and cap.props.get(cv2.CAP_PROP_FOURCC) == cv2.VideoWriter_fourcc(*"MJPG"))
        skip["/dev/b"] = 2
        cap, path = CW.open_plain(find=two, make_cap=Cam2Node)
        check("켠 직후 빈 화면 두 장은 봐준다", cap is not None and path == "/dev/b" and cap.n == 3)
        skip["/dev/b"] = 3
        cap, why = CW.open_plain(find=two, make_cap=Cam2Node)
        check("열리는데 영상이 안 오면 '다른 프로그램' + 놓는다", cap is None and why == CW.CAM2_BUSY_MSG
              and log2[-1] == ("release", "/dev/b"), str(why))
        skip.clear()
        cap, path = CW.open_plain(device="/dev/b", find=lambda: [], make_cap=Cam2Node)
        check("직접 고른 장치는 찾기를 건너뛴다", cap is not None and path == "/dev/b")

        w2 = World(why=CW.CAM2_NONE_MSG)
        svc2 = CW.CameraService(opener=w2.opener, fps=50, idle_release_s=0.4, retry_s=0.1,
                                snap_dir=os.path.join(tmp, "snaps"), snap_suffix=CW.CAM2_SUFFIX)
        plugged = {"on": False}
        httpd, _ = CW.make_server(svc, KEY, host="127.0.0.1", port=0, measure=meas, settings_path=conf, svc2=svc2,
                                  find2=lambda: [("/dev/video12", "Arducam USB Camera")] if plugged["on"] else [])
        base = f"http://127.0.0.1:{httpd.server_address[1]}"
        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        status = lambda: json.loads(get(base + "/status")[1])  # noqa: E731
        c2 = status()["cam2"]
        check("안 꽂혀 있으면 present 거짓", c2["present"] is False and c2["name"] == "" and c2["state"] == "꺼짐", str(c2))
        plugged["on"] = True
        c2 = status()["cam2"]
        check("꽂으면 present 참 + 이름", c2["present"] is True and c2["name"] == "Arducam USB Camera", str(c2))
        check("상태만 봐서는 둘째 카메라를 안 켠다", not wait(lambda: w2.opens > 0, 0.4) and status()["cam2"]["live"] is False)
        opens1 = w.opens
        r2 = urllib.request.urlopen(f"{base}/stream2.mjpg?k={KEY}", timeout=5)
        buf = b""
        while buf.count(b"--frame") < 3 and len(buf) < 400000:
            buf += r2.read(2048)
        parts = buf.split(b"--frame\r\n")[1:3]
        check("둘째 영상: 경계마다 JPEG", len(parts) == 2 and all(
            b"Content-Type: image/jpeg" in pt and pt.split(b"\r\n\r\n", 1)[1][:2] == b"\xff\xd8" for pt in parts))
        st = status()
        check("둘째만 봐서는 재는 카메라를 안 연다", w2.opens == 1 and w.opens == opens1 and st["cam2"]["viewers"] == 1
              and st["cam2"]["live"] is True, f"{w2.opens} {w.opens} {opens1} {st['cam2']}")
        check("열쇠 없으면 둘째 영상·한 장도 401", get(base + "/stream2.mjpg", key="")[0] == 401
              and get(base + "/snapshot2.jpg", key="")[0] == 401)
        code, body, ctype = get(base + "/snapshot2.jpg")
        check("둘째 한 장 받기", code == 200 and ctype == "image/jpeg" and body[:2] == b"\xff\xd8")
        (_, a1), (_, a2), (_, b1) = post(base + "/save", {"cam": 2}), post(base + "/save", {"cam": 2}), post(base + "/save")
        names = [os.path.basename(x.get("saved", "")) for x in (a1, a2, b1)]
        check("둘째 사진은 이름에 _cam2, 같은 초에도 따로, 첫째는 그대로", re.fullmatch(r"\d{8}_\d{6}_cam2\.jpg", names[0])
              and "_cam2" in names[1] and names[0] != names[1] and "_cam2" not in names[2] and names[2].endswith(".jpg")
              and all(os.path.isfile(x["saved"]) and os.path.dirname(x["saved"]) == os.path.join(tmp, "snaps")
                      for x in (a1, a2, b1)) and (a1["cam"], b1["cam"]) == (2, 1), str(names))
        check("cam 이 1·2 가 아니면 400", post(base + "/save", {"cam": 3})[0] == 400
              and post(base + "/save", {"cam": True})[0] == 400
              and post(base + "/rotate", {"on": True, "cam": "2"})[0] == 400)
        before = svc.rotate180
        code, body = post(base + "/rotate", {"on": True, "cam": 2})
        check("둘째만 돌린다", code == 200 and body == {"rotate180": True, "kept": True, "cam": 2}
              and svc2.rotate180 is True and svc.rotate180 is before, str(body))
        check("설정 파일: 둘째 값이 들어가고 첫째 값은 그대로",
              CW.load_settings(conf) == {"rotate180": before, "rotate180_2": True, "auto_capture": True},
              str(CW.load_settings(conf)))
        time.sleep(0.2)
        im2 = cv2.imdecode(np.frombuffer(get(base + "/snapshot2.jpg")[1], np.uint8), cv2.IMREAD_COLOR)
        check("둘째 화면이 실제로 돌아간다 (표시가 오른쪽 아래로)", im2[-25:, -35:, 2].mean() > 150 > im2[:25, :35, 2].mean())
        post(base + "/rotate", {"on": not before})
        check("첫째를 바꿔도 둘째 설정은 남는다",
              CW.load_settings(conf) == {"rotate180": not before, "rotate180_2": True, "auto_capture": True},
              str(CW.load_settings(conf)))
        post(base + "/rotate", {"on": before, "cam": 1})
        st = status()
        check("상태에 카메라마다 돌림 표시", st["rotate180"] is before and st["cam2"]["rotate180"] is True)
        boot = CW.load_settings(conf)
        check("다시 켜면 둘 다 읽는다", boot == {"rotate180": before, "rotate180_2": True, "auto_capture": True}, str(boot))

        rel2, opens2 = w2.releases, w2.opens
        code, res = post(base + "/measure/capture")
        check("깊이를 찍는 동안에도 둘째 카메라는 안 놓는다", code == 200 and w2.releases == rel2 and w2.opens == opens2
              and svc2.status()["live"] is True, f"{code} {w2.releases} {rel2} {w2.opens} {opens2}")

        page = get(base + "/")[1].decode()
        ids = set(re.findall(r'id="([^"]+)"', page))
        used = set(re.findall(r"\$\('([A-Za-z0-9_]+)'\)", page))
        check(f"페이지 스크립트가 찾는 요소 {len(used)}개가 다 있다", len(used) > 20 and used <= ids, str(sorted(used - ids)))
        pair = [b + sfx for b in ("cam", "msg", "dot", "state", "info", "saved", "rot", "save", "full", "view")
                for sfx in ("", "2")]
        check("화면 둘의 요소가 짝이 맞다", all(x in ids for x in pair), str([x for x in pair if x not in ids]))

        plugged["on"], w2.available, w2.break_once = False, False, True
        check("뽑으면 present 거짓 + 까닭", wait(lambda: status()["cam2"]["present"] is False)
              and wait(lambda: status()["cam2"]["state"] == CW.CAM2_NONE_MSG), str(status()["cam2"]))
        code, body, _ = get(base + "/snapshot2.jpg")
        check("뽑힌 뒤 한 장은 503 + 까닭", code == 503 and json.loads(body)["error"] == CW.CAM2_NONE_MSG, body.decode())
        r2.close()
        check("둘째도 나가면 놓는다", wait(lambda: svc2.status()["viewers"] == 0, 5)
              and wait(lambda: svc2.status()["state"] == "꺼짐", 5), str(svc2.status()))
        httpd.shutdown()

        httpd, _ = CW.make_server(svc, KEY, host="127.0.0.1", port=0)
        base = f"http://127.0.0.1:{httpd.server_address[1]}"
        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        check("둘째 카메라 없이 띄우면 cam2 없음, 주소 404, 저장 400", status()["cam2"] is None
              and get(base + "/stream2.mjpg")[0] == 404 and get(base + "/snapshot2.jpg")[0] == 404
              and post(base + "/save", {"cam": 2})[0] == 400)

        httpd.shutdown()
        svc.close()
        svc2.close()
        check("닫으면 스레드가 끝난다", not svc.thread.is_alive() and not svc2.thread.is_alive())
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print(f"\n{OK} 통과, {FAIL} 실패")
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
