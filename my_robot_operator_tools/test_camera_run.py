#!/usr/bin/env python3
"""인쇄할 때 자동으로 찍기 시험: 가짜 카메라·가짜 기록 폴더로 진짜 녹화기와 서버를 돌린다 (카메라·로봇 불필요).

  1. 알림 도구의 주소·파일 자리가 서버와 같다, 자동 찍기 설정을 같은 규칙으로 읽는다
  2. 영상 만들기 (진짜 프로세스): 사진 → 영상, 다시 읽은 장수가 맞다, 크기가 다른 사진은 맞추고 깨진 사진은 건너뛴다
  3. 녹화기: 시작하면 보는 사람이 없어도 카메라를 켜고 주기마다 한 장씩 모은다, 시작·끝 사진은 시각 글자가 없다,
     끝나면 깊이 한 장·영상·camera.json(파일마다 sha256)을 남기고 카메라를 놓는다,
     대시보드 인쇄는 그 기록 폴더의 camera/ 로 옮기고 손으로 시작한 것은 camera_runs 에 둔다
  4. 곁가지: 둘째 카메라 없음, 자동 찍기 꺼짐, 이미 찍는 중, 같은 알림 두 번, 다음 인쇄가 시작됨, 터미널이 닫힘,
     너무 김, 디스크 부족, 영상 실패(사진은 남는다), 깊이 실패, 늦게 온 끝 알림(폴더만 옮긴다), 틀린 번호
  5. 서버가 찍는 도중에 꺼졌다 다시 뜸: 찍어 둔 사진으로 영상을 만들고 기록 폴더로 옮긴다
  6. HTTP: 시작·끝·켜고 끄기·최근 기록·파일 받기(일부만 받기, 없는 파일, 열쇠), 깊이를 찍어도 화면의 재기는 그대로
  7. 알림 도구 (camera_run.py start/stop): 서버에 알린다, 꺼져 있거나 서버가 없으면 조용히 넘어간다, 늘 0 으로 끝난다
  8. 대시보드의 런 감싸기: 시작 알림 → 인쇄 → 보관 → 끝 알림, 종료 코드는 그대로, 알림이 느리거나 죽어도 인쇄는
     바로 돌고, 터미널 입력을 안 가로챈다, 검사 실행은 안 찍는다
"""
import contextlib
import inspect
import io
import json
import os
import re
import shutil
import stat
import subprocess
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from my_robot_operator_tools import camera_run as CR  # noqa: E402
from my_robot_operator_tools import camera_web as CW  # noqa: E402
from my_robot_operator_tools import camera_depth as CD  # noqa: E402
from my_robot_operator_tools import sweep_web as SW  # noqa: E402
from my_robot_operator_tools import test_camera_depth as TD  # noqa: E402
from my_robot_operator_tools.test_camera_web import KEY, World, get, post, wait  # noqa: E402

OK = FAIL = 0


def check(name, cond, extra=""):
    global OK, FAIL
    if cond:
        OK += 1
        print(f"  ok   {name}")
    else:
        FAIL += 1
        print(f"  FAIL {name} {extra}")


def fake_encoder(calls):
    """빠른 가짜 영상 만들기: 장수만 세고 작은 파일을 쓴다."""
    def enc(frames_dir, out_stem, fps):
        n = len([f for f in os.listdir(frames_dir) if f.endswith(".jpg")])
        calls.append((os.path.basename(frames_dir), n, fps))
        with open(out_stem + ".mp4", "wb") as f:
            f.write(b"fake video %d frames" % n)
        return {"ok": True, "file": os.path.basename(out_stem) + ".mp4", "codec": "fake", "frames": n,
                "skipped": [], "size": [160, 120]}
    return enc


class Rig:
    """가짜 카메라 둘 + 녹화기 + 가짜 기록 폴더."""

    def __init__(self, tmp, name, scene, cam2=True, **kw):
        self.root = os.path.join(tmp, name)
        self.runs, self.arch = os.path.join(self.root, "camera_runs"), os.path.join(self.root, "auto")
        os.makedirs(self.arch)
        self.w1, self.w2 = World(), World(why=CW.CAM2_NONE_MSG)
        self.w2.available = cam2
        mk = lambda w: CW.CameraService(opener=w.opener, fps=50, idle_release_s=0.3, retry_s=0.2,  # noqa: E731
                                        snap_dir=os.path.join(self.root, "snaps"))
        self.svc1, self.svc2 = mk(self.w1), mk(self.w2)
        self.scene, self.depth_calls, self.enc_calls = scene, [], []
        self.on, self.alive = True, set()
        opts = dict(depth=self.depth, runs_dir=self.runs, archive_dir=self.arch, period=0.05,
                    encoder=fake_encoder(self.enc_calls), alive=lambda pid: pid in self.alive,
                    enabled=lambda: self.on, name_of=lambda n: f"가짜 카메라 {n}", still_wait_s=1.0, min_free=0)
        opts.update(kw)
        self.rec = CR.Recorder({1: self.svc1, 2: self.svc2}, **opts)

    def depth(self):
        self.depth_calls.append(time.monotonic())
        return self.scene

    def archive(self, run_id, logname):
        """보관 스크립트(archive_run_outputs.py)가 만든 것 같은 기록 폴더."""
        d = os.path.join(self.arch, run_id)
        os.makedirs(d)
        with open(os.path.join(d, logname), "w", encoding="utf-8") as f:
            f.write("log\n")
        return d

    def frames(self, n=1):
        a = self.rec.state()["active"]
        return 0 if a is None else a["frames"].get(str(n), 0)

    def manifest(self, folder):
        with open(os.path.join(folder, CR.MANIFEST), encoding="utf-8") as f:
            return json.load(f)

    def close(self):
        self.svc1.close()
        self.svc2.close()


def jpeg_bytes(w=160, h=120, value=80):
    import cv2
    img = np.full((h, w, 3), value, np.uint8)
    cv2.circle(img, (w // 2, h // 2), h // 4, (30, 200, 240), -1)
    ok, buf = cv2.imencode(".jpg", img)
    assert ok
    return buf.tobytes()


def get_range(url, rng, key=KEY):
    req = urllib.request.Request(url + ("&" if "?" in url else "?") + "k=" + key, headers={"Range": rng})
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, r.read(), dict(r.headers)
    except urllib.error.HTTPError as e:
        return e.code, e.read(), dict(e.headers)


def test_constants(tmp):
    print("1. 알림 도구와 서버가 같은 자리를 본다")
    check("포트·열쇠·설정·기록 파일 자리", CR.PORT == CW.PORT and CR.KEY_FILE == SW.KEY_FILE
          and CR.SETTINGS_FILE == CW.SETTINGS_FILE and CR.LOG_FILE == CW.LOG_FILE,
          str((CR.PORT, CR.KEY_FILE, CR.SETTINGS_FILE)))
    check("서버 파일이 실제로 있다", os.path.isfile(CR.SERVER) and os.path.basename(CR.SERVER) == "camera_web.py")
    check("기록 폴더는 보관 스크립트와 같은 auto/", CR.ARCHIVE_DIR == os.path.join(CR.HOME, "experiment_records", "auto"))
    conf = os.path.join(tmp, "auto.json")
    both = lambda: (CR.auto_enabled(conf), CW.load_settings(conf)["auto_capture"])  # noqa: E731
    check("설정 파일이 없으면 켜짐", both() == (True, True))
    CW.save_settings({"rotate180": True, "rotate180_2": False, "auto_capture": False}, conf)
    check("꺼 두면 둘 다 꺼짐으로 읽는다", both() == (False, False))
    with open(conf, "w", encoding="utf-8") as f:
        f.write('{"rotate180": true}')
    check("옛 설정 파일(항목 없음)은 켜짐", both() == (True, True))
    with open(conf, "w", encoding="utf-8") as f:
        f.write("{깨짐")
    check("깨진 파일도 켜짐", both() == (True, True))
    check("이름에 못 쓰는 글자는 바꾼다 (폴더 밖으로 못 나간다)", CR.safe_name("../../etc/passwd") == "etc_passwd"
          and CR.safe_name(" 손으로 짜기/1 ") == "손으로_짜기_1" and CR.safe_name("..") == "", CR.safe_name("../../etc/passwd"))


def test_encode(tmp):
    print("2. 영상 만들기 (진짜 프로세스)")
    import cv2
    d = os.path.join(tmp, "enc_frames")
    os.makedirs(d)
    for i in range(1, 13):
        with open(os.path.join(d, f"{i:06d}.jpg"), "wb") as f:
            f.write(jpeg_bytes(value=40 + i * 10))
    with open(os.path.join(d, "000013.jpg"), "wb") as f:
        f.write(jpeg_bytes(w=320, h=240))                   # 도중에 카메라 크기가 바뀜
    with open(os.path.join(d, "000014.jpg"), "wb") as f:
        f.write(b"\xff\xd8 not a jpeg")                     # 쓰다 만 사진
    stem = os.path.join(tmp, "enc_out")
    t = time.monotonic()
    res = CR.encode_subprocess(d, stem, 10)
    took = time.monotonic() - t
    check("영상을 만든다", res.get("ok") is True, str(res))
    path = os.path.join(tmp, res.get("file", "none"))
    check("파일이 있고 13장 (깨진 한 장은 건너뛰고 이름을 적는다)", os.path.isfile(path) and res.get("frames") == 13
          and res.get("skipped") == ["000014.jpg"], str(res))
    cap = cv2.VideoCapture(path)
    n, w, h = (int(cap.get(p)) for p in (cv2.CAP_PROP_FRAME_COUNT, cv2.CAP_PROP_FRAME_WIDTH, cv2.CAP_PROP_FRAME_HEIGHT))
    ok, frame = cap.read()
    cap.release()
    check("다시 열면 13장, 첫 사진 크기(160x120)", (n, w, h) == (13, 160, 120) and ok and res.get("size") == [160, 120],
          str((n, w, h)))
    check("브라우저가 트는 방식(H.264)으로 만든다", res.get("codec") == "avc1" and path.endswith(".mp4"),
          f"{res.get('codec')} (이 PC 의 OpenCV 가 H.264 를 못 쓰면 mp4v 로 내려간다)")
    print(f"       ({took:.1f}초, {os.path.getsize(path)} 바이트, {res.get('codec')})")
    big = os.path.join(tmp, "enc_big")
    os.makedirs(big)
    for i in range(1, 4):
        with open(os.path.join(big, f"{i:06d}.jpg"), "wb") as f:
            f.write(jpeg_bytes(w=1920, h=1200, value=60 + i * 20))
    res = CR.encode_subprocess(big, os.path.join(tmp, "enc_big_out"), 10)
    check("큰 화면(1920x1200)은 가로 1280 으로 줄여 만든다", res.get("ok") is True and res.get("size") == [1280, 800]
          and res.get("frames") == 3, str(res))
    empty = os.path.join(tmp, "enc_empty")
    os.makedirs(empty)
    res = CR.encode_subprocess(empty, os.path.join(tmp, "enc_none"), 10)
    check("사진이 없으면 까닭과 함께 실패, 파일을 안 남긴다", res.get("ok") is False and res.get("why")
          and not os.path.exists(os.path.join(tmp, "enc_none.mp4")), str(res))
    res = CR.encode_subprocess(d, os.path.join(tmp, "없는_폴더", "out"), 10)
    check("영상 파일을 못 쓰면 (어느 방식으로도) 까닭과 함께 실패", res.get("ok") is False and res.get("why"), str(res))


def test_recorder(tmp, scene):
    print("3. 녹화기: 대시보드가 시작한 인쇄")
    import cv2
    r = Rig(tmp, "a", scene)
    rid, log = "20261214_101500", "/x/run_logs/shape_circle_20261214_101500.txt"
    check("찍기 전에는 카메라가 꺼져 있다", r.svc1.status()["state"] == "꺼짐" and r.w1.opens == 0 and r.w2.opens == 0)
    st = r.rec.state()
    check("쉬는 상태", st == {"enabled": True, "active": None, "finishing": 0, "rev": 0, "problem": None}, str(st))
    r.alive.add(4242)
    res = r.rec.start(rid, rtype="shape", name="shape_circle", source="launcher", pid=4242, log=log)
    work = os.path.join(r.runs, rid)
    check("시작: 찍는 폴더를 만든다", res.get("ok") and res["dir"] == work and os.path.isdir(work), str(res))
    check("보는 사람이 없어도 카메라 둘을 켠다", wait(lambda: r.svc1.status()["live"] and r.svc2.status()["live"], 5))
    check("보는 기기 수에는 안 들어간다", r.svc1.status()["viewers"] == 0 and r.svc2.status()["viewers"] == 0)
    check("주기마다 한 장씩 쌓인다 (카메라 둘 다)", wait(lambda: r.frames(1) >= 8 and r.frames(2) >= 8, 5),
          str(r.rec.state()))
    a = r.rec.state()["active"]
    check("찍는 중 상태: 번호·이름·누가 시작했나·지난 시간", a["id"] == rid and a["name"] == "shape_circle"
          and a["source"] == "launcher" and a["elapsed_s"] > 0, str(a))
    with open(os.path.join(work, CR.STATE), encoding="utf-8") as f:
        sd = json.load(f)
    check("찍는 중 표시(state.json)를 남긴다 (서버가 죽어도 되살릴 수 있게)", sd["id"] == rid and sd["log"] == log
          and sd["pid"] == 4242 and sd["status"] == "recording", str(sd))
    f1 = sorted(os.listdir(os.path.join(work, "cam1_frames")))
    with open(os.path.join(work, "cam1_frames", f1[0]), "rb") as f:
        first = f.read()
    check("사진은 바로 디스크에 쓴다 (000001.jpg 부터, JPEG)", f1[0] == "000001.jpg" and first[:2] == b"\xff\xd8", f1[:3])
    check("시작 사진을 카메라마다 남긴다", wait(lambda: os.path.isfile(os.path.join(work, "cam1_start.jpg"))
                                    and os.path.isfile(os.path.join(work, "cam2_start.jpg")), 3))
    still = cv2.imread(os.path.join(work, "cam1_start.jpg"))
    shot = cv2.imdecode(np.frombuffer(first, np.uint8), cv2.IMREAD_COLOR)
    check("시작 사진에는 시각 글자가 없고, 영상에 들어갈 사진에는 있다", still is not None and still.shape == (120, 160, 3)
          and int(still[-30:, :, 0].max()) < 60 and int(shot[-30:, :, 0].max()) > 150,
          f"{int(still[-30:, :, 0].max())} / {int(shot[-30:, :, 0].max())}")
    check("화면의 빨간 표시가 사진에 그대로 있다 (왼쪽 위)", int(still[5, 5, 2]) > 200 and int(still[100, 150, 2]) < 60)

    arch = r.archive(rid, os.path.basename(log))            # 인쇄가 끝나면 보관 스크립트가 폴더를 만든다
    n1, n2 = r.frames(1), r.frames(2)
    res = r.rec.stop(rid, rc=0, log=log)
    cam = os.path.join(arch, "camera")
    check("끝 알림: 넣을 곳을 알려 준다", res.get("ok") and res.get("dest") == cam, str(res))
    check("바로 '정리 중' 이 된다", r.rec.state()["active"] is None)
    check("마무리가 끝난다", r.rec.wait_idle(20), str(r.rec.state()))
    check("기록 폴더의 camera/ 로 옮겼다 (찍던 폴더는 없다)", os.path.isdir(cam) and not os.path.exists(work))
    names = sorted(os.listdir(cam))
    want = ["cam1_end.jpg", "cam1_start.jpg", "cam1_timelapse.mp4", "cam1_times.csv", "cam2_end.jpg", "cam2_start.jpg",
            "cam2_timelapse.mp4", "cam2_times.csv", "camera.json", "depth_after.jpg", "depth_after.npz"]
    check("들어 있는 것: 시작·끝 사진, 영상, 시각표, 깊이, 기록", names == want, str(names))
    m = r.manifest(cam)
    check("기록: 런 번호·종류·이름·로그·종료 코드", m["run"]["id"] == rid and m["run"]["type"] == "shape"
          and m["run"]["name"] == "shape_circle" and m["run"]["source"] == "launcher" and m["run"]["log"] == log
          and m["run"]["exit_code"] == 0, str(m["run"]))
    check("기록: 시작·끝 시각, 길이, 끝난 까닭, 주기·배속", m["end_reason"] == CR.END_SIGNAL and m["duration_s"] > 0.3
          and m["started_at"] < m["ended_at"] and m["frame_period_s"] == 0.05 and m["video_fps"] == CR.VIDEO_FPS
          and m["speedup"] == 0.5, str({k: m[k] for k in ("end_reason", "duration_s", "speedup")}))
    c1, c2 = m["cameras"]["cam1"], m["cameras"]["cam2"]
    check("기록: 카메라마다 장수·영상·사진·시각표", c1["frames"] >= n1 and c2["frames"] >= n2
          and c1["video"] == "cam1_timelapse.mp4" and c1["video_frames"] == c1["frames"]
          and c1["start"] == "cam1_start.jpg" and c1["end"] == "cam1_end.jpg" and c2["times"] == "cam2_times.csv"
          and c1["first_frame_at"] <= c1["last_frame_at"], str(c1))
    check("기록: 카메라 이름·장치·크기·돌림 여부", c1["name"] == "가짜 카메라 1" and c2["name"] == "가짜 카메라 2"
          and c1["source"] == "/dev/fake0" and c1["size"] == [160, 120] and c1["rotate180"] is False, str(c1))
    with open(os.path.join(cam, "cam1_times.csv"), encoding="utf-8") as f:
        rows = f.read().splitlines()
    check("시각표: 머리줄 + 한 장에 한 줄, 지난 시간이 늘어난다", rows[0] == "frame,time,elapsed_s"
          and len(rows) - 1 == c1["frames"] and rows[1].startswith("1,")
          and float(rows[-1].split(",")[2]) > float(rows[1].split(",")[2]), str(rows[:2]))
    check("영상은 모은 사진 전부로, 초당 10장으로 만든다", sorted(r.enc_calls) == [("cam1_frames", c1["frames"], 10),
                                                                 ("cam2_frames", c2["frames"], 10)], str(r.enc_calls))
    check("파일마다 크기와 sha256 을 적는다 (기록 파일 자신만 빼고 전부)",
          sorted(f["file"] for f in m["files"]) == [n for n in names if n != "camera.json"]
          and all(CR.sha256(os.path.join(cam, f["file"])) == f["sha256"]
                  and os.path.getsize(os.path.join(cam, f["file"])) == f["bytes"] for f in m["files"]))
    saved = CD.Scene.load(os.path.join(cam, "depth_after.npz"))
    check("깊이 한 장: 끝난 직후 한 번, 원본 그대로 다시 열린다", len(r.depth_calls) == 1
          and np.array_equal(saved.depth, scene.depth) and m["depth_after"]["file"] == "depth_after.npz"
          and m["depth_after"]["preview"] == "depth_after.jpg" and 0 <= m["depth_after"]["after_end_s"] < 5
          and m["depth_after"]["camera"]["Kd"] == scene.meta["Kd"], str({k: v for k, v in m["depth_after"].items() if k != "camera"}))
    end = cv2.imread(os.path.join(cam, "cam2_end.jpg"))
    check("끝 사진도 깨끗한 사진", end is not None and int(end[-30:, :, 0].max()) < 60)
    check("끝나면 카메라를 놓는다", wait(lambda: r.svc1.status()["state"] == "꺼짐" and r.svc2.status()["state"] == "꺼짐", 5)
          and r.svc1.holds == 0 and r.svc2.holds == 0, str(r.svc1.status()))
    rec = r.rec.recent()
    check("최근 기록에 보인다 (폴더·영상·사진·깊이)", len(rec) == 1 and rec[0]["id"] == rid and rec[0]["dir"] == cam
          and rec[0]["placed"] is True and rec[0]["cams"]["1"] == {"frames": c1["frames"], "video": "cam1_timelapse.mp4",
                                                                  "start": "cam1_start.jpg", "end": "cam1_end.jpg"}
          and rec[0]["depth"] is True and "camera.json" in rec[0]["files"], str(rec))
    check("목록 번호가 바뀐다 (화면이 다시 읽는다)", r.rec.state()["rev"] == 1 and r.rec.state()["finishing"] == 0)
    check("없는 기록은 못 찾는다", r.rec.find(rec[0]["key"])["dir"] == cam and r.rec.find("없는열쇠") is None)

    print("3b. 손으로 시작")
    res = r.rec.start(label=" 손으로 짜기/1 ")
    check("이름표가 폴더 이름에 들어간다 (못 쓰는 글자는 바꾼다)",
          res.get("ok") and re.fullmatch(r"\d{8}_\d{6}_손으로_짜기_1", res["id"]) is not None
          and os.path.dirname(res["dir"]) == r.runs, str(res))
    wait(lambda: r.frames(1) >= 3, 5)
    again = r.rec.start(label="또")
    check("찍는 중에 또 시작하면 거절", again.get("ok") is False and "이미" in again["why"], str(again))
    wrong = r.rec.stop("20200101_000000")
    check("다른 번호의 끝 알림은 무시한다 (계속 찍는다)", wrong.get("ok") is False and r.rec.state()["active"] is not None,
          str(wrong))
    res2 = r.rec.stop()
    check("번호 없이 끝내면 지금 것을 끝낸다", res2.get("ok") and res2["id"] == res["id"] and res2["dest"] == res["dir"],
          str(res2))
    check("마무리", r.rec.wait_idle(20))
    m = r.manifest(res["dir"])
    check("손으로 한 것은 camera_runs 에 남는다", m["run"]["source"] == "manual" and m["run"]["label"] == "손으로_짜기_1"
          and m["end_reason"] == CR.END_MANUAL and m["run"]["exit_code"] is None
          and os.path.isfile(os.path.join(res["dir"], "cam1_timelapse.mp4")), str(m["run"]))
    rec = r.rec.recent()
    check("최근 기록은 새것부터", [x["id"] for x in rec] == [res["id"], rid] and rec[0]["placed"] is False, str(rec))
    check("찍는 중인 것이 없을 때 끝내면 그렇다고 말한다", r.rec.stop().get("ok") is False)
    r.close()


def test_service(tmp, scene):
    print("3c. 카메라 서비스: 켜 두기, 기다리지 않고 한 장, 깨끗한 한 장")
    w = World()
    svc = CW.CameraService(opener=w.opener, fps=50, idle_release_s=0.3, retry_s=0.2, snap_dir=os.path.join(tmp, "s"))
    check("꺼져 있을 때 grab 은 카메라를 켜지 않고 (없음, 번호)", svc.grab()[0] is None and w.opens == 0)
    svc.hold(1)
    check("켜 두라고 하면 보는 사람 없이 켜진다", wait(lambda: svc.grab()[0] is not None, 5) and svc.status()["viewers"] == 0)
    time.sleep(0.6)                                         # 보는 사람이 없을 때 놓는 시간(0.3초)이 지나도
    check("켜 둔 동안에는 안 놓는다", svc.status()["live"] and w.releases == 0)
    jpeg, seq = svc.grab()
    check("grab: JPEG 과 화면 번호, 번호는 늘어난다", jpeg[:2] == b"\xff\xd8" and wait(lambda: svc.grab()[1] > seq, 2))
    a = svc.still()
    check("still: 깨끗한 화면 배열 (글자 없음)", a is not None and a.shape == (120, 160, 3) and int(a[-30:, :, 0].max()) < 60)
    check("다 쓰면 큰 배열을 들고 있지 않는다", svc.clean is None and svc.clean_want == 0)
    svc.rotate180 = True
    b = svc.still()
    check("still 에도 180° 돌리기가 적용된다 (표시가 오른쪽 아래로)", b is not None and int(b[-5, -5, 2]) > 200
          and int(b[5, 5, 2]) < 60)
    svc.rotate180 = False
    svc.hold(-1)
    svc.hold(-1)                                            # 한 번 더 내려도 0 아래로 안 간다
    check("그만 켜 두면 놓는다 (0 아래로는 안 내려간다)", svc.holds == 0 and wait(lambda: svc.status()["state"] == "꺼짐", 5))
    w.available = False
    t = time.monotonic()
    none = svc.still(timeout=5.0)
    check("카메라를 못 열면 still 은 끝까지 안 기다리고 None", none is None and time.monotonic() - t < 2.0,
          f"{time.monotonic() - t:.2f}s")
    w.available = True
    meas = CW.Measure(svc, capturer=lambda: scene, save_root=os.path.join(tmp, "m"))
    check("깊이 한 장(capture_scene): 장면을 돌려주고 화면의 재기는 그대로", meas.capture_scene() is scene
          and meas.scene is None and not meas.busy.locked())
    meas.busy.acquire()
    t = time.monotonic()
    try:
        meas.capture_scene(wait_s=0.3)
        got = None
    except CW.MeasureBusy as exc:
        got = str(exc)
    meas.busy.release()
    check("다른 기기가 재는 중이면 기다리다 그만둔다", got is not None and "재는 중" in got and 0.25 < time.monotonic() - t < 2)

    def broken():
        raise CD.DepthError("시험용 실패")
    meas2 = CW.Measure(svc, capturer=broken, save_root=os.path.join(tmp, "m"))
    try:
        meas2.capture_scene()
        got = None
    except CD.DepthError as exc:
        got = str(exc)
    check("깊이를 못 찍어도 자물쇠를 풀고 실시간 카메라를 다시 연다", got == "시험용 실패" and not meas2.busy.locked()
          and svc.paused is None and svc.latest()[0] is not None)
    svc.close()


def test_edges(tmp, scene):
    print("4. 곁가지")
    r = Rig(tmp, "nocam2", scene, cam2=False)
    res = r.rec.start("20261214_110000", rtype="stacking", name="stacking", source="launcher")
    check("둘째 카메라가 없어도 재는 카메라는 찍는다", wait(lambda: r.frames(1) >= 5, 5) and r.frames(2) == 0)
    time.sleep(1.1)                                         # 시작 사진을 기다리는 시간(1초)이 지난다
    r.rec.stop("20261214_110000", rc=1)
    check("마무리", r.rec.wait_idle(20))
    m = r.manifest(res["dir"])
    check("기록 폴더가 없으면 camera_runs 에 그대로 둔다", os.path.isdir(res["dir"]) and r.rec.recent()[0]["placed"] is False)
    check("없는 카메라는 0장, 까닭을 적는다", m["cameras"]["cam2"] == {"frames": 0}
          and any("cam2 시작 사진 없음" in n and "안 보입니다" in n for n in m["notes"])
          and any("cam2 끝 사진 없음" in n for n in m["notes"]), str(m["notes"]))
    check("있는 카메라의 것은 다 있다", m["cameras"]["cam1"]["video"] == "cam1_timelapse.mp4"
          and m["run"]["exit_code"] == 1 and m["depth_after"]["file"] == "depth_after.npz")
    r.close()

    r = Rig(tmp, "off", scene)
    r.on = False
    res = r.rec.start("20261214_111000", source="launcher")
    check("자동 찍기가 꺼져 있으면 대시보드의 시작 알림을 무시한다 (폴더도 안 만든다)", res.get("ok") is False
          and res.get("off") is True and not os.path.exists(os.path.join(r.runs, "20261214_111000"))
          and r.w1.opens == 0 and r.rec.state()["enabled"] is False, str(res))
    res = r.rec.start(label="꺼져도")
    check("꺼져 있어도 손으로는 찍는다", res.get("ok") is True)
    r.on = True
    r.alive.add(1)
    res_b = r.rec.start("20261214_111500", name="stl_full", source="launcher", pid=1)
    check("대시보드 인쇄가 시작되면 손으로 찍던 것은 끝내고 새로 찍는다", res_b.get("ok")
          and r.rec.state()["active"]["id"] == "20261214_111500", str(r.rec.state()))
    twice = r.rec.start("20261214_111500", name="stl_full", source="launcher", pid=1)
    check("같은 알림이 두 번 와도 하나만 찍는다", twice.get("again") is True and twice["dir"] == res_b["dir"]
          and not os.path.exists(res_b["dir"] + "_n2"), str(twice))
    wait(lambda: r.frames(1) >= 3, 5)
    r.alive.discard(1)                                      # 터미널을 닫았다: 끝 알림이 안 온다
    check("그 셸이 사라지면 스스로 마무리한다", r.rec.wait_idle(20) and r.rec.state()["active"] is None)
    by = {x["id"]: x for x in r.rec.recent()}
    check("까닭이 남는다: 다음 인쇄가 시작됨 / 터미널이 닫힘", by[res["id"]]["reason"] == CR.END_REPLACED
          and by["20261214_111500"]["reason"] == CR.END_GONE, str({k: v["reason"] for k, v in by.items()}))
    check("다음 인쇄에 밀려 끝난 것은 깊이를 안 찍는다 (로봇이 이미 움직인다)", len(r.depth_calls) == 1
          and r.manifest(res["dir"])["depth_after"] is None
          and r.manifest(res_b["dir"])["depth_after"]["file"] == "depth_after.npz", str(len(r.depth_calls)))
    check("카메라는 한 번만 켰다 놓는다 (찍기가 이어져도)", r.svc1.holds == 0 and r.svc2.holds == 0)
    opens = r.w1.opens
    late = r.rec.start("20261214_111800", name="shape_circle", source="launcher", pid=77)   # 77: 이미 사라진 셸
    check("인쇄가 이미 끝난 뒤에 온 시작 알림은 안 받는다 (폴더도 안 만들고 카메라도 안 켠다)", late.get("ok") is False
          and "이미 끝나" in late.get("why", "") and not os.path.exists(os.path.join(r.runs, "20261214_111800"))
          and r.rec.state()["active"] is None and r.svc1.holds == 0 and r.w1.opens == opens
          and r.rec.state()["problem"]["id"] == "20261214_111800", str(late))
    r.close()

    r = Rig(tmp, "long", scene, max_run_s=0.4)
    res = r.rec.start(label="길다")
    check("너무 길면 스스로 끊는다", r.rec.wait_idle(20) and r.manifest(res["dir"])["end_reason"] == CR.END_TOO_LONG
          and 0.3 < r.manifest(res["dir"])["duration_s"] < 3)
    r.close()

    r = Rig(tmp, "disk", scene, min_free=10 ** 18)
    res = r.rec.start("20261214_112000", source="launcher")
    st = r.rec.state()
    check("디스크 여유가 부족하면 시작하지 않고 까닭을 화면에 남긴다", res.get("ok") is False and "디스크" in res["why"]
          and st["problem"]["id"] == "20261214_112000" and "디스크" in st["problem"]["why"]
          and not os.path.exists(os.path.join(r.runs, "20261214_112000")) and r.w1.opens == 0, str(st))
    r.rec.min_free = 0
    ok = r.rec.start(label="자리가 생김")
    check("다음에 잘 찍기 시작하면 그 까닭은 지운다", ok.get("ok") and r.rec.state()["problem"] is None)
    r.rec.stop()
    r.rec.wait_idle(20)
    r.close()

    r = Rig(tmp, "encfail", scene, encoder=lambda d, o, f: {"ok": False, "why": "시험용 실패"})
    res = r.rec.start(label="영상실패")
    wait(lambda: r.frames(1) >= 4, 5)
    r.rec.stop()
    check("마무리", r.rec.wait_idle(20))
    m = r.manifest(res["dir"])
    c1 = m["cameras"]["cam1"]
    check("영상을 못 만들면 사진을 그대로 두고 까닭을 적는다", "video" not in c1 and c1["frames_dir"] == "cam1_frames"
          and c1["video_error"] == "시험용 실패" and len(os.listdir(os.path.join(res["dir"], "cam1_frames"))) == c1["frames"]
          and any("영상을 못 만듦" in n for n in m["notes"]), str(c1))
    r.close()

    def boom():
        raise CD.DepthError("카메라가 안 보입니다 (USB 연결 확인)")
    r = Rig(tmp, "depthfail", scene, depth=boom)
    res = r.rec.start(label="깊이실패")
    wait(lambda: r.frames(1) >= 3, 5)
    r.rec.stop()
    check("마무리", r.rec.wait_idle(20))
    m = r.manifest(res["dir"])
    check("깊이를 못 찍어도 나머지는 남긴다", m["depth_after"] == {"error": "카메라가 안 보입니다 (USB 연결 확인)"}
          and m["cameras"]["cam1"]["video"] == "cam1_timelapse.mp4" and not os.path.exists(os.path.join(res["dir"], "depth_after.npz"))
          and any("깊이를 못 찍음" in n for n in m["notes"]), str(m["depth_after"]))
    r.close()

    r = Rig(tmp, "nodepth", scene, depth=None)
    res = r.rec.start(label="깊이없이")
    wait(lambda: r.frames(1) >= 2, 5)
    r.rec.stop()
    r.rec.wait_idle(20)
    check("깊이 찍는 함수가 없으면 안 찍는다", r.manifest(res["dir"])["depth_after"] is None)
    r.close()

    print("4b. 끝 알림이 늦게 온다 (화면에서 먼저 끝냈다)")
    r = Rig(tmp, "late", scene)
    rid, log = "20261214_113000", "/x/run_logs/stl_test_20261214_113000.txt"
    r.alive.add(9)
    res = r.rec.start(rid, rtype="stl_test", name="stl_test", source="launcher", pid=9, log=log)
    wait(lambda: r.frames(1) >= 3, 5)
    r.rec.stop()                                            # 화면의 [그만 찍기]
    check("마무리 (기록 폴더가 아직 없어 camera_runs 에 있다)", r.rec.wait_idle(20) and os.path.isdir(res["dir"])
          and r.rec.recent()[0]["placed"] is False)
    arch = r.archive(rid, os.path.basename(log))
    rev = r.rec.state()["rev"]
    late = r.rec.stop(rid, rc=0, log=log)
    cam = os.path.join(arch, "camera")
    check("늦게 온 끝 알림: 기록 폴더로 옮기기만 한다", late.get("ok") and late.get("late") and late["dest"] == cam
          and os.path.isfile(os.path.join(cam, "camera.json")) and not os.path.exists(res["dir"]), str(late))
    rec = r.rec.recent()
    check("최근 기록에는 한 번만, 새 자리로 보인다", len(rec) == 1 and rec[0]["dir"] == cam and rec[0]["placed"] is True
          and r.rec.state()["rev"] == rev + 1, str(rec))
    check("한 번 더 와도 그대로다", r.rec.stop(rid, rc=0, log=log).get("ok") and os.path.isdir(cam)
          and len(r.rec.recent()) == 1)
    r.close()

    gate = threading.Event()
    calls = []
    slow = fake_encoder(calls)

    def waiting(d, o, f):
        gate.wait(10)
        return slow(d, o, f)
    r = Rig(tmp, "late2", scene, encoder=waiting)
    rid, log = "20261214_114000", "/x/run_logs/stacking_20261214_114000.txt"
    r.alive.add(9)
    res = r.rec.start(rid, rtype="stacking", name="stacking", source="launcher", pid=9, log=None)
    wait(lambda: r.frames(1) >= 3, 5)
    r.rec.stop()
    wait(lambda: r.rec.state()["finishing"] == 1 and r.svc1.holds == 0, 5)
    arch = r.archive(rid, os.path.basename(log))
    late = r.rec.stop(rid, rc=0, log=log)                   # 아직 영상을 만드는 중에 끝 알림이 온다
    check("마무리 중에 온 끝 알림: 받아 두고 기다리게 하지 않는다", late.get("ok") and late.get("late")
          and late["dest"] == os.path.join(arch, "camera") and r.rec.state()["finishing"] == 1, str(late))
    gate.set()
    check("마무리가 끝나면 알아서 기록 폴더로 옮긴다", r.rec.wait_idle(20)
          and os.path.isfile(os.path.join(arch, "camera", "cam1_timelapse.mp4")) and not os.path.exists(res["dir"]))
    r.close()

    print("4b2. 앞 인쇄의 영상을 만드는 중에 다음 인쇄가 끝난다")
    gate = threading.Event()
    calls = []
    slow = fake_encoder(calls)

    def waiting2(d, o, f):
        gate.wait(15)
        return slow(d, o, f)
    r = Rig(tmp, "queue", scene, encoder=waiting2)
    first = r.rec.start(label="앞")
    wait(lambda: r.frames(1) >= 3, 5)
    r.rec.stop()
    wait(lambda: len(r.depth_calls) == 1 and r.svc1.holds == 0, 5)       # 앞의 것: 영상 만들기에서 멈춰 있다
    second = r.rec.start(label="뒤")
    check("앞의 것이 정리 중이어도 다음 것을 찍는다", second.get("ok") and wait(lambda: r.frames(1) >= 3, 5)
          and r.rec.state()["finishing"] == 1, str(r.rec.state()))
    r.rec.stop()
    check("끝 사진과 깊이는 바로 찍는다 (앞의 영상을 기다리지 않는다)",
          wait(lambda: os.path.isfile(os.path.join(second["dir"], "cam1_end.jpg")) and len(r.depth_calls) == 2
               and os.path.isfile(os.path.join(second["dir"], "depth_after.npz")), 5)
          and r.rec.state()["finishing"] == 2 and not calls, f"{len(r.depth_calls)} {r.rec.state()}")
    check("카메라도 바로 놓는다", wait(lambda: r.svc1.holds == 0 and r.svc1.status()["state"] == "꺼짐", 5))
    gate.set()
    check("영상은 차례로 만들어 둘 다 마무리된다", r.rec.wait_idle(20)
          and os.path.isfile(os.path.join(first["dir"], "cam1_timelapse.mp4"))
          and os.path.isfile(os.path.join(second["dir"], "cam1_timelapse.mp4"))
          and [c[0] for c in calls] == ["cam1_frames", "cam2_frames"] * 2, str(calls))
    r.close()

    print("4c. 같은 번호의 기록 폴더가 둘이거나 이미 차 있을 때")
    r = Rig(tmp, "pick", scene)
    rid, log = "20261214_115000", "/x/run_logs/shape_star_20261214_115000.txt"
    other = r.archive(rid, "stacking_20261214_115000.txt")  # 같은 초에 난 다른 런의 폴더 (로그 이름이 다르다)
    mine = r.archive(rid + "_01", os.path.basename(log))
    res = r.rec.start(rid, name="shape_star", source="launcher", log=log)
    wait(lambda: r.frames(1) >= 2, 5)
    r.rec.stop(rid, rc=0, log=log)
    r.rec.wait_idle(20)
    check("로그 파일 이름이 맞는 폴더에 넣는다", os.path.isdir(os.path.join(mine, "camera"))
          and not os.path.exists(os.path.join(other, "camera")))
    res = r.rec.start(rid, name="shape_star", source="launcher", log=log)      # 같은 번호로 한 번 더 (있을 수 없지만)
    wait(lambda: r.frames(1) >= 2, 5)
    r.rec.stop(rid, rc=0, log=log)
    r.rec.wait_idle(20)
    check("이미 camera/ 가 있으면 덮지 않고 camera_runs 에 둔다", os.path.isfile(os.path.join(res["dir"], "camera.json"))
          and r.rec.recent()[0]["placed"] is False and r.rec.recent()[0]["dir"] == res["dir"])
    r.close()


def test_recover(tmp, scene):
    print("5. 찍는 도중에 서버가 꺼졌다 다시 뜸")
    r = Rig(tmp, "crash", scene)
    rid, log = "20261214_120000", "/x/run_logs/stacking_20261214_120000.txt"
    d = os.path.join(r.runs, rid)
    os.makedirs(os.path.join(d, "cam1_frames"))
    with open(os.path.join(d, "cam1_times.csv"), "w", encoding="utf-8") as f:
        f.write("frame,time,elapsed_s\n")
        for i in range(1, 6):
            with open(os.path.join(d, "cam1_frames", f"{i:06d}.jpg"), "wb") as g:
                g.write(jpeg_bytes())
            f.write(f"{i},2026-12-14T12:00:0{i}.000+09:00,{i}.000\n")
    with open(os.path.join(d, "cam1_start.jpg"), "wb") as f:
        f.write(jpeg_bytes())
    CR.Recorder._write_json(os.path.join(d, CR.STATE), {
        "id": rid, "key": rid + "-abc123", "type": "stacking", "name": "stacking", "source": "launcher", "label": "",
        "pid": 31337, "log": log, "started_at": "2026-12-14T12:00:00.000+09:00", "started_epoch": time.time() - 60,
        "status": "recording"})
    os.makedirs(os.path.join(r.runs, "깨진것"))
    with open(os.path.join(r.runs, "깨진것", CR.STATE), "w", encoding="utf-8") as f:
        f.write("{깨짐")
    arch = r.archive(rid, os.path.basename(log))            # 인쇄는 끝까지 갔고 보관도 됐다
    check("찍다 만 기록을 찾는다 (깨진 표시는 건너뛴다)", r.rec.recover() == 1)
    check("마무리", r.rec.wait_idle(20))
    cam = os.path.join(arch, "camera")
    m = r.manifest(cam) if os.path.isdir(cam) else {}
    check("찍어 둔 사진으로 영상을 만들어 기록 폴더로 옮긴다", os.path.isfile(os.path.join(cam, "cam1_timelapse.mp4"))
          and not os.path.exists(d) and m.get("end_reason") == CR.END_CRASH, str(sorted(os.listdir(arch))))
    c1 = m["cameras"]["cam1"]
    check("기록: 장수와 첫·끝 사진 시각, 열쇠는 그대로", c1["frames"] == 5 and c1["video_frames"] == 5
          and c1["first_frame_at"].startswith("2026-12-14T12:00:01") and c1["last_frame_at"].startswith("2026-12-14T12:00:05")
          and m["run"]["key"] == rid + "-abc123" and m["started_at"] == "2026-12-14T12:00:00.000+09:00"
          and 50 < m["duration_s"] < 70, str(c1))
    check("그때 찍어 둔 시작 사진은 남고 기록에도 적힌다, 끝 사진·깊이는 없다 (지금 찍으면 다른 장면이다)",
          os.path.isfile(os.path.join(cam, "cam1_start.jpg")) and c1.get("start") == "cam1_start.jpg"
          and "end" not in c1 and not os.path.exists(os.path.join(cam, "cam1_end.jpg"))
          and m["depth_after"] is None and not r.depth_calls, str(c1))
    check("카메라는 건드리지 않는다", r.w1.opens == 0 and r.w2.opens == 0 and r.svc1.holds == 0)
    check("찍는 중 표시는 지운다 (다시 띄워도 또 하지 않는다)", not os.path.exists(os.path.join(cam, CR.STATE))
          and r.rec.recover() == 0)
    check("최근 기록에 보인다", r.rec.recent()[0]["key"] == rid + "-abc123" and r.rec.recent()[0]["reason"] == CR.END_CRASH)

    rid2 = "20261214_121000"                                # 영상까지 만든 뒤(사진 폴더를 지운 뒤) 기록을 쓰기 전에 꺼졌다
    d2 = os.path.join(r.runs, rid2)
    os.makedirs(d2)
    with open(os.path.join(d2, "cam1_timelapse.mp4"), "wb") as f:
        f.write(b"already encoded")
    CR.Recorder._write_json(os.path.join(d2, CR.STATE), {"id": rid2, "source": "manual", "label": "중간",
                                                         "started_epoch": time.time() - 30, "status": "recording"})
    check("마무리 도중에 꺼진 기록도 되살린다", r.rec.recover() == 1 and r.rec.wait_idle(20))
    m2 = r.manifest(d2)
    check("이미 만든 영상은 그대로 두고 기록에 적는다", m2["cameras"]["cam1"] == {"frames": 0, "video": "cam1_timelapse.mp4"}
          and [f["file"] for f in m2["files"]] == ["cam1_timelapse.mp4"] and m2["end_reason"] == CR.END_CRASH
          and not r.enc_calls[2:], str(m2["cameras"]))
    r.close()


def test_http(tmp, scene):
    print("6. HTTP")
    r = Rig(tmp, "http", scene)
    conf, taken = os.path.join(tmp, "http_conf.json"), []

    def fake_capture():
        taken.append(r.svc1.status()["state"])              # 찍는 순간 실시간 카메라는 놓여 있어야 한다
        time.sleep(0.2)
        return scene
    meas = CW.Measure(r.svc1, capturer=fake_capture, save_root=os.path.join(tmp, "http_measure"))
    rec = CR.Recorder({1: r.svc1, 2: r.svc2}, depth=meas.capture_scene, runs_dir=r.runs, archive_dir=r.arch,
                      period=0.05, encoder=fake_encoder([]), enabled=lambda: CW.load_settings(conf)["auto_capture"],
                      still_wait_s=1.0, min_free=0)
    httpd, _ = CW.make_server(r.svc1, KEY, host="127.0.0.1", port=0, measure=meas, settings_path=conf, svc2=r.svc2,
                              find2=lambda: [("/dev/fake2", "가짜 둘째")], recorder=rec)
    port = httpd.server_address[1]
    base = f"http://127.0.0.1:{port}"
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    status = lambda: json.loads(get(base + "/status")[1])  # noqa: E731
    try:
        s = status()
        check("상태에 자동 찍기가 보인다 (켜짐, 쉬는 중)", s["run"] == {"enabled": True, "active": None, "finishing": 0,
                                                       "rev": 0, "problem": None}, str(s.get("run")))
        check("상태만 봐서는 카메라를 안 켠다", r.w1.opens == 0)
        check("최근 기록이 없으면 빈 목록", json.loads(get(base + "/run/list")[1]) == {"runs": []})
        check("열쇠가 없으면 시작·끝·목록 다 401", post(base + "/run/start", {}, key="wrong1")[0] == 401
              and post(base + "/run/stop", {}, key="wrong1")[0] == 401 and get(base + "/run/list", key="wrong1")[0] == 401
              and get(base + "/run/file?key=a&name=b", key="wrong1")[0] == 401)
        page = get(base + "/")[1].decode("utf-8")
        ids = set(re.findall(r'id="([A-Za-z0-9_]+)"', page))
        used = set(re.findall(r"\$\('([A-Za-z0-9_]+)'\)", page))
        check("화면에 자동 찍기 카드가 있고, 스크립트가 찾는 요소가 다 있다", {"rcard", "rstate", "rauto", "rstart", "rstop",
                                                           "rlabel", "rlist", "rwarn"} <= ids and used <= ids,
              str(sorted(used - ids)))

        code, j = post(base + "/run/start", {"label": "화면에서", "id": "../../x", "pid": 1, "log": "/etc/passwd"})
        check("화면에서 시작 (번호·셸·로그는 화면에서 못 정한다)", code == 200 and j["ok"] and j["run"]["active"]["source"] == "manual"
              and re.fullmatch(r"\d{8}_\d{6}_화면에서", j["id"]) is not None and os.path.dirname(j["dir"]) == r.runs, str(j))
        first = j
        code, j = post(base + "/run/start", {"label": "또"})
        check("찍는 중에 또 누르면 409 + 까닭 + 지금 상태", code == 409 and "이미" in j["error"]
              and j["run"]["active"]["id"] == first["id"], str(j))
        check("상태에 장수가 늘어난다", wait(lambda: status()["run"]["active"]["frames"].get("1", 0) >= 5, 5))
        check("찍는 동안 보는 기기 수는 0 (화면에 헷갈리게 안 보인다)", status()["viewers"] == 0)
        opens = r.w1.opens
        code, j = post(base + "/run/stop", {})
        check("끝내기", code == 200 and j["ok"] and j["dest"] == first["dir"] and j["run"]["active"] is None, str(j))
        check("마무리가 끝나면 상태가 쉬는 중으로", wait(lambda: status()["run"]["finishing"] == 0, 20)
              and status()["run"]["rev"] == 1)
        check("깊이를 찍는 동안 재는 카메라를 놓는다", taken == [CW.MEASURE_MSG] and r.w1.releases >= 1, str(taken))
        check("화면의 [깊이로 재기] 장면은 건드리지 않는다", meas.scene is None and meas.id is None)
        check("찍은 뒤 카메라는 다시 열 수 있다", wait(lambda: r.svc1.status()["state"] == "꺼짐", 5)
              and get(base + "/snapshot.jpg")[0] == 200 and r.w1.opens > opens)
        code, j = post(base + "/run/stop", {})
        check("찍는 중이 아닐 때 끝내면 409", code == 409 and "없습니다" in j["error"], str(j))

        runs = json.loads(get(base + "/run/list")[1])["runs"]
        check("최근 기록: 이름표·길이·폴더·카메라별 파일", len(runs) == 1 and runs[0]["label"] == "화면에서"
              and runs[0]["dir"] == first["dir"] and runs[0]["cams"]["2"]["video"] == "cam2_timelapse.mp4"
              and runs[0]["depth"] is True and runs[0]["note"] == "" and runs[0]["duration_s"] > 0, str(runs))
        k = urllib.parse.quote(runs[0]["key"])            # 이름표가 한글이면 열쇠에도 한글이 있다
        with open(os.path.join(first["dir"], "cam1_timelapse.mp4"), "rb") as f:
            video = f.read()
        code, body, ctype = get(base + f"/run/file?key={k}&name=cam1_timelapse.mp4")
        check("영상 받기", code == 200 and body == video and ctype == "video/mp4", f"{code} {ctype}")
        code, body, hd = get_range(base + f"/run/file?key={k}&name=cam1_timelapse.mp4", "bytes=5-9")
        check("일부만 받기 (휴대폰이 영상을 틀 때)", code == 206 and body == video[5:10]
              and hd.get("Content-Range") == f"bytes 5-9/{len(video)}" and hd.get("Accept-Ranges") == "bytes", str(hd))
        code, body, hd = get_range(base + f"/run/file?key={k}&name=cam1_timelapse.mp4", "bytes=-4")
        check("끝에서 몇 바이트", code == 206 and body == video[-4:])
        code, body, hd = get_range(base + f"/run/file?key={k}&name=cam1_timelapse.mp4", "bytes=3-")
        check("어디부터 끝까지", code == 206 and body == video[3:])
        code, body, hd = get_range(base + f"/run/file?key={k}&name=cam1_timelapse.mp4", "bytes=999999-")
        check("범위가 파일 밖이면 416", code == 416 and hd.get("Content-Range") == f"bytes */{len(video)}", str(code))
        code, body, ctype = get(base + f"/run/file?key={k}&name=cam2_start.jpg")
        check("사진 받기", code == 200 and body[:2] == b"\xff\xd8" and ctype == "image/jpeg")
        code, body, ctype = get(base + f"/run/file?key={k}&name=camera.json")
        check("기록 파일 받기", code == 200 and json.loads(body)["run"]["label"] == "화면에서")
        with open(os.path.join(r.runs, "secret.txt"), "w", encoding="utf-8") as f:
            f.write("밖의 파일")
        check("목록에 없는 이름·폴더 밖·없는 열쇠는 404",
              get(base + f"/run/file?key={k}&name=..%2Fsecret.txt")[0] == 404
              and get(base + f"/run/file?key={k}&name=..%2F{CR.INDEX}")[0] == 404
              and get(base + f"/run/file?key={k}&name=state.json")[0] == 404
              and get(base + f"/run/file?key={k}")[0] == 404
              and get(base + "/run/file?key=nope&name=camera.json")[0] == 404)

        print("6b. 대시보드의 알림 (source=launcher), 켜고 끄기")
        rid, log = "20261214_130000", "/x/run_logs/shape_hexagon_20261214_130000.txt"
        code, j = post(base + "/run/start", {"source": "launcher", "id": rid, "type": "shape", "name": "shape_hexagon",
                                            "pid": os.getpid(), "log": log})
        check("시작 알림", code == 200 and j["ok"] and j["id"] == rid and j["run"]["active"]["name"] == "shape_hexagon"
              and j["run"]["active"]["source"] == "launcher", str(j))
        wait(lambda: status()["run"]["active"]["frames"].get("1", 0) >= 3, 5)
        arch = r.archive(rid, os.path.basename(log))
        code, j = post(base + "/run/stop", {"id": rid, "rc": 0, "log": log})
        check("끝 알림: 기록 폴더의 camera/ 로 간다고 알려 준다", code == 200 and j["dest"] == os.path.join(arch, "camera"), str(j))
        check("마무리", wait(lambda: status()["run"]["finishing"] == 0, 20)
              and os.path.isfile(os.path.join(arch, "camera", "camera.json")))
        runs = json.loads(get(base + "/run/list")[1])["runs"]
        check("최근 기록 맨 위에 그 인쇄", runs[0]["id"] == rid and runs[0]["name"] == "shape_hexagon"
              and runs[0]["dir"] == os.path.join(arch, "camera") and len(runs) == 2, str(runs[0]))
        check("옮긴 뒤에도 파일을 받는다",
              get(base + f"/run/file?key={urllib.parse.quote(runs[0]['key'])}&name=cam1_end.jpg")[0] == 200)

        CW.save_settings({"rotate180": True, "rotate180_2": True, "auto_capture": True}, conf)
        code, j = post(base + "/run/auto", {"on": False})
        check("자동 찍기 끄기: 설정 파일에 남고 다른 설정은 그대로", code == 200 and j == {
            "enabled": False, "kept": True, "run": dict(status()["run"], enabled=False)}
            and CW.load_settings(conf) == {"rotate180": True, "rotate180_2": True, "auto_capture": False}, str(j))
        code, j = post(base + "/run/start", {"source": "launcher", "id": "20261214_131000"})
        check("꺼져 있으면 대시보드의 알림은 409 (off 표시), 안 찍는다", code == 409 and j.get("off") is True
              and j["run"]["active"] is None, str(j))
        code, j = post(base + "/run/start", {})
        check("꺼져 있어도 화면에서는 찍는다", code == 200 and j["ok"])
        post(base + "/run/stop", {})
        wait(lambda: status()["run"]["finishing"] == 0, 20)
        check("on 이 참·거짓이 아니면 400", post(base + "/run/auto", {"on": "yes"})[0] == 400)
        code, j = post(base + "/run/auto", {"on": True})
        check("다시 켜기", code == 200 and j["enabled"] is True and CW.load_settings(conf)["auto_capture"] is True
              and status()["run"]["enabled"] is True)
        code, j = post(base + "/rotate", {"on": False, "cam": 1})
        check("화면 돌리기를 바꿔도 자동 찍기 설정은 그대로", code == 200
              and CW.load_settings(conf) == {"rotate180": False, "rotate180_2": True, "auto_capture": True})
    finally:
        httpd.shutdown()

    httpd, _ = CW.make_server(r.svc1, KEY, host="127.0.0.1", port=0)
    base2 = f"http://127.0.0.1:{httpd.server_address[1]}"
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    check("녹화기 없이 띄우면 상태의 run 은 없고 주소는 404", json.loads(get(base2 + "/status")[1])["run"] is None
          and get(base2 + "/run/list")[0] == 404 and post(base2 + "/run/start", {})[0] == 404
          and post(base2 + "/run/auto", {"on": True})[0] == 404)
    httpd.shutdown()
    return r, rec, conf, meas


def run_hook(argv):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        code = CR.main(argv)
    return code, out.getvalue().strip()


def test_hook(tmp, scene, r, rec, conf):
    print("7. 알림 도구 (camera_run.py start / stop)")
    keyfile = os.path.join(tmp, "hook_key")
    with open(keyfile, "w", encoding="utf-8") as f:
        f.write(KEY + "\n")
    saved = (CR.KEY_FILE, CR.SETTINGS_FILE, CR.SERVER, CR.LOG_FILE)
    httpd, _ = CW.make_server(r.svc1, KEY, host="127.0.0.1", port=0, settings_path=conf, svc2=r.svc2, recorder=rec)
    port = str(httpd.server_address[1])
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    try:
        CR.KEY_FILE, CR.SETTINGS_FILE, CR.LOG_FILE = keyfile, conf, os.path.join(tmp, "spawn.log")   # 진짜 로그에 안 쓴다
        rid, log = "20261214_140000", "/x/run_logs/shape_star_20261214_140000.txt"
        code, out = run_hook(["start", "--id", rid, "--type", "shape", "--name", "shape_star", "--log", log,
                              "--pid", str(os.getpid()), "--port", port, "--no-spawn"])
        a = rec.state()["active"]
        check("시작 알림: 서버가 찍기 시작한다", code == 0 and out.startswith("[camera] 찍기 시작: ") and a is not None
              and a["id"] == rid and a["name"] == "shape_star" and a["source"] == "launcher", f"{out} / {a}")
        wait(lambda: (rec.state()["active"] or {}).get("frames", {}).get("1", 0) >= 3, 5)
        arch = r.archive(rid, os.path.basename(log))
        code, out = run_hook(["stop", "--id", rid, "--rc", "0", "--log", log, "--port", port])
        check("끝 알림: 넣는 곳을 한 줄로 알려 준다", code == 0
              and out == f"[camera] 사진·영상을 정리해 넣는 중 (1~2분): {os.path.join(arch, 'camera')}", out)
        check("마무리", rec.wait_idle(20) and r.manifest(os.path.join(arch, "camera"))["run"]["exit_code"] == 0)
        code, out = run_hook(["stop", "--id", "20200101_000000", "--rc", "0", "--port", port])
        check("찍은 적 없는 번호의 끝 알림: 까닭 한 줄, 0 으로 끝남", code == 0 and "찍은 것이 없습니다" in out, out)

        with open(keyfile, "w", encoding="utf-8") as f:
            f.write("wrongkey")
        code, out = run_hook(["start", "--id", "20261214_141000", "--port", port, "--no-spawn"])
        check("열쇠가 틀리면 까닭 한 줄, 0 으로 끝남, 안 찍는다", code == 0 and "열쇠가 틀립니다" in out
              and rec.state()["active"] is None, out)
        with open(keyfile, "w", encoding="utf-8") as f:
            f.write(KEY)

        cur = CW.load_settings(conf)
        CW.save_settings(dict(cur, auto_capture=False), conf)
        code, out = run_hook(["start", "--id", "20261214_142000", "--port", port, "--no-spawn"])
        check("자동 찍기가 꺼져 있으면 시작 알림은 아무 말 없이 넘어간다", code == 0 and out == ""
              and rec.state()["active"] is None, out)
        code, out = run_hook(["stop", "--id", "20261214_142000", "--rc", "0", "--port", port])
        check("꺼져 있으면 끝 알림도 조용하다", code == 0 and out == "", out)
        CW.save_settings(dict(cur, auto_capture=True), conf)
    finally:
        httpd.shutdown()
        httpd.server_close()
    try:
        code, out = run_hook(["start", "--id", "20261214_143000", "--port", port, "--no-spawn"])
        check("서버가 꺼져 있으면 (띄우지 말라고 했을 때) 까닭 한 줄, 0 으로 끝남", code == 0 and "꺼져 있어" in out, out)
        code, out = run_hook(["stop", "--id", "20261214_143000", "--rc", "0", "--port", port])
        check("서버가 꺼져 있을 때의 끝 알림도 0 으로 끝남", code == 0 and "꺼져 있어" in out, out)
        CR.SERVER = os.path.join(tmp, "no_such_server.py")
        t = time.monotonic()
        ok = CR.spawn_server(int(port), wait_s=0.6)
        check("서버를 못 띄우면 기다리다 포기한다 (안 멈춘다, 까닭은 로그에)", ok is False and time.monotonic() - t < 3
              and wait(lambda: "no_such_server.py" in open(os.path.join(tmp, "spawn.log")).read(), 3))
    finally:
        CR.KEY_FILE, CR.SETTINGS_FILE, CR.SERVER, CR.LOG_FILE = saved
    cli = subprocess.run([sys.executable, os.path.abspath(CR.__file__), "stop", "--id", "x", "--port", port],
                         capture_output=True, text=True, timeout=20)
    check("진짜 프로세스로 불러도 0 으로 끝난다", cli.returncode == 0, cli.stderr[-200:])
    bad = subprocess.run([sys.executable, os.path.abspath(CR.__file__), "start"], capture_output=True, text=True, timeout=20)
    check("번호 없이 부르면 사용법 오류 (인쇄 쪽 종료 코드와는 무관: 감싸기가 무시한다)", bad.returncode == 2)


HOOK_STUB = r'''#!/usr/bin/env python3
import os, sys, time
what = sys.argv[1]
args = sys.argv[2:]
extra = ""
if "--pid" in args:
    pid = args[args.index("--pid") + 1]
    try:
        extra = " comm=" + open("/proc/%s/comm" % pid).read().strip()
    except OSError:
        extra = " comm=?"
with open(os.environ["CALLS"], "a") as f:
    f.write("%s %.3f %s%s\n" % (what, time.time(), " ".join(args), extra))
if what == "start":
    time.sleep(float(os.environ.get("HOOK_SLEEP_START", "0")))
if what == "stop":
    print("[camera] stub stop line")
    sys.exit(int(os.environ.get("HOOK_STOP_RC", "0")))
'''

ARCHIVER_STUB = '''#!/bin/bash
echo "archive $(date +%s.%N) $*" >> "$CALLS"
exit ${ARCH_RC:-0}
'''


def test_wrapper(tmp):
    print("8. 대시보드의 런 감싸기")
    from my_robot_operator_tools import launcher_gui as LG
    real = (LG.REPORT_ARCHIVER, LG.CAMERA_RUN, LG.HOME)
    check("진짜 알림 도구를 가리킨다", LG.CAMERA_RUN == os.path.abspath(CR.__file__) and os.path.isfile(LG.CAMERA_RUN),
          LG.CAMERA_RUN)
    wrapped = [c for c in LG.COMMANDS if "archive_run_outputs" in str(c["command"])]
    check("보관하는 런 단추가 여섯 (Run Stacking, STL 둘, 펠티어 원 둘 ...)", len(wrapped) >= 5, str([c["label"] for c in wrapped]))
    for c in wrapped:
        cmd = c["command"]
        i_start, i_motion = cmd.find("camera_run.py start "), cmd.find("{ cd ")
        i_arch, i_stop, i_exit = cmd.find("archive_run_outputs"), cmd.find("camera_run.py stop "), cmd.rfind('exit "$rc"')
        check(f"'{c['label']}': 시작 알림 → 인쇄 → 보관 → 끝 알림 → 종료",
              0 < i_start < i_motion < i_arch < i_stop < i_exit, str((i_start, i_motion, i_arch, i_stop, i_exit)))
        check(f"'{c['label']}': 작은따옴표가 없고 (터미널 스크립트가 echo '...' 로 찍는다) 문법이 맞다", "'" not in cmd
              and subprocess.run(["bash", "-n"], input=LG.build_shell_script(cmd), text=True,
                                 capture_output=True).returncode == 0)
    check("원 그리기 창: 검사 실행(dry-run)은 안 찍는다", "camera=not dry" in inspect.getsource(LG.DrawCircleWindow))
    off = LG._report_run_command("shape", "shape_circle", "true", ["/x/draw_circle.py"], camera=False)
    check("camera=False 면 알림이 하나도 없다", "camera_run" not in off and "cam_rc" not in off)

    home = os.path.join(tmp, "wrap_home")
    os.makedirs(home)
    hook, archiver, calls = os.path.join(tmp, "hook_stub.py"), os.path.join(tmp, "archiver_stub.sh"), os.path.join(tmp, "calls.log")
    with open(hook, "w", encoding="utf-8") as f:
        f.write(HOOK_STUB)
    with open(archiver, "w", encoding="utf-8") as f:
        f.write(ARCHIVER_STUB)
    os.chmod(archiver, os.stat(archiver).st_mode | stat.S_IXUSR)

    def run(motion, env=None, stdin=None, camera=True):
        """감싼 명령을 진짜 bash 로 돌린다. (종료 코드, 걸린 시간, 부른 것들 [(무엇, 시각, 나머지)], 출력)"""
        if os.path.exists(calls):
            os.remove(calls)
        cmd = LG._report_run_command("shape", "shape_circle", motion, ["/x/draw_circle.py"], camera=camera)
        t = time.monotonic()
        p = subprocess.run(["bash", "-c", cmd], env=dict(os.environ, CALLS=calls, **(env or {})), input=stdin,
                           stdin=None if stdin is not None else subprocess.DEVNULL,
                           capture_output=True, text=True, timeout=60)
        took = time.monotonic() - t
        wait(lambda: os.path.exists(calls) and (not camera or "start " in open(calls).read()), 5)
        rows = []
        for ln in open(calls).read().splitlines() if os.path.exists(calls) else []:
            what, at, rest = (ln.split(" ", 2) + [""])[:3]
            rows.append((what, float(at), rest))
        return p.returncode, took, rows, p.stdout

    try:
        LG.REPORT_ARCHIVER, LG.CAMERA_RUN, LG.HOME = archiver, hook, home
        motion = 'echo "motion $(date +%s.%N) run" >> "$CALLS"; echo printing; exit 7'
        rc, took, rows, out = run(motion)
        by = {w: (at, rest) for w, at, rest in rows}
        check("넷 다 불린다: 시작 알림, 인쇄, 보관, 끝 알림", set(by) == {"start", "motion", "archive", "stop"}, str(rows))
        check("순서: 인쇄 → 보관 → 끝 알림", by["motion"][0] <= by["archive"][0] <= by["stop"][0])
        check("인쇄 명령의 종료 코드가 그대로 나온다", rc == 7, str(rc))
        ids = [re.search(r"--(?:run-)?id (\S+)", by[w][1]).group(1) for w in ("start", "archive", "stop")]
        check("셋이 같은 런 번호를 쓴다", len(set(ids)) == 1 and re.fullmatch(r"\d{8}_\d{6}", ids[0]) is not None, str(ids))
        log = os.path.join(home, "run_logs", f"shape_circle_{ids[0]}.txt")
        check("시작 알림: 종류·이름·로그·셸 번호", f"--type shape --name shape_circle --log {log} --pid " in by["start"][1]
              and by["start"][1].endswith("comm=bash"), by["start"][1])
        check("끝 알림: 인쇄의 종료 코드와 로그", by["stop"][1] == f"--id {ids[0]} --rc 7 --log {log}", by["stop"][1])
        check("로그에는 인쇄 출력만 (알림의 글은 안 섞인다)", open(log).read() == "printing\n", open(log).read())
        check("끝 알림의 한 줄은 터미널에 보인다", "[camera] stub stop line" in out and "printing" in out, out)

        rc, took, rows, out = run('echo "motion $(date +%s.%N)" >> "$CALLS"', env={"HOOK_SLEEP_START": "4"})
        by = {w: (at, rest) for w, at, rest in rows}
        check("시작 알림이 4초 걸려도 인쇄는 바로 돌고 바로 끝난다", rc == 0 and took < 2.5 and {"start", "motion", "stop"} <= set(by)
              and by["motion"][0] - by["start"][0] < 1.0, f"{took:.2f}s {rows}")

        rc, took, rows, out = run("true", env={"HOOK_STOP_RC": "3"})
        check("끝 알림이 실패해도 종료 코드는 인쇄의 것", rc == 0, str(rc))
        rc, took, rows, out = run("true", env={"ARCH_RC": "2"})
        by = {w: (at, rest) for w, at, rest in rows}
        check("보관이 실패 코드를 내도 끝 알림은 인쇄 자체의 코드(0)를 받는다 (전체 종료 코드는 예전대로 2)",
              rc == 2 and " --rc 0 " in by["stop"][1], f"{rc} {by.get('stop')}")

        rc, took, rows, out = run('read line; echo "motion $(date +%s.%N) got=$line" >> "$CALLS"', stdin="12.5\n")
        by = {w: (at, rest) for w, at, rest in rows}
        check("인쇄 스크립트가 터미널에서 묻는 값을 알림이 가로채지 않는다", by["motion"][1] == "got=12.5", str(by.get("motion")))

        # 터미널에 실제로 들어가는 모양 그대로 (build_shell_script: 환경 줄 + echo + 명령)
        if os.path.exists(calls):
            os.remove(calls)
        cmd = LG._report_run_command("shape", "shape_circle",
                                     'echo "motion $(date +%s.%N) run" >> "$CALLS"; sleep 0.5; exit 5', ["/x/draw_circle.py"])
        p = subprocess.Popen(["bash", "-c", LG.build_shell_script(cmd)], env=dict(os.environ, CALLS=calls),
                             stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        out, _ = p.communicate(timeout=60)
        wait(lambda: os.path.exists(calls) and "start " in open(calls).read(), 5)
        rows = [(ln.split(" ", 2) + [""])[:3] for ln in open(calls).read().splitlines()]
        by = {w: rest for w, _at, rest in rows}
        check("터미널 스크립트 그대로 돌려도 같다: 인쇄 → 보관 → 끝 알림, 종료 코드 그대로",
              p.returncode == 5 and [w for w, _, _ in rows if w != "start"] == ["motion", "archive", "stop"]
              and " --rc 5 " in by.get("stop", ""), f"{p.returncode} {rows}")
        check("시작 알림이 받는 셸 번호 = 그 터미널의 셸 (닫히면 알 수 있다)",
              f" --pid {p.pid} comm=bash" in by.get("start", ""), f"{p.pid} {by.get('start')}")

        rc, took, rows, out = run(motion, camera=False)
        check("camera=False: 알림 없이 인쇄와 보관만, 종료 코드 그대로", rc == 7 and [w for w, _, _ in rows] == ["motion", "archive"],
              str(rows))

        LG.CAMERA_RUN = os.path.join(tmp, "지워진_도구.py")
        rc, took, rows, out = run(motion)
        check("알림 도구가 없어도 인쇄·보관은 그대로, 종료 코드 그대로", rc == 7 and [w for w, _, _ in rows] == ["motion", "archive"],
              f"{rc} {rows}")
    finally:
        LG.REPORT_ARCHIVER, LG.CAMERA_RUN, LG.HOME = real


def test_real_encoder_in_recorder(tmp, scene):
    print("9. 녹화기 + 진짜 영상 만들기")
    import cv2
    r = Rig(tmp, "realenc", scene, encoder=CR.encode_subprocess)
    res = r.rec.start(label="진짜영상")
    wait(lambda: r.frames(1) >= 12 and r.frames(2) >= 12, 8)
    r.rec.stop()
    check("마무리", r.rec.wait_idle(60), str(r.rec.state()))
    m = r.manifest(res["dir"])
    c1 = m["cameras"]["cam1"]
    path = os.path.join(res["dir"], c1.get("video", "none"))
    cap = cv2.VideoCapture(path)
    n = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    cap.release()
    check("영상의 장수 = 모은 사진 수, 사진 폴더는 지운다", c1.get("video") == "cam1_timelapse.mp4" and n == c1["frames"] >= 12
          and c1["video_frames"] == n and c1["video_size"] == [160, 120]
          and not os.path.exists(os.path.join(res["dir"], "cam1_frames")), f"{n} {c1}")
    r.close()


def main():
    tmp = tempfile.mkdtemp(prefix="camrun_")
    try:
        scene, _truth = TD.make_scene(20, height=60.0)
        test_constants(tmp)
        test_encode(tmp)
        test_recorder(tmp, scene)
        test_service(tmp, scene)
        test_edges(tmp, scene)
        test_recover(tmp, scene)
        r, rec, conf, _meas = test_http(tmp, scene)
        test_hook(tmp, scene, r, rec, conf)
        r.close()
        test_wrapper(tmp)
        test_real_encoder_in_recorder(tmp, scene)
        left = [t.name for t in threading.enumerate() if t is not threading.main_thread() and not t.daemon]
        check("남은 (데몬이 아닌) 줄이 없다", not left, str(left))
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print(f"\n{OK} 통과, {FAIL} 실패")
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
