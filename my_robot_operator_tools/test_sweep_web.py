#!/usr/bin/env python3
"""웹 체크리스트 시험: 진짜 서버를 임시 폴더로 띄워 HTTP 로 친다 (로봇 불필요).

  1. 열쇠 없으면 401, 있으면 화면
  2. 세션 전에는 저장 거부, 세션 시작 후 체크·입력·메모 저장 (디스크 확인)
  3. 허용 안 된 칸은 403 (상태 파일을 임의 경로로 못 고친다)
  4. 배합 → 시작(경과) → 끝(런 연결, 재료 없음 경고), 교정값 읽기
  5. 사진 업로드: 이름 자동, 사진 표시, JPEG/PNG 아닌 것 거부, 5분 뒤 사진 따로, 다시 올리면 .old
  6. 브라우저 분석: 축소본 + 배율 → 원본 좌표 모서리로 photo_extrusion_map 실행 → 지표·겹친 그림
     (판 실측 칸으로 펴고, 0° 블록은 '아래' = 뒤로 고정, 외곽선 원은 비드 폭)
  6b. 검증값 읽기: 교정 뒤 [Bed Z 검증] 기록 → 평균·남은 기울기, 기준 밖이면 경고
  7. 세션 폴더 밖 파일 요청 차단, 기기 여러 대 동시 수정에도 안 잃음
  8. 보고서 만들기 → 끝나면 파일 목록
"""
import csv
import json
import os
import shutil
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timedelta

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from my_robot_operator_tools import sweep_web as SW  # noqa: E402
from my_robot_operator_tools import sweep_checklist as W  # noqa: E402
sys.path.insert(0, os.path.expanduser("~/cubemars_ros2_control/scripts"))
import photo_extrusion_map as P  # noqa: E402

OK = FAIL = 0
KEY = "testk7"


def check(name, cond, extra=""):
    global OK, FAIL
    if cond:
        OK += 1
        print(f"  [OK]   {name}" + (f"  {extra}" if extra else ""))
    else:
        FAIL += 1
        print(f"  [FAIL] {name}" + (f"  {extra}" if extra else ""))


class Client:
    def __init__(self, base):
        self.base = base

    def req(self, path, body=None, key=KEY, raw=None, ctype=None):
        url = self.base + path + (("&" if "?" in path else "?") + f"k={key}" if key else "")
        data, headers = None, {}
        if raw is not None:
            data, headers = raw, {"Content-Type": ctype or "image/jpeg"}
        elif body is not None:
            data, headers = json.dumps(body).encode(), {"Content-Type": "application/json"}
        r = urllib.request.Request(url, data=data, headers=headers, method="POST" if data is not None else "GET")
        try:
            with urllib.request.urlopen(r, timeout=200) as resp:
                return resp.status, resp.read(), dict(resp.headers)
        except urllib.error.HTTPError as e:
            return e.code, e.read(), dict(e.headers)

    def j(self, path, body=None, **kw):
        code, data, _ = self.req(path, body, **kw)
        try:
            return code, json.loads(data.decode())
        except Exception:                                  # noqa: BLE001
            return code, {}


INFO = """도형        : circle
실행        : 예
판 각도     : 입력 20.00 deg / 교시 26.100 deg
재료        : {mat}
판          : 60.00 x 75.00 mm
채우기      : {fill}

[추종 오차 — 실제 TCP가 계획 경로에서 벗어난 거리]
평균        : 0.452 mm
RMS         : 0.500 mm
"""
SPIRAL = "spiral  선폭 3.00 mm  링 6개"


def put_run(runs, start_iso, uv, mat="potato_2to8", fill=SPIRAL, after_s=30):
    stamp = (datetime.fromisoformat(start_iso) + timedelta(seconds=after_s)).strftime("%Y%m%d_%H%M%S")
    open(os.path.join(runs, f"{stamp}_circle_info.txt"), "w", encoding="utf-8").write(
        INFO.format(mat=mat, fill=fill))
    with open(os.path.join(runs, f"{stamp}_circle_path.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["i", "u_frac", "v_frac", "n_m", "x_m", "y_m", "z_m"])
        for i, (u, v) in enumerate(uv):
            w.writerow([i, u, v, 0, 0, 0, 0])
    return stamp


def main():
    root = tempfile.mkdtemp(prefix="sweep_web_")
    runs = os.path.join(root, "run_logs")
    os.makedirs(runs)
    cfg = os.path.join(root, "bed_config.yaml")
    open(cfg, "w", encoding="utf-8").write(
        "bed:\n  calibration:\n    tilt_deg: 26.1\n    tilt_source: assumed\n"
        "    plane_fit:\n      at: '2026-10-06T10:00:00'\n      residual_rms_mm: 0.09\n      frame_turn_deg: 6.1\n")
    notes = os.path.join(root, "paper_notes")
    os.makedirs(notes)
    open(os.path.join(notes, "manuscript_draft_v2.md"), "w", encoding="utf-8").write("# 원고 시험\n")
    open(os.path.join(notes, "secret.txt"), "w", encoding="utf-8").write("x")
    svc = SW.SweepService(root=root, pointer=os.path.join(root, "ptr"), runs_dir=runs,
                          probe_config=cfg, paper_file=os.path.join(notes, "paper_state.json"),
                          paper_notes=notes)
    httpd, lan = SW.make_server(svc, KEY, host="127.0.0.1", port=0)
    port = httpd.server_address[1]
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    c = Client(f"http://127.0.0.1:{port}")
    try:
        print("[열쇠]")
        code, body, _ = c.req("/", key=None)
        check("열쇠 없으면 401", code == 401)
        code, body, _ = c.req("/")
        check("열쇠 있으면 화면", code == 200 and "경사각 스윕" in body.decode())
        code, _ = c.j("/api/set", {"path": ["memo"], "value": "x"}, key="wrong1")
        check("틀린 열쇠로 저장 401", code == 401)
        code, m = c.j("/api/meta")
        check("계획 8블록", code == 200 and len(m["plan"]) == 8)
        check("장 종류가 화면에 간다 (마지막 장 = 외곽선 원)", m["plan"][1]["kinds"] == ["fill", "fill", "outline"])

        print("[세션·저장]")
        code, s = c.j("/api/state")
        check("세션 전 상태 없음", s.get("state") is None)
        code, _ = c.j("/api/set", {"path": ["checks", "boot.robot"], "value": True})
        check("세션 전 저장은 409", code == 409)
        code, s = c.j("/api/session", {})
        sdir = s["state"]["session_dir"]
        check("세션 시작 (임시 폴더)", code == 200 and sdir.startswith(root))
        for path, val in ((["checks", "boot.robot"], True), (["fields", "nozzle_mm"], "1.6"),
                          (["memo"], "메모 시험"), (["blocks", "d1_20", "steps", "probe"], True),
                          (["blocks", "d1_20", "wedge_deg"], "19.8"),
                          (["blocks", "d1_20", "prints", 2, "note"], "약간 퍼짐")):
            code, _ = c.j("/api/set", {"path": path, "value": val})
            check(f"저장 {path}", code == 200)
        st = W.load_state(sdir)
        check("디스크에 반영", st["checks"]["boot.robot"] and st["fields"]["nozzle_mm"] == "1.6"
              and st["blocks"]["d1_20"]["wedge_deg"] == "19.8"
              and st["blocks"]["d1_20"]["prints"][1]["note"] == "약간 퍼짐")
        for bad in (["session_dir"], ["blocks", "d1_20", "prints", 1, "run"], ["checks", "rm -rf"],
                    ["blocks", "zz", "wedge_deg"]):
            code, _ = c.j("/api/set", {"path": bad, "value": "x"})
            check(f"허용 안 된 칸 거부 {bad}", code in (400, 403), str(code))

        print("[인쇄·런·교정값]")
        c.j("/api/mix", {"day": 1})
        code, s = c.j("/api/print/start", {"block": "d1_20", "rep": 1})
        p = s["state"]["blocks"]["d1_20"]["prints"][0]
        check("시작 시각 + 경과", code == 200 and p["start"] and p["elapsed_min"] is not None)
        W_mm, H_mm, lw = 60.0, 75.0, 3.0
        uv = P.synth_spiral_uv(W_mm, H_mm, 20.0, 3.0)
        stamp = put_run(runs, p["start"], uv, mat="(미기록)")
        code, s = c.j("/api/print/end", {"block": "d1_20", "rep": 1})
        p = s["state"]["blocks"]["d1_20"]["prints"][0]
        check("끝: 런 연결", code == 200 and p["run"] == stamp and abs(p["track_mm"] - 0.452) < 1e-9)
        check("끝 시각 기록 (5분 뒤 사진 기준)", bool(p.get("end")))
        check("재료 없음 경고", "재료 태그가 없습니다" in s.get("warn", ""))
        code, s = c.j("/api/print/end", {"block": "d1_20", "rep": 3})
        check("시작 안 한 장의 [끝] 은 거부 (최근 런이 붙지 않게)", code == 409, s.get("error", "")[:40])
        c.j("/api/print/start", {"block": "d1_20", "rep": 2})
        code, s = c.j("/api/print/end", {"block": "d1_20", "rep": 2})
        check("이미 다른 장에 붙은 런은 거부", code == 409 and "이미" in s.get("error", ""),
              s.get("error", "")[:50])
        st_now = W.load_state(sdir)
        check("2·3장은 런 없음", not st_now["blocks"]["d1_20"]["prints"][1].get("run")
              and not st_now["blocks"]["d1_20"]["prints"][2].get("run"))
        code, s = c.j("/api/probe", {"block": "d1_20"})
        b = s["state"]["blocks"]["d1_20"]
        check("교정값 읽기", b["probe_deg"] == "26.100" and b["residual_mm"] == "0.090")
        check("평면 교정 안 한 설정이면 경고", "probed 아님" in s.get("warn", ""))

        print("[검증값 읽기]")
        good_cfg = open(cfg, encoding="utf-8").read()
        open(cfg, "w", encoding="utf-8").write("bed:\n  calibration:\n    tilt_deg: 26.1\n")
        code, s = c.j("/api/verify", {"block": "d1_20"})
        check("평면 교정 기록이 없으면 옛 검증 기록을 안 집는다 (409)", code == 409 and "교정" in s.get("error", ""))
        open(cfg, "w", encoding="utf-8").write(good_cfg)
        code, s = c.j("/api/verify", {"block": "d1_20"})
        check("교정 뒤 검증 기록이 없으면 409 + 안내", code == 409 and "Bed Z 검증" in s.get("error", ""))

        def vfile(stamp, ns):
            pts = [("좌앞", 7.6, 9.0), ("우앞", 55.5, 9.0), ("우뒤", 55.5, 66.0), ("좌뒤", 7.6, 66.0),
                   ("중앙", 31.5, 37.5)]
            with open(os.path.join(root, f"bed_z_verify_{stamp}.txt"), "w", encoding="utf-8") as f:
                f.write("베드 Z 검증 x\n\n")
                for (nm, u, v), n in zip(pts, ns):
                    f.write(f"{nm}\tu={u:.1f}\tv={v:.1f}\tn={n:+.3f}\n")
        vfile("20261006_100001", [5.0, 5.0, 1.0, 1.0, 3.0])          # 교정 자체의 기록
        vfile("20261006_100500", [0.0, 0.0, 0.1, 0.1, 0.05])
        code, s = c.j("/api/verify", {"block": "d1_20"})
        b = s["state"]["blocks"]["d1_20"]
        check("검증값: 평균·남은 기울기 칸", code == 200 and b["verify_mean_mm"] == "+0.050"
              and b["verify_tilt_deg"] == "0.101", f"{b.get('verify_mean_mm')} {b.get('verify_tilt_deg')}")
        check("기준 안이면 '통과'", "통과" in s.get("info", ""), s.get("info", ""))
        vfile("20261006_101000", [0.0, 0.0, 0.4, 0.4, 0.4])
        code, s = c.j("/api/verify", {"block": "d1_20"})
        check("기준 밖이면 경고 (평균 +0.24, 기울기 0.40°)", "기준 밖" in s.get("warn", ""), s.get("warn", "")[:60])

        print("[사진]")
        import cv2
        photo, corners, _, _ = P.synth_photo(uv, W_mm, H_mm, lw, extra_down=0.3)
        ok, jpg = cv2.imencode(".jpg", photo, [cv2.IMWRITE_JPEG_QUALITY, 92])
        code, s = c.j("/api/photo?block=d1_20&rep=1", raw=jpg.tobytes(), ctype="image/jpeg")
        check("업로드 저장", code == 200 and os.path.exists(os.path.join(sdir, "photos", "d1_20_1_top.jpg")))
        check("사진 표시 자동", W.load_state(sdir)["blocks"]["d1_20"]["prints"][0]["photo"] is True)
        code, s = c.j("/api/photo?block=d1_20&rep=2", raw=b"not an image at all", ctype="image/jpeg")
        check("사진 아닌 것 거부", code == 400)
        code, s = c.j("/api/photo?block=d1_20&rep=1&shot=side", raw=jpg.tobytes(), ctype="image/jpeg")
        check("없는 사진 종류 거부", code == 400)
        st_now = W.load_state(sdir)["blocks"]["d1_20"]["prints"][0]
        check("올린 시각 기록", bool(st_now.get("photo_at")) and not st_now.get("photo5"))
        code, data, hdr = c.req("/api/photo-view?block=d1_20&rep=1")
        scale = float(hdr.get("X-Scale", "0"))
        check("축소본 + 배율", code == 200 and data[:3] == b"\xff\xd8\xff" and 0 < scale <= 1, f"scale={scale:.3f}")

        print("[브라우저 분석]")
        # 브라우저는 축소본 좌표로 탭 → 배율로 나눠 원본 좌표로 보낸다
        tapped = [[x * scale, y * scale] for x, y in corners]
        code, s = c.j("/api/analyze", {"block": "d1_20", "rep": 1,
                                       "corners": [[x / scale, y / scale] for x, y in tapped]})
        res = s.get("result", {})
        check("분석 성공", code == 200 and res.get("metrics", {}).get("over_pct") is not None,
              str(s.get("error", ""))[:120])
        check("아래쪽 과압출이 잡힘", (res.get("metrics", {}).get("asym_spread_mm") or 0) > 0.2,
              f"{res.get('metrics', {}).get('asym_spread_mm')}")
        check("판 실측 칸이 비면 교시 크기로 폈다고 알려준다", res.get("plate_source") == "taught")
        code, data, hdr = c.req("/files/" + res.get("overlay", "x"))
        check("겹친 그림 내려받기", code == 200 and data[:4] == b"\x89PNG")
        c.j("/api/set", {"path": ["fields", "plate_w_mm"], "value": "60"})
        c.j("/api/set", {"path": ["fields", "plate_h_mm"], "value": "75"})
        code, s = c.j("/api/analyze", {"block": "d1_20", "rep": 1, "corners": corners})
        check("판 실측 칸이 있으면 실측으로 편다", s.get("result", {}).get("plate_source") == "measured")
        hist = os.path.join(sdir, "photos", "d1_20_1_top_extrusion_history.jsonl")
        check("다시 분석해도 덮어쓰지 않고 기록이 쌓인다 (같은 모서리는 한 번)",
              os.path.exists(hist) and len(open(hist, encoding="utf-8").read().splitlines()) == 1)

        print("[판 실측 잘못 넣음]")
        c.j("/api/set", {"path": ["fields", "plate_w_mm"], "value": "75"})
        c.j("/api/set", {"path": ["fields", "plate_h_mm"], "value": "60"})
        code, s = c.j("/api/analyze", {"block": "d1_20", "rep": 1, "corners": corners})
        check("가로·세로를 바꿔 넣으면 분석을 거부하고 이유를 보여 준다",
              code == 500 and "가로·세로를 바꿔" in s.get("error", ""), s.get("error", "")[:80])
        c.j("/api/set", {"path": ["fields", "plate_w_mm"], "value": "60"})
        c.j("/api/set", {"path": ["fields", "plate_h_mm"], "value": "75"})

        print("[외곽선 원·5분 뒤 사진·0° 블록]")
        c.j("/api/set", {"path": ["fields", "line_w"], "value": "3.9"})
        ring = P.synth_circle_uv(W_mm, H_mm, 20.0)
        c.j("/api/print/start", {"block": "d1_20", "rep": 3})
        st3 = W.load_state(sdir)["blocks"]["d1_20"]["prints"][2]
        stamp3 = put_run(runs, st3["start"], ring, fill="none  (외곽선만)", after_s=40)
        code, s = c.j("/api/print/end", {"block": "d1_20", "rep": 3})
        check("외곽선 원 장 연결", code == 200 and s["state"]["blocks"]["d1_20"]["prints"][2]["run"] == stamp3)
        for shot, aniso in (("top", 0.4), ("top5", 0.45)):
            ph, cor, _, _ = P.synth_ring_photo(W_mm, H_mm, 20.0, 3.4, aniso=aniso, seed=3)
            ok, jp = cv2.imencode(".jpg", ph, [cv2.IMWRITE_JPEG_QUALITY, 92])
            code, s = c.j(f"/api/photo?block=d1_20&rep=3&shot={shot}", raw=jp.tobytes(), ctype="image/jpeg")
            check(f"사진 올림 ({shot})", code == 200 and os.path.exists(
                os.path.join(sdir, "photos", f"d1_20_3_{shot}.jpg")))
            code, s = c.j("/api/analyze", {"block": "d1_20", "rep": 3, "shot": shot, "corners": cor})
            r = s.get("result", {})
            check(f"외곽선 원 분석 ({shot}): 비드 폭 이방성", code == 200 and r.get("kind") == "outline"
                  and abs((r["metrics"].get("bead_aniso_mm") or 0) - aniso) < 0.1,
                  f"{r.get('metrics', {}).get('bead_aniso_mm')}")
        p3 = W.load_state(sdir)["blocks"]["d1_20"]["prints"][2]
        check("5분 뒤 사진 표시·시각", p3["photo5"] is True and bool(p3["photo5_at"]))
        j3 = json.load(open(os.path.join(sdir, "photos", "d1_20_3_top_extrusion.json"), encoding="utf-8"))
        check("외곽선 원은 선폭 = E 칸 선 간격 W 로 분석", j3["line_width_mm"] == 3.9 and j3["kind"] == "outline")
        svc.busy.add(("d1_20", 3, "top5"))                      # 분석 중인 칸 흉내
        code, s = c.j("/api/photo?block=d1_20&rep=3&shot=top5", raw=jpg.tobytes(), ctype="image/jpeg")
        check("분석 중인 칸에는 다시 올리기를 막는다 (옛 분석이 새 사진에 붙지 않게)",
              code == 409 and "분석" in s.get("error", ""))
        svc.busy.discard(("d1_20", 3, "top5"))
        ph, cor, _, _ = P.synth_ring_photo(W_mm, H_mm, 20.0, 3.4, aniso=0.1, seed=4)
        ok, jp = cv2.imencode(".jpg", ph, [cv2.IMWRITE_JPEG_QUALITY, 92])
        code, s = c.j("/api/photo?block=d1_20&rep=3&shot=top5", raw=jp.tobytes(), ctype="image/jpeg")
        olds = sorted(f for f in os.listdir(os.path.join(sdir, "photos")) if f.startswith("d1_20_3_top5")
                      and f.endswith(".old1"))
        check("같은 칸에 다시 올리면 옛 사진·분석은 .old1 로 (지우지 않음)",
              code == 200 and "d1_20_3_top5.jpg.old1" in olds and "d1_20_3_top5_extrusion.json.old1" in olds
              and "비켜 둠" in s.get("info", ""), str(olds)[:120])
        check("새 사진 자리에는 옛 분석이 없다 (짝 안 맞는 지표 방지)",
              not os.path.exists(os.path.join(sdir, "photos", "d1_20_3_top5_extrusion.json")))
        c.j("/api/print/start", {"block": "d1_0", "rep": 1})
        st0 = W.load_state(sdir)["blocks"]["d1_0"]["prints"][0]
        put_run(runs, st0["start"], uv, after_s=50)
        c.j("/api/print/end", {"block": "d1_0", "rep": 1})
        c.j("/api/photo?block=d1_0&rep=1", raw=jpg.tobytes(), ctype="image/jpeg")
        code, s = c.j("/api/analyze", {"block": "d1_0", "rep": 1, "corners": corners})
        j0 = json.load(open(os.path.join(sdir, "photos", "d1_0_1_top_extrusion.json"), encoding="utf-8"))
        check("0° 블록은 '아래' = 뒤로 고정해 분석", code == 200 and j0["downhill"] == "back"
              and j0["downhill_source"] == "인자")

        print("[배합 시각 직접 입력]")
        old = W.load_state(sdir)["blocks"]["d1_20"]["prints"][0]
        code, s = c.j("/api/mix", {"day": 1, "time": "07:00"})
        new = s["state"]["blocks"]["d1_20"]["prints"][0]
        exp = W.elapsed_min(s["state"]["mix_time"]["1"], new["start"])
        check("시각 입력 -> 그날 이미 시작한 장들의 경과 시간을 다시 낸다",
              code == 200 and s["state"]["mix_time"]["1"].endswith("07:00:00")
              and new["elapsed_min"] == exp and new["elapsed_min"] != old["elapsed_min"]
              and "다시 냈습니다" in s.get("info", ""), s.get("info", ""))
        code, s = c.j("/api/mix", {"day": 1, "time": "25:99"})
        check("못 읽는 시각은 거부", code == 400)

        print("[보안·동시성]")
        for bad in ("/files/../ptr", "/files/..%2F..%2Fptr", "/files/%2Fetc%2Fpasswd"):
            code, _, _ = c.req(bad)
            check(f"폴더 밖 차단 {bad}", code in (403, 404), str(code))
        keys = sorted(SW.CHECK_KEYS)[:16]
        with ThreadPoolExecutor(8) as ex:
            list(ex.map(lambda k: c.j("/api/set", {"path": ["checks", k], "value": True}), keys))
        st = W.load_state(sdir)
        check("동시 16건 모두 저장", all(st["checks"].get(k) for k in keys))

        print("[보고서]")
        code, s = c.j("/api/report", {})
        check("보고서 시작", code == 200 and s["report"]["running"])
        for _ in range(240):
            time.sleep(0.5)
            code, s = c.j("/api/state")
            if not s["report"]["running"]:
                break
        check("보고서 완료", s["report"]["rc"] == 0, s["report"]["log"][-200:])
        check("보고서 파일 목록", "report.md" in s["report_files"], str(s["report_files"])[:120])

        print("[논문 체크리스트]")
        code, pv = c.j("/api/paper")
        check("섹션 6개", code == 200 and len(pv["sections"]) == 6)
        a = pv["auto"]
        check("자동: 측정 3/6 (노즐·판 실측 둘)", a["measure"]["text"] == "3/6 입력", a["measure"]["text"])
        check("자동: 1일차 인쇄 3/11장", a["day1"]["text"] == "인쇄 3/11장", a["day1"]["text"])
        check("자동: 사진 분석 (5분 뒤 사진은 다시 올려 분석 전)",
              not a["photos"]["done"] and a["photos"]["text"] == "분석 3/3장, 5분 뒤 0/1장", a["photos"]["text"])
        check("자동: 보고서 만듦", a["report"]["done"])
        code, r = c.j("/api/paper/set", {"key": "p.cui", "value": True})
        check("체크 저장", code == 200 and r["paper"]["state"]["checks"]["p.cui"] is True)
        code, r = c.j("/api/paper/set", {"key": "memo", "value": "투고 메모"})
        disk = json.load(open(os.path.join(notes, "paper_state.json"), encoding="utf-8"))
        check("디스크에 저장", disk["checks"]["p.cui"] and disk["memo"] == "투고 메모")
        code, _ = c.j("/api/paper/set", {"key": "../../x", "value": True})
        check("없는 항목 거부", code == 403)
        check("원고 목록", pv["notes"] == ["manuscript_draft_v2.md"], str(pv["notes"]))
        code, data, _ = c.req("/paper-files/manuscript_draft_v2.md")
        check("원고 읽기", code == 200 and "원고 시험" in data.decode())
        for bad in ("/paper-files/secret.txt", "/paper-files/..%2Fptr", "/paper-files/%2Fetc%2Fpasswd"):
            code, _, _ = c.req(bad)
            check(f"노트 밖·md 아닌 파일 차단 {bad}", code == 403, str(code))
    finally:
        httpd.shutdown()
        shutil.rmtree(root, ignore_errors=True)
    print(f"\n{OK}개 통과, {FAIL}개 실패")
    return 0 if FAIL == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
