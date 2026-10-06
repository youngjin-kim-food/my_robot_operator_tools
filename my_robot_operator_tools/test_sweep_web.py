#!/usr/bin/env python3
"""웹 체크리스트 시험: 진짜 서버를 임시 폴더로 띄워 HTTP 로 친다 (로봇 불필요).

  1. 열쇠 없으면 401, 있으면 화면
  2. 세션 전에는 저장 거부, 세션 시작 후 체크·입력·메모 저장 (디스크 확인)
  3. 허용 안 된 칸은 403 (상태 파일을 임의 경로로 못 고친다)
  4. 배합 → 시작(경과) → 끝(런 연결, 재료 없음 경고), 교정값 읽기
  5. 사진 업로드: 이름 자동, 사진 표시, JPEG/PNG 아닌 것 거부
  6. 브라우저 분석: 축소본 + 배율 → 원본 좌표 모서리로 photo_extrusion_map 실행 → 지표·겹친 그림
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
채우기      : spiral  선폭 3.00 mm  링 6개

[추종 오차 — 실제 TCP가 계획 경로에서 벗어난 거리]
평균        : 0.452 mm
RMS         : 0.500 mm
"""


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
        stamp = (datetime.fromisoformat(p["start"]) + timedelta(seconds=30)).strftime("%Y%m%d_%H%M%S")
        open(os.path.join(runs, f"{stamp}_circle_info.txt"), "w", encoding="utf-8").write(INFO.format(mat="(미기록)"))
        W_mm, H_mm, lw = 60.0, 75.0, 3.0
        uv = P.synth_spiral_uv(W_mm, H_mm, 20.0, 3.0)
        with open(os.path.join(runs, f"{stamp}_circle_path.csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["i", "u_frac", "v_frac", "n_m", "x_m", "y_m", "z_m"])
            for i, (u, v) in enumerate(uv):
                w.writerow([i, u, v, 0, 0, 0, 0])
        code, s = c.j("/api/print/end", {"block": "d1_20", "rep": 1})
        p = s["state"]["blocks"]["d1_20"]["prints"][0]
        check("끝: 런 연결", code == 200 and p["run"] == stamp and abs(p["track_mm"] - 0.452) < 1e-9)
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

        print("[사진]")
        import cv2
        photo, corners, _, _ = P.synth_photo(uv, W_mm, H_mm, lw, extra_down=0.3)
        ok, jpg = cv2.imencode(".jpg", photo, [cv2.IMWRITE_JPEG_QUALITY, 92])
        code, s = c.j("/api/photo?block=d1_20&rep=1", raw=jpg.tobytes(), ctype="image/jpeg")
        check("업로드 저장", code == 200 and os.path.exists(os.path.join(sdir, "photos", "d1_20_1_top.jpg")))
        check("사진 표시 자동", W.load_state(sdir)["blocks"]["d1_20"]["prints"][0]["photo"] is True)
        code, s = c.j("/api/photo?block=d1_20&rep=2", raw=b"not an image at all", ctype="image/jpeg")
        check("사진 아닌 것 거부", code == 400)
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
        code, data, hdr = c.req("/files/" + res.get("overlay", "x"))
        check("겹친 그림 내려받기", code == 200 and data[:4] == b"\x89PNG")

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
        check("자동: 측정 1/4 (노즐만 넣음)", a["measure"]["text"] == "1/4 입력", a["measure"]["text"])
        check("자동: 1일차 인쇄 1/8장", a["day1"]["text"] == "인쇄 1/8장", a["day1"]["text"])
        check("자동: 사진 분석 1/1장", a["photos"]["done"] and a["photos"]["text"] == "분석 1/1장")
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
