#!/usr/bin/env python3
"""경사각 스윕 체크리스트 위젯 시험 (로봇 불필요).

  1. 계획: 블록 8개, 장 수, 상태 초기값
  2. 저장·불러오기 왕복, 계획이 늘어도 빠진 칸을 채운다
  3. 세션 시작: 날짜 폴더 + photos/, 이어하기, 포인터
  4. 경과 시간, run_logs 에서 [시작] 이후 런 찾기, info 파싱 (재료 미기록 판정)
  5. 사진 찾기 (확장자 대소문자), 기록표 CSV
  6. 교정값 읽기 (활성 베드 설정의 tilt_deg / plane_fit)
  7. ⚠️ 로봇을 움직이는 명령이 코드에 없다 (안전)
  8. 창이 실제로 만들어진다 (화면이 있을 때만, 띄우지 않고 만들었다가 닫음)
"""
import csv
import os
import shutil
import sys
import tempfile
from datetime import datetime, timedelta

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from my_robot_operator_tools import sweep_checklist as S  # noqa: E402

OK = FAIL = 0


def check(name, cond, extra=""):
    global OK, FAIL
    if cond:
        OK += 1
        print(f"  [OK]   {name}" + (f"  {extra}" if extra else ""))
    else:
        FAIL += 1
        print(f"  [FAIL] {name}" + (f"  {extra}" if extra else ""))


INFO = """도형        : circle
실행        : {ex}
판 각도     : 입력 20.00 deg / 교시 27.399 deg
재료        : {mat}

[추종 오차 — 실제 TCP가 계획 경로에서 벗어난 거리]
평균        : {tr:.3f} mm
RMS         : 0.596 mm
"""


def test_plan_and_state():
    print("[계획·상태]")
    st = S.new_state("/tmp/x")
    check("블록 8개", len(st["blocks"]) == 8)
    check("장 수 합 = 20", sum(len(b["prints"]) for b in st["blocks"].values()) == 20)
    check("0° 재측정이 두 날 다 있다", {"d1_0r", "d2_0r"} <= set(st["blocks"]))
    p = st["blocks"]["d1_20"]["prints"][0]
    check("장 초기값", p["start"] is None and p["photo"] is False and p["note"] == "")


def test_save_load_session():
    print("[저장·세션]")
    root = tempfile.mkdtemp(prefix="sw_")
    try:
        ptr = os.path.join(root, "ptr")
        st = S.start_session(root=root, when=datetime(2026, 10, 6, 9, 0), pointer=ptr)
        d = os.path.join(root, "20261006_angle_sweep")
        check("날짜 폴더 + photos/", os.path.isdir(os.path.join(d, "photos")))
        check("포인터가 그 폴더", S.read_pointer(ptr) == d)
        st["checks"]["boot.robot"] = True
        st["blocks"]["d1_20"]["wedge_deg"] = "19.8"
        S.save_state(st)
        st2 = S.start_session(root=root, when=datetime(2026, 10, 6, 15, 0), pointer=ptr)
        check("같은 날 다시 시작하면 이어쓴다",
              st2["checks"].get("boot.robot") and st2["blocks"]["d1_20"]["wedge_deg"] == "19.8")
        del st2["blocks"]["d2_15"]
        S.save_state(st2)
        st3 = S.load_state(d)
        check("빠진 블록은 채워진다", "d2_15" in st3["blocks"])
        S.save_state(st3)
        check("기록표 CSV 생성", os.path.exists(os.path.join(d, S.LOG_NAME)))
        rows = list(csv.DictReader(open(os.path.join(d, S.LOG_NAME), encoding="utf-8")))
        check("CSV 행 = 장 수 합", len(rows) == 20, f"{len(rows)}")
        check("CSV 에 각도계 값", any(r["block"] == "d1_20" and r["wedge_deg"] == "19.8" for r in rows))
        check("저장 중간 파일이 안 남는다", not os.path.exists(os.path.join(d, S.STATE_NAME + ".tmp")))
    finally:
        shutil.rmtree(root, ignore_errors=True)


def test_runs():
    print("[런 연결]")
    runs = tempfile.mkdtemp(prefix="sw_runs_")
    try:
        t0 = datetime(2026, 10, 6, 10, 0, 0)
        def put(dt, ex="예", mat="potato_2to8", tr=0.33):
            stamp = dt.strftime("%Y%m%d_%H%M%S")
            open(os.path.join(runs, f"{stamp}_circle_info.txt"), "w", encoding="utf-8").write(
                INFO.format(ex=ex, mat=mat, tr=tr))
            return stamp
        put(t0 - timedelta(minutes=10), tr=0.9)                 # 이전 런
        s_ok = put(t0 + timedelta(seconds=40), tr=0.412)
        r = S.find_run_after(t0.isoformat(), runs_dir=runs)
        check("시작 이후 런을 찾는다", r and r["run"] == s_ok, str(r and r["run"]))
        check("추종오차 파싱", r and abs(r["track_mm"] - 0.412) < 1e-9)
        check("실행 여부", r and r["executed"] is True)
        check("재료 파싱", r and r["material"] == "potato_2to8")
        s_nomat = put(t0 + timedelta(minutes=5), mat="(미기록)", ex="아니오")
        r2 = S.find_run_after(t0.isoformat(), runs_dir=runs)
        check("가장 최근 런", r2["run"] == s_nomat)
        check("'(미기록)' 은 재료 없음으로", r2["material"] is None)
        check("검사 런은 실행 안 됨", r2["executed"] is False)
        check("시작 이후 런이 없으면 None",
              S.find_run_after((t0 + timedelta(hours=1)).isoformat(), runs_dir=runs) is None)
        check("경과 시간 (분)", S.elapsed_min("2026-10-06T09:12:00", "2026-10-06T09:58:30") == 46.5)
        st = S.new_state("/tmp/x")
        st["blocks"]["d1_20"]["prints"][0]["run"] = s_ok
        check("중복 런 찾기: 다른 장", S.run_used_elsewhere(st, s_ok, "d1_20", 2) == "d1_20 1장")
        check("중복 런 찾기: 자기 자신은 아님", S.run_used_elsewhere(st, s_ok, "d1_20", 1) is None)
        check("배합 시각 없으면 None", S.elapsed_min(None, t0.isoformat()) is None)
    finally:
        shutil.rmtree(runs, ignore_errors=True)


def test_photo_and_probe():
    print("[사진·교정값]")
    d = tempfile.mkdtemp(prefix="sw_ph_")
    try:
        os.makedirs(os.path.join(d, "photos"))
        open(os.path.join(d, "photos", "d1_20_2_top.JPG"), "wb").write(b"x")
        check("확장자 대문자도 찾는다", S.find_photo(d, "d1_20", 2) is not None)
        check("없으면 None", S.find_photo(d, "d1_20", 3) is None)
        cfgp = os.path.join(d, "bed_config.yaml")
        open(cfgp, "w", encoding="utf-8").write(
            "bed:\n  calibration:\n    tilt_deg: 27.399\n    tilt_source: probed\n"
            "    plane_fit:\n      at: '2026-09-10T10:57:19'\n      residual_rms_mm: 0.0917\n"
            "      frame_turn_deg: 7.406\n")
        r = S.read_probe_result(cfgp)
        check("교정 각도·잔차·회전", (r["probe_deg"], r["residual_mm"], r["turn_deg"])
              == (27.399, 0.0917, 7.406))
        check("출처 probed", r["source"] == "probed")
    finally:
        shutil.rmtree(d, ignore_errors=True)


def test_no_robot_commands():
    print("[안전] 로봇 명령 없음")
    src = open(S.__file__, encoding="utf-8").read()
    code = "\n".join(l for l in src.splitlines() if not l.lstrip().startswith("#"))
    for bad in ("ros2 run", "ros2 launch", "ros2 topic pub", "cansend", "ros2 service call",
                "draw_circle.py", "toolpath_layer_motion", "rclpy"):
        check(f"'{bad}' 없음", bad not in code)


def test_window_builds():
    print("[창 생성]")
    if not os.environ.get("DISPLAY"):
        print("  – 건너뜀 (화면 없음)")
        return
    ptr_backup = S.POINTER_FILE
    root = tempfile.mkdtemp(prefix="sw_ui_")
    try:
        S.POINTER_FILE = os.path.join(root, "ptr")      # 실제 세션 포인터는 건드리지 않는다
        S.start_session(root=root, pointer=S.POINTER_FILE)
        import importlib
        app = S.make_app()
        app.withdraw()                                   # 화면에 안 띄운다
        n = len(app.vars)
        check("체크·입력 칸이 만들어진다", n > 150, f"{n}개")
        check("임시 세션을 읽었다 (실제 포인터 안 건드림)",
              app.st is not None and app.st["session_dir"].startswith(root))
        app.destroy()
    except Exception as exc:                             # noqa: BLE001
        check("창 생성", False, repr(exc))
    finally:
        S.POINTER_FILE = ptr_backup
        shutil.rmtree(root, ignore_errors=True)


def main():
    for t in (test_plan_and_state, test_save_load_session, test_runs, test_photo_and_probe,
              test_no_robot_commands, test_window_builds):
        t()
        print()
    print(f"{OK}개 통과, {FAIL}개 실패")
    return 0 if FAIL == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
