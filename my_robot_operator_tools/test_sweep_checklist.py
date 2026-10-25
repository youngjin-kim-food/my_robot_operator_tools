#!/usr/bin/env python3
"""경사각 스윕 체크리스트 위젯 시험 (로봇 불필요).

  1. 계획(안 B): 블록 8개, 날마다 0°·높은 각·중간 각·끝 0°, 장 종류(마지막 = 외곽선 원), 상태 초기값
  2. 저장·불러오기 왕복, 계획이 늘어도 빠진 칸·장을 채운다 (있는 값은 그대로)
  3. 세션 시작: 날짜 폴더 + photos/, 이어하기, 포인터
  4. 경과 시간, run_logs 에서 [시작] 이후 런 찾기, info 파싱 (재료 미기록 판정)
  5. 사진 찾기 (확장자 대소문자), 기록표 CSV
  6. 교정값 읽기 (활성 베드 설정의 tilt_deg / plane_fit), 검증값 읽기 (교정 뒤 [Bed Z 검증] 기록)
  6b. 사진 다시 올리기: 옛 사진·분석을 지우지 않고 .oldN 으로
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
    check("장 수 합 = 22", sum(len(b["prints"]) for b in st["blocks"].values()) == 22)
    check("끝 0° 블록이 두 날 다 있다", {"d1_0r", "d2_0r"} <= set(st["blocks"]))
    for day in (1, 2):
        angs = [a for _k, d, _t, a, _r in S.PLAN if d == day]
        check(f"{day}일차: 0° 로 시작·끝, 사이에 높은 각 다음 중간 각",
              angs[0] == 0 and angs[-1] == 0 and len(angs) == 4 and angs[1] > angs[2] > 0, str(angs))
    tilted = {a: d for _k, d, _t, a, _r in S.PLAN if a}
    check("경사 각도 넷이 두 날에 나뉜다 (한 날에 몰리지 않음)",
          sorted(tilted) == [5, 10, 15, 20] and set(tilted.values()) == {1, 2}, str(tilted))
    check("각도 블록은 3장, 끝 0° 는 2장",
          all(r == (2 if k.endswith("r") else 3) for k, _d, _t, _a, r in S.PLAN))
    check("장 종류: 마지막 장 = 외곽선 원", [S.print_kind(3, i) for i in (1, 2, 3)]
          == ["fill", "fill", "outline"] and [S.print_kind(2, i) for i in (1, 2)] == ["fill", "outline"])
    p = st["blocks"]["d1_20"]["prints"][0]
    check("장 초기값", p["start"] is None and p["photo"] is False and p["photo5"] is False
          and p["note"] == "" and "end" in p and "photo5_at" in p)
    check("블록 칸: 검증·노즐·카메라", {"verify_mean_mm", "verify_tilt_deg", "nozzle_deg", "camera_deg"}
          <= set(st["blocks"]["d1_20"]))
    keys = {k for _t, _c, fs in S.SECTIONS_BEFORE for k, *_ in fs}
    check("배합 칸이 날마다 따로 (2일차가 1일차를 안 덮는다)",
          {"powder_g_d1", "powder_g_d2", "density_d1_1", "density_d2_3", "slump_start_d1",
           "slump_end_d2", "moist_wet_d1_1", "moist_dry_d2_3"} <= keys and "powder_g" not in keys)
    check("판 실측 칸", {"plate_w_mm", "plate_h_mm", "slump_h0_mm"} <= keys)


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
        # 옛 계획 흉내: d2_0 이 1장뿐이고 새 칸·단계가 없던 상태
        st2["blocks"]["d2_0"]["prints"] = [{"start": "2026-10-07T10:00:00", "run": "x", "note": "옛 장"}]
        del st2["blocks"]["d2_0"]["steps"]["verify"]
        del st2["blocks"]["d2_0"]["camera_deg"]
        S.save_state(st2)
        st3 = S.load_state(d)
        check("빠진 블록은 채워진다", "d2_15" in st3["blocks"])
        pr = st3["blocks"]["d2_0"]["prints"]
        check("장이 모자란 블록은 계획만큼 늘고 옛 장은 그대로",
              len(pr) == 3 and pr[0]["note"] == "옛 장" and pr[0]["run"] == "x" and pr[0]["photo5"] is False)
        check("빠진 단계·칸도 채운다", st3["blocks"]["d2_0"]["steps"]["verify"] is False
              and st3["blocks"]["d2_0"]["camera_deg"] == "")
        S.save_state(st3)
        check("기록표 CSV 생성", os.path.exists(os.path.join(d, S.LOG_NAME)))
        rows = list(csv.DictReader(open(os.path.join(d, S.LOG_NAME), encoding="utf-8")))
        check("CSV 행 = 장 수 합", len(rows) == 22, f"{len(rows)}")
        check("CSV 에 각도계 값", any(r["block"] == "d1_20" and r["wedge_deg"] == "19.8" for r in rows))
        check("CSV 에 장 종류·5분 뒤 사진 이름", any(r["block"] == "d1_20" and r["rep"] == "3"
                                                 and r["kind_plan"] == "outline"
                                                 and r["photo5_file"] == "d1_20_3_top5.jpg" for r in rows))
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
        open(os.path.join(d, "photos", "d1_20_3_top5.jpg"), "wb").write(b"5")
        check("5분 뒤 사진은 따로 찾는다", S.find_photo(d, "d1_20", 3, "top5") is not None
              and S.find_photo(d, "d1_20", 3) is None)

        print("[사진 다시 올리기]")
        ph = os.path.join(d, "photos")
        for n in ("d1_0_1_top.jpg", "d1_0_1_top_extrusion.json", "d1_0_1_top_extrusion_history.jsonl",
                  "d1_0_1_top5.jpg", "d1_0_10_top.jpg"):
            open(os.path.join(ph, n), "w").write(n)
        moved = S.retire_photo(d, "d1_0", 1, "top")
        left = sorted(os.listdir(ph))
        check("옛 사진과 그 분석·기록을 .old1 로 (지우지 않음)",
              {"d1_0_1_top.jpg.old1", "d1_0_1_top_extrusion.json.old1",
               "d1_0_1_top_extrusion_history.jsonl.old1"} <= set(left) and len(moved) == 3, str(moved))
        check("5분 뒤 사진·다른 장은 안 건드림", "d1_0_1_top5.jpg" in left and "d1_0_10_top.jpg" in left)
        check("비킨 사진은 찾지 않는다", S.find_photo(d, "d1_0", 1) is None)
        open(os.path.join(ph, "d1_0_1_top.jpg"), "w").write("2")
        S.retire_photo(d, "d1_0", 1, "top")
        check("두 번째는 .old2", os.path.exists(os.path.join(ph, "d1_0_1_top.jpg.old2"))
              and open(os.path.join(ph, "d1_0_1_top.jpg.old1")).read() == "d1_0_1_top.jpg")
        check("비킬 것이 없으면 빈 목록", S.retire_photo(d, "d2_5", 1, "top") == [])
        cfgp = os.path.join(d, "bed_config.yaml")
        open(cfgp, "w", encoding="utf-8").write(
            "bed:\n  calibration:\n    tilt_deg: 27.399\n    tilt_source: probed\n"
            "    plane_fit:\n      at: '2026-09-10T10:57:19'\n      residual_rms_mm: 0.0917\n"
            "      frame_turn_deg: 7.406\n")
        r = S.read_probe_result(cfgp)
        check("교정 각도·잔차·회전", (r["probe_deg"], r["residual_mm"], r["turn_deg"])
              == (27.399, 0.0917, 7.406))
        check("출처 probed", r["source"] == "probed")

        print("[검증값 읽기]")
        def vfile(stamp, ns):
            pts = [("좌앞", 7.6, 9.0), ("우앞", 55.5, 9.0), ("우뒤", 55.5, 66.0), ("좌뒤", 7.6, 66.0),
                   ("중앙", 31.5, 37.5)]
            with open(os.path.join(d, f"bed_z_verify_{stamp}.txt"), "w", encoding="utf-8") as f:
                f.write("베드 Z 검증 x\n교시: x\n크기: 63.0 x 75.0 mm\n\n")
                for (nm, u, v), n in zip(pts, ns):
                    f.write(f"{nm}\tu={u:.1f}\tv={v:.1f}\tn={n:+.3f}\n")
                f.write("\n평균 +0.000mm  편차 0.000mm\n")
        vfile("20260910_105720", [10.0, 10.0, 3.0, 3.0, 6.5])     # 교정 자체의 기록 (1 초 뒤)
        check("교정 직후 20 초 안의 기록은 검증으로 안 침",
              S.read_verify_result("2026-09-10T10:57:19", root=d) is None)
        # v 방향 57 mm 에 0.1 mm 기울기 = 0.10°, 평균 +0.05
        vfile("20260910_110200", [0.0, 0.0, 0.1, 0.1, 0.05])
        r = S.read_verify_result("2026-09-10T10:57:19", root=d)
        check("교정 뒤 기록: 평균", r and abs(r["verify_mean_mm"] - 0.05) < 1e-9)
        check("남은 기울기 (평면 맞춤)", r and abs(r["verify_tilt_deg"] - 0.1005) < 0.002,
              f"{r and r['verify_tilt_deg']:.4f}")
        check("기준 안이면 통과", r and r["ok"] is True)
        vfile("20260910_111500", [0.0, 0.0, 0.4, 0.4, 0.2])
        r = S.read_verify_result("2026-09-10T10:57:19", root=d)
        check("가장 최근 기록을 쓴다, 기울기 0.40° 는 기준 밖", r and r["at"].endswith("11:15:00")
              and r["ok"] is False, f"{r and r['verify_tilt_deg']:.2f}")
        check("교정보다 앞선 기록뿐이면 None", S.read_verify_result("2026-09-10T12:00:00", root=d) is None)

        print("[배합 시각·분석 인자]")
        today = datetime(2026, 11, 6, 15, 0)
        check("HH:MM 은 오늘", S.parse_mix_time("09:40", today) == "2026-11-06T09:40:00")
        check("날짜까지", S.parse_mix_time("2026-11-07 08:05") == "2026-11-07T08:05:00")
        try:
            S.parse_mix_time("9시")
            check("못 읽는 형식은 ValueError", False)
        except ValueError:
            check("못 읽는 형식은 ValueError", True)
        st = S.new_state(d)
        st["blocks"]["d1_20"]["prints"][0]["start"] = "2026-11-06T10:30:00"
        st["blocks"]["d2_15"]["prints"][0]["start"] = "2026-11-07T10:30:00"
        st["mix_time"]["1"] = "2026-11-06T09:30:00"
        n = S.recompute_elapsed(st, 1)
        check("그날 시작한 장만 경과를 다시 낸다", n == 1 and st["blocks"]["d1_20"]["prints"][0]["elapsed_min"] == 60.0
              and st["blocks"]["d2_15"]["prints"][0]["elapsed_min"] is None)
        st["fields"].update(plate_w_mm="60", plate_h_mm="75", line_w="3.9")
        check("분석 인자: 0° 외곽선 원 = 판 실측 + 아래 뒤 + 선폭 W",
              S.analysis_args(st, "d1_0", 3) == ["--width-mm", "60", "--height-mm", "75", "--downhill", "back",
                                                 "--line-width", "3.9"])
        check("분석 인자: 20° 채움 = 판 실측만", S.analysis_args(st, "d1_20", 1) == ["--width-mm", "60",
                                                                               "--height-mm", "75"])
        st["fields"]["plate_h_mm"] = "x"
        check("판 실측이 숫자가 아니면 안 넘긴다", "--width-mm" not in S.analysis_args(st, "d1_20", 1))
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
