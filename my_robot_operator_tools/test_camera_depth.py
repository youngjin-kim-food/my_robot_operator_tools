#!/usr/bin/env python3
"""깊이로 평면 재기 시험: 답을 아는 가짜 장면(테이블 위 기운 판)을 그려서 잰다 (카메라·로봇 불필요).

  1. 평면 맞춤: 점이 평면 위에 있으면 법선·잔차가 맞다, 법선은 카메라 쪽
  2. 판 기울기: 쐐기 0/5/10/15/20° 를 0.3° 안으로, 판 중심 높이 1.5 mm 안으로, 내리막 방향 5° 안으로
  3. 판 낮은 변이 테이블에 거의 닿아도(쐐기에 얹힌 모양) 테이블로 번지지 않는다
  4. 판 크기가 대략 맞다 (가장자리를 깎으므로 조금 작게 나온다)
  5. 컬러 렌즈 왜곡이 있어도 누른 자리가 같은 면을 찾는다
  6. 거리가 안 잡힌 자리·사진 밖을 누르면 까닭을 말한다, 모서리를 눌러도 죽지 않는다
  7. 수평 대비 기울기 (가속도계), 가속도계가 없으면 None
  8. 저장·읽기 뒤에도 같은 답, 겹친 그림에 판 색이 칠해진다
  9. 찍기 프로세스가 실패하면 까닭이 전해진다
 10. 높이 지도: 20° 판 위의 3 mm 블록·2 mm 압출선을 30 cm 에서 재면 높이·폭·단면적·부피가 맞다,
     빈 판에서는 "구분되는 것 없음", 화면을 돌리면 지도도 180° 돈다, 그림·3D 보기 자료·점구름 파일
"""
import os
import shutil
import sys
import tempfile

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from my_robot_operator_tools import camera_depth as CD  # noqa: E402

OK = FAIL = 0
KD = [615.27, 615.27, 635.98, 399.29]
KC = [688.39, 688.81, 643.21, 357.14]
DC_REAL = [46.36964, -102.71432, -0.00057, -0.00004, 111.17572, 46.20279, -102.32217, 111.27143]
R_REAL = [[0.99999, -0.00337, -0.00289], [0.00337, 0.99999, -0.00175], [0.0029, 0.00174, 0.99999]]
T_REAL = [-14.019, 0.036, -2.062]
W, H = 1280, 800


def check(name, cond, extra=""):
    global OK, FAIL
    if cond:
        OK += 1
        print(f"  ok   {name}")
    else:
        FAIL += 1
        print(f"  FAIL {name} {extra}")


def unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


def rot(axis, deg):
    a, t = unit(axis), np.radians(deg)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(t) * k + (1 - np.cos(t)) * k @ k


def make_scene(alpha, height=None, psi=30.0, dist=600.0, noise=0.4, dc=None, accel=True, holes=0.02, seed=1,
               plate=(63.0, 75.0), gap=3.0, blur=0, wavy=0.0, deposit=None, face=None):
    """테이블 위에 alpha 도 기운 판. height=None 이면 낮은 변이 테이블에서 gap mm (쐐기에 얹힌 모양).
    돌려주는 것: (Scene, 참값 dict)"""
    rng = np.random.default_rng(seed)
    n_t = rot([0, 0, 1], 8) @ unit([0.0, -np.sin(np.radians(35)), -np.cos(np.radians(35))])   # 비스듬히 내려다봄
    c_t = np.array([0.0, 0.0, dist])
    e1 = unit(np.cross(n_t, [0, 0, 1]))
    e2 = np.cross(n_t, e1)
    axis = np.cos(np.radians(psi)) * e1 + np.sin(np.radians(psi)) * e2          # 판의 수평 변 방향
    n_p = rot(axis, alpha) @ n_t
    if face is not None:        # 카메라가 판을 보는 각도를 정한다: 판 법선과 시선 사이가 face 도 (0 = 정면)
        a, b = n_p, rot([1, 0, 0], face) @ np.array([0.0, 0.0, -1.0])
        v, c = np.cross(a, b), float(a @ b)
        k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
        turn = np.eye(3) + k + k @ k / (1 + c)
        n_t, e1, e2 = turn @ n_t, turn @ e1, turn @ e2
        axis = np.cos(np.radians(psi)) * e1 + np.sin(np.radians(psi)) * e2
        n_p = rot(axis, alpha) @ n_t
    pb = np.cross(n_p, axis)
    hw, hh = plate[0] / 2, plate[1] / 2
    if height is None:
        height = gap + hh * np.sin(np.radians(alpha))
    c_p = c_t + 20 * e1 - 15 * e2 + height * n_t
    u, v = np.meshgrid(np.arange(W, dtype=float), np.arange(H, dtype=float))
    rays = np.dstack([(u - KD[2]) / KD[0], (v - KD[3]) / KD[1], np.ones_like(u)])
    s_t = (n_t @ c_t) / (rays @ n_t)
    s_p = (n_p @ c_p) / (rays @ n_p)
    hit = rays * s_p[..., None] - c_p
    on = (np.abs(hit @ axis) <= hw) & (np.abs(hit @ pb) <= hh) & (s_p > 0)
    depth = np.where(on, s_p, s_t)
    if deposit is not None:                                 # 판 위에 쌓인 것: deposit(a, b) = 판에서의 높이 [mm]
        aa, bb = np.meshgrid(np.arange(-hw, hw, 0.04), np.arange(-hh, hh, 0.04))
        top = deposit(aa, bb)
        m = top > 0
        for frac in np.linspace(1.0, 0.0, 16):              # 속을 채워 옆면도 보이게
            pts = c_p + aa[m][:, None] * axis + bb[m][:, None] * pb + (frac * top[m])[:, None] * n_p
            fu, fv = KD[0] * pts[:, 0] / pts[:, 2] + KD[2], KD[1] * pts[:, 1] / pts[:, 2] + KD[3]
            uu, vv = np.rint(fu).astype(int), np.rint(fv).astype(int)
            k = (uu >= 0) & (uu < W) & (vv >= 0) & (vv < H) & (np.abs(fu - uu) < 0.2) & (np.abs(fv - vv) < 0.2)
            near = np.full(W * H, np.inf)                   # 화소 가운데를 지나는 점만 (가장 가까운 것이 보인다)
            np.minimum.at(near, vv[k] * W + uu[k], pts[k, 2])
            depth = np.minimum(depth, near.reshape(H, W))
    if blur:                                                # 스테레오 깊이는 단차를 몇 화소에 걸쳐 뭉갠다
        import cv2
        depth = cv2.blur(depth, (blur, blur))
    if wavy:                                                # 실제 깊이의 느린 일렁임 (수십 화소 파장)
        depth = depth + wavy * np.sin(u / 23.0 + 1.0) * np.cos(v / 31.0)
    depth = depth + rng.normal(0, noise, depth.shape)
    depth[rng.random(depth.shape) < holes] = 0
    depth[(s_t <= 0) | (depth > 5000)] = 0
    down = pb if pb @ n_t < 0 else -pb
    meta = {"Kd": KD, "Kc": KC, "Dc": dc or [0.0] * 8, "R": R_REAL, "t": T_REAL,
            "accel": (9.6 * n_t).tolist() if accel else None, "at": "2026-11-30T21:00:00", "frames": 20}
    sc = CD.Scene(depth.astype(np.float32), np.full((720, 1280, 3), 90, np.uint8), meta)
    truth = {"n_t": n_t, "n_p": n_p, "c_p": c_p, "c_t": c_t, "down": down, "height": height, "e1": e1, "e2": e2,
             "axis": axis, "pb": pb}
    return sc, truth


def ang(a, b):
    return float(np.degrees(np.arccos(np.clip(abs(unit(a) @ unit(b)), 0, 1))))


def tap(sc, p):
    return tuple(sc.to_color(np.array([p]))[0])


def main():
    print("1. 평면 맞춤")
    rng = np.random.default_rng(0)
    n0, c0 = unit([0.2, -0.5, -0.84]), np.array([10.0, -20.0, 500.0])
    a, b = unit(np.cross(n0, [1, 0, 0])), np.cross(n0, unit(np.cross(n0, [1, 0, 0])))
    pts = c0 + rng.uniform(-40, 40, (3000, 1)) * a + rng.uniform(-40, 40, (3000, 1)) * b
    n, c, rms = CD.fit_plane(pts)
    check("법선·잔차", ang(n, n0) < 1e-6 and rms < 1e-6 and np.linalg.norm(c - pts.mean(0)) < 1e-9, f"{ang(n, n0)} {rms}")
    check("법선은 카메라 쪽", n @ c < 0)
    n, c, rms = CD.fit_plane(pts + rng.normal(0, 0.5, (3000, 1)) * n0)
    check("잡음 0.5 mm 면 잔차 0.5 mm", abs(rms - 0.5) < 0.05 and ang(n, n0) < 0.05, f"{rms:.3f} {ang(n, n0):.3f}")

    print("2. 판 기울기 (판을 60 mm 띄움)")
    for alpha in (0, 5, 10, 15, 20):
        sc, t = make_scene(alpha, height=60.0)
        plate = sc.plane_at(*tap(sc, t["c_p"]), compact=True)
        ref = sc.plane_at(*tap(sc, t["c_t"] - 120 * t["e1"] + 60 * t["e2"]))
        c = CD.compare(plate, ref)
        check(f"{alpha:2d}°: 기울기 {c['tilt_deg']:.2f}", abs(c["tilt_deg"] - alpha) < 0.3, f"법선 오차 {ang(plate['n'], t['n_p']):.2f}")
        check(f"{alpha:2d}°: 높이 {c['height_mm']:.1f} mm", abs(c["height_mm"] - 60.0) < 1.5)
        if alpha >= 5:
            check(f"{alpha:2d}°: 내리막 방향", c["downhill"] is not None and c["downhill"] @ t["down"] > np.cos(np.radians(5)),
                  str(None if c["downhill"] is None else np.degrees(np.arccos(np.clip(c["downhill"] @ t["down"], -1, 1)))))
        if alpha == 20:
            check("판 점 개수·잔차", plate["points"] > 1200 and 0.2 < plate["rms"] < 0.7, f"{plate['points']} {plate['rms']:.2f}")
            check("잰 자리는 판 안의 원 (판 너비보다 작다)", 48 < plate["size_mm"][1] <= plate["size_mm"][0] <= 63,
                  str(plate["size_mm"]))
            inplate = (np.abs((sc.P[plate["mask"]] - t["c_p"]) @ t["axis"]) <= 31.5) & \
                      (np.abs((sc.P[plate["mask"]] - t["c_p"]) @ t["pb"]) <= 37.5)
            check("원 안의 점은 전부 판 위", inplate.all(), f"{(~inplate).sum()} 개가 판 밖")
            full = sc.plane_at(*tap(sc, t["c_p"]))
            check("기준면 방식으로 재면 판 전체", 62 < full["size_mm"][0] <= 77 and 50 < full["size_mm"][1] <= 65
                  and ang(full["n"], t["n_p"]) < 0.2, str(full["size_mm"]))
            check("기준면은 넓다", ref["points"] > 50000 and ang(ref["n"], t["n_t"]) < 0.1, f"{ref['points']}")
            check("카메라에서 거리", abs(plate["distance_mm"] - np.linalg.norm(t["c_p"])) < 3)
            lvl = sc.tilt_from_level(plate)
            check("수평 대비 기울기 (가속도계)", abs(lvl - 20) < 0.3 and sc.tilt_from_level(ref) < 0.2, str(lvl))
            d2 = CD.downhill_from_up(plate, sc.up)
            check("가속도계로도 내리막 방향", d2 @ t["down"] > np.cos(np.radians(5)))
            s = CD.plane_summary(sc, plate)
            check("요약은 숫자만", isinstance(s["points"], int) and len(s["normal"]) == 3 and isinstance(s["rms_mm"], float))
            img = CD.draw_overlay(sc, plate, ref, c["downhill"], "tilt 20.0 deg")
            purple = (np.abs(img.astype(int) - np.array(CD.PLATE_BGR)).sum(2) < 140).sum()
            green = (np.abs(img.astype(int) - np.array(CD.REF_BGR)).sum(2) < 140).sum()
            check("겹친 그림: 판 보라·기준면 초록", img.shape == sc.color.shape and purple > 1500 and green > 30000,
                  f"{purple} {green}")
            tmp = tempfile.mkdtemp(prefix="camdepth_")
            try:
                sc.save(os.path.join(tmp, "s.npz"))
                sc2 = CD.Scene.load(os.path.join(tmp, "s.npz"))
                p2 = sc2.plane_at(*tap(sc2, t["c_p"]), compact=True)
                check("저장·읽기 뒤 같은 답", ang(p2["n"], plate["n"]) < 1e-3 and p2["points"] == plate["points"]
                      and sc2.color.shape == (720, 1280, 3) and sc2.meta["frames"] == 20)
            finally:
                shutil.rmtree(tmp, ignore_errors=True)

    print("3. 낮은 변이 테이블에 거의 닿은 판 (쐐기에 얹힌 모양, 판 두께 3 mm)")
    for alpha in (5, 10, 20):
        sc, t = make_scene(alpha)
        plate = sc.plane_at(*tap(sc, t["c_p"]), compact=True)
        ref = sc.plane_at(*tap(sc, t["c_t"] - 120 * t["e1"] + 60 * t["e2"]))
        c = CD.compare(plate, ref)
        check(f"{alpha:2d}°: 기울기 {c['tilt_deg']:.2f}, 잰 자리 {plate['size_mm'][0]:.0f}x{plate['size_mm'][1]:.0f}",
              abs(c["tilt_deg"] - alpha) < 0.4 and plate["size_mm"][0] < 66, f"점 {plate['points']}")
        check(f"{alpha:2d}°: 높이 {c['height_mm']:.1f} (참 {t['height']:.1f})", abs(c["height_mm"] - t["height"]) < 1.5)
    for alpha, dist, th in ((5, 500, 3.0), (10, 500, 3.0), (20, 500, 3.0), (20, 600, 3.0), (10, 600, 2.0), (20, 500, 2.0)):
        sc, t = make_scene(alpha, dist=float(dist), gap=th, blur=5, wavy=0.25, noise=0.3)
        plate = sc.plane_at(*tap(sc, t["c_p"]), compact=True)
        ref = sc.plane_at(*tap(sc, t["c_t"] - 120 * t["e1"] + 60 * t["e2"]))
        c = CD.compare(plate, ref)
        dp = sc.P[plate["mask"]] - t["c_p"]
        outside = int(((np.abs(dp @ t["axis"]) > 31.5) | (np.abs(dp @ t["pb"]) > 37.5)).sum())
        check(f"단차 뭉개짐·일렁임, {alpha}° {dist} mm 두께 {th}: 기울기 {c['tilt_deg']:.2f} (점 {plate['points']}, 판 밖 {outside})",
              abs(c["tilt_deg"] - alpha) < 0.6 and outside <= 0.02 * plate["points"], f"잰 자리 {plate['size_mm']}")
        off = sc.plane_at(*tap(sc, t["c_p"] + 12 * t["axis"] - 15 * t["down"]), compact=True)
        c2 = CD.compare(off, ref)
        check(f"  가운데서 벗어나 눌러도: {c2['tilt_deg']:.2f}", abs(c2["tilt_deg"] - alpha) < 0.8, f"점 {off['points']}")
    sc, t = make_scene(20, dist=450.0)
    c = CD.compare(sc.plane_at(*tap(sc, t["c_p"]), compact=True), sc.plane_at(*tap(sc, t["c_t"] - 100 * t["e1"])))
    check(f"가까이(45 cm): {c['tilt_deg']:.2f}", abs(c["tilt_deg"] - 20) < 0.3)
    sc, t = make_scene(20, dist=900.0, noise=1.2)
    c = CD.compare(sc.plane_at(*tap(sc, t["c_p"]), compact=True), sc.plane_at(*tap(sc, t["c_t"] - 150 * t["e1"])))
    check(f"멀리(90 cm, 잡음 1.2 mm): {c['tilt_deg']:.2f}", abs(c["tilt_deg"] - 20) < 0.8)

    print("5. 컬러 렌즈 왜곡")
    sc, t = make_scene(15, height=60.0, dc=DC_REAL)
    plate = sc.plane_at(*tap(sc, t["c_p"]), compact=True)
    check("왜곡이 있어도 같은 판", ang(plate["n"], t["n_p"]) < 0.3)
    u, v = tap(sc, t["c_p"])
    check("판 중심이 컬러 화면 안", 0 < u < 1280 and 0 < v < 720, f"{u} {v}")

    print("6. 못 재는 자리")
    sc, t = make_scene(20, height=60.0)
    u, v = tap(sc, t["c_p"])
    sc.depth[:] = sc.depth                                  # (그대로)
    hole = CD.Scene(np.where(np.hypot(*np.meshgrid(np.arange(W) - 640, np.arange(H) - 400)) < 60, 0, sc.depth),
                    sc.color, sc.meta)
    try:
        hole.plane_at(*tap(sc, t["c_t"]))                   # 화면 한가운데 = 구멍
        check("거리가 안 잡힌 자리", False, "예외가 안 났다")
    except CD.DepthError as exc:
        check("거리가 안 잡힌 자리는 까닭을 말한다", "거리가 안 잡혔" in str(exc), str(exc))
    for name, p in (("판 모서리", t["c_p"] + 31.0 * t["axis"] + 37.0 * t["pb"]), ("판 변", t["c_p"] + 31.4 * t["axis"])):
        try:
            pl = sc.plane_at(*tap(sc, p))
            near = min(ang(pl["n"], t["n_p"]), ang(pl["n"], t["n_t"]))
            check(f"{name}를 눌러도 판이나 테이블 중 하나", near < 0.5, f"{near:.2f}")
        except CD.DepthError as exc:
            check(f"{name}: 까닭을 말하고 거부", "모서리" in str(exc) or "작습니다" in str(exc), str(exc))
    empty = CD.Scene(np.zeros((H, W), np.float32), sc.color, sc.meta)
    try:
        empty.plane_at(640, 360)
        check("깊이가 하나도 없으면 거부", False)
    except CD.DepthError:
        check("깊이가 하나도 없으면 거부", True)

    print("7. 가속도계 없음")
    sc, t = make_scene(10, height=60.0, accel=False)
    check("수평 대비는 None", sc.up is None and sc.tilt_from_level(sc.plane_at(*tap(sc, t["c_p"]))) is None)

    print("9. 찍기 프로세스 실패")
    real = CD.capture_to_file

    def boom(path, n=0):
        raise CD.DepthError("카메라를 못 열었습니다 (시험)")
    CD.capture_to_file = boom
    try:
        import contextlib
        import io
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            rc = CD.main(["--capture", "/nonexistent/x.npz"])
        check("실패하면 종료 1 + DEPTH_ERROR 줄", rc == 1 and "DEPTH_ERROR: 카메라를 못 열었습니다 (시험)" in out.getvalue())
    finally:
        CD.capture_to_file = real

    print("10. 높이 지도 (30 cm, 20° 판을 정면에서, 판 위에 3 mm 블록과 폭 4·높이 2 mm 압출선)")

    def deposit(a, b):
        block = np.where((np.abs(a - 15) <= 5) & (np.abs(b + 10) <= 5), 3.0, 0.0)
        bead = np.where(np.abs(a) <= 20, 2.0 * np.sqrt(np.clip(1 - ((b - 15) / 2.0) ** 2, 0, None)), 0.0)
        return np.maximum(block, bead)
    vol = 300 + np.pi * 2 * 2 / 2 * 40
    sc, t = make_scene(20, height=60.0, dist=300.0, noise=0.15, deposit=deposit, face=0)
    empty_spot = t["c_p"] - 20 * t["axis"] - 5 * t["pb"]
    plate = sc.plane_at(*tap(sc, empty_spot), compact=True)
    check(f"판 평면은 블록·압출선을 피해 맞는다 ({ang(plate['n'], t['n_p']):.2f}°)", ang(plate["n"], t["n_p"]) < 0.3)
    valid0, P0 = sc.valid.copy(), sc.P.copy()
    hm = CD.height_map(sc, plate)
    check("높이 지도를 만들어도 장면(잡힌 점·좌표)은 그대로다", np.array_equal(sc.valid, valid0) and np.array_equal(sc.P, P0),
          f"valid {valid0.mean():.3f} → {sc.valid.mean():.3f}")
    table = sc.plane_at(*tap(sc, t["c_t"] - 120 * t["e1"] + 60 * t["e2"]))
    check(f"지도를 만든 뒤에도 판 밖(테이블)을 누를 수 있다 (점 {table['points']}개)", table["points"] > 1000)
    check(f"격자 0.5 mm, 판 잡음 {hm['noise_mm']:.2f} mm, 판 안 채움 {hm['filled']:.2f}, 보는 각도 {hm['view_deg']:.0f}°",
          hm["g"] == 0.5 and hm["noise_mm"] < 0.3 and hm["filled"] > 0.95 and hm["view_deg"] < 12)

    def cell(p, m=None):
        m = m or hm
        return ((p - m["o"]) @ m["e1"] - m["x0"]) / m["g"], ((p - m["o"]) @ m["e2"] - m["y0"]) / m["g"]

    def pp(a, b):
        return t["c_p"] + a * t["axis"] + b * t["pb"]
    m1 = CD.profile_metrics(*CD.profile(hm, cell(pp(3, -10)), cell(pp(27, -10))))
    check(f"블록 높이 {m1['plateau_mm']} (참 3.0)", m1["plateau_mm"] is not None and abs(m1["plateau_mm"] - 3.0) < 0.2, str(m1))
    check(f"블록 폭 {m1['width_half_mm']} (참 10)", abs(m1["width_half_mm"] - 10) < 0.8)
    check(f"블록 단면적 {m1['area_mm2']} (참 30)", abs(m1["area_mm2"] - 30) < 3)
    m2 = CD.profile_metrics(*CD.profile(hm, cell(pp(0, 7)), cell(pp(0, 23))))
    check(f"압출선 높이 {m2['peak_mm']} (참 2.0)", abs(m2["peak_mm"] - 2.0) < 0.3, str(m2))
    check(f"압출선 반높이 폭 {m2['width_half_mm']} (참 3.46)", abs(m2["width_half_mm"] - 3.46) < 0.6)
    check(f"압출선 바닥 폭 {m2['width_base_mm']} (참 4.0)", abs(m2["width_base_mm"] - 4.0) < 0.8)
    check(f"압출선 단면적 {m2['area_mm2']} (참 6.28)", abs(m2["area_mm2"] - 6.28) < 1.0)
    check(f"정면에서는 가려진 곳이 거의 없다 ({m2['hidden_mm']} mm)", m2["hidden_mm"] <= 0.5)
    check(f"부피 {hm['volume_mm3']:.0f} mm3 (참 {vol:.0f})", abs(hm["volume_mm3"] - vol) < 0.10 * vol)
    check(f"쌓인 넓이 {hm['area_mm2']:.0f} mm2 (참 260, 가장자리 칸만큼 넓게 나온다)", 250 < hm["area_mm2"] < 305)
    check(f"가장 높은 곳 {hm['max_mm']:.2f}", abs(hm["max_mm"] - 3.0) < 0.35)
    m3 = CD.profile_metrics(*CD.profile(hm, cell(pp(-28, -30)), cell(pp(-8, -30))))
    check("빈 판 위의 선은 '구분되는 것 없음'", m3["width_half_mm"] is None and m3["area_mm2"] is None and abs(m3["base_mm"]) < 0.2, str(m3))
    try:
        CD.profile(hm, (10, 10), (11, 10))
        check("너무 짧은 선은 거부", False)
    except CD.DepthError:
        check("너무 짧은 선은 거부", True)
    hm2 = CD.height_map(sc, plate, rot180=True)
    both = np.isfinite(hm2["h"]) & np.isfinite(hm["h"][::-1, ::-1])
    same = np.abs(hm2["h"] - hm["h"][::-1, ::-1])[both] < 1e-3 if hm2["h"].shape == hm["h"].shape else np.zeros(1, bool)
    check(f"화면을 돌리면 지도도 180° 돈다 (같은 칸 {same.mean():.3f})", same.mean() > 0.98 and abs(hm2["volume_mm3"] - hm["volume_mm3"]) < 0.03 * vol)
    m4 = CD.profile_metrics(*CD.profile(hm2, cell(pp(0, 7), hm2), cell(pp(0, 23), hm2)))
    check("돌린 지도에서도 같은 단면", abs(m4["peak_mm"] - m2["peak_mm"]) < 0.1 and abs(m4["area_mm2"] - m2["area_mm2"]) < 0.5)
    img, scale, hmax = CD.render_height_map(hm)
    check("그림 크기 = 격자 x 배율 + 색 눈금", img.shape == (hm["h"].shape[0] * scale, hm["h"].shape[1] * scale + 74, 3)
          and hmax == np.ceil(hm["max_mm"]), f"{img.shape} {scale} {hmax}")
    cx, cy = cell(pp(15, -10))
    bx, by = cell(pp(-20, -5))
    hot, cold = img[int(cy * scale), int(cx * scale)].astype(int), img[int(by * scale), int(bx * scale)].astype(int)
    check("블록은 붉게, 판은 푸르게", hot[2] > 150 and hot[0] < 120 and cold[0] > cold[2], f"{hot} {cold}")
    sv = CD.surface_for_view(hm)
    import json as _json
    check("3D 보기 자료: 2만 점 이하, JSON 으로 나간다", sv["nx"] * sv["ny"] == len(sv["h"]) <= 20000 and _json.dumps(sv)[:1] == "{"
          and max(v for v in sv["h"] if v is not None) > 2.5)
    tmp = tempfile.mkdtemp(prefix="camdepth_")
    try:
        path = os.path.join(tmp, "cloud.ply")
        n = CD.write_ply(path, sc, hm)
        raw = open(path, "rb").read()
        head, body = raw.split(b"end_header\n", 1)
        check("점구름 파일: 머리말의 점 개수와 크기가 맞다", (b"element vertex %d" % n) in head and len(body) == n * 15 and n > 5000, f"{n} {len(body)}")
        rec = np.frombuffer(body, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
        check("점구름의 높이 범위", 2.5 < rec["z"].max() < 3.6 and rec["z"].min() > -5.1)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)

    print("11. 비스듬히 보면 (판 법선에서 40°): 높은 것 뒤가 가려진다")
    sc, t = make_scene(20, height=60.0, dist=300.0, noise=0.15, deposit=deposit, face=40)
    plate = sc.plane_at(*tap(sc, t["c_p"] - 20 * t["axis"] - 5 * t["pb"]), compact=True)
    hmo = CD.height_map(sc, plate)
    check(f"보는 각도 {hmo['view_deg']:.0f}° (누른 자리가 화면 가운데가 아니라 40° 에서 조금 다르다)", 33 < hmo["view_deg"] < 52)
    mo = [CD.profile_metrics(*CD.profile(hmo, cell(pp(0, 7), hmo), cell(pp(0, 23), hmo))),
          CD.profile_metrics(*CD.profile(hmo, cell(pp(3, -10), hmo), cell(pp(27, -10), hmo))),
          CD.profile_metrics(*CD.profile(hmo, cell(pp(15, -22), hmo), cell(pp(15, 2), hmo)))]
    check(f"압출선·블록 높이는 그대로 ({mo[0]['peak_mm']}, {mo[1]['plateau_mm']})", abs(mo[0]["peak_mm"] - 2.0) < 0.35
          and abs(mo[1]["plateau_mm"] - 3.0) < 0.25, str(mo[0]))
    hid = max(m["hidden_mm"] for m in mo)
    check(f"가려진 구간을 알린다 (가장 큰 것 {hid} mm, 3 mm 블록이면 약 2.5)", 1.2 < hid < 4.0, str([m["hidden_mm"] for m in mo]))
    worst = max(mo[1:], key=lambda m: m["hidden_mm"])
    check(f"폭은 '적어도': {worst['width_base_mm']} <= 참 10 <= 폭 + 가려진 길이 {worst['width_base_mm'] + worst['hidden_mm']:.1f}",
          worst["width_base_mm"] <= 10.8 and worst["width_base_mm"] + worst["hidden_mm"] >= 9.5, str(worst))
    check(f"가려진 곳을 지어내 메우지 않는다 (부피 {hmo['volume_mm3']:.0f} <= 참 {vol:.0f} 의 1.08배)", hmo["volume_mm3"] < 1.08 * vol
          and hmo["filled"] < hm["filled"])
    sc, t = make_scene(20, height=60.0, dist=600.0, noise=0.4, deposit=deposit, face=0)
    hm6 = CD.height_map(sc, sc.plane_at(*tap(sc, t["c_p"] - 20 * t["axis"] - 5 * t["pb"]), compact=True))
    check(f"60 cm 에서는 격자 1 mm, 부피 {hm6['volume_mm3']:.0f} (참 {vol:.0f}, 거칠다)", hm6["g"] == 1.0 and abs(hm6["volume_mm3"] - vol) < 0.3 * vol)

    print(f"\n{OK} 통과, {FAIL} 실패")
    return 1 if FAIL else 0


if __name__ == "__main__":
    raise SystemExit(main())
