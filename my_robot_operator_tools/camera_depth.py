#!/usr/bin/env python3
"""관제 카메라의 깊이 영상으로 평면 재기 (2026-11-30).

Orbbec Gemini 2 의 깊이 영상에서 사용자가 누른 자리의 평평한 면(판 윗면, 테이블)을 찾아 평면으로 맞추고,
두 면 사이의 각도·높이·내리막 방향을 낸다. 학습 없음: 깊이 → 3차원 점 → 최소제곱 평면.

  1. 찍기 (`capture_to_file`, Orbbec SDK): 깊이 1280x800 을 여러 장 평균 + 컬러 한 장 + 보정값 + 가속도계.
     SDK 가 카메라를 통째로 잡으므로 **따로 띄운 프로세스**로 돌린다 (`python3 camera_depth.py --capture 파일`).
     끝나면 카메라가 완전히 놓이고, SDK 가 죽어도 웹 서버는 산다.
  2. 누른 자리 → 깊이 점 (`Scene.seed_at`): 깊이 점을 전부 컬러 화면에 투영해 두고 가장 가까운 점을 고른다.
  3. 면 키우기 (`Scene.grow_plane`): 씨앗 둘레로 평면을 맞추고, 그 평면에 붙어 있고 이어진 점만 모아 다시 맞춘다.
     판은 그 안에서 누른 자리를 품는 가장 큰 원만 쓴다 (얇은 판은 낮은 변 너머 받침으로 영역이 번지기 때문).
  4. 비교 (`compare`): 판 기울기(기준면 대비), 누른 자리의 높이, 내리막 방향. 가속도계로 수평 대비 기울기도 (대략).

좌표: 깊이 카메라 기준 mm (x 오른쪽, y 아래, z 앞). 로봇 좌표가 아니다 (카메라 위치 보정 전).

⚠️ 정확도: 평면 맞춤 잔차와 점 개수를 같이 보여 준다. 노즐 간격(0.1 mm)을 대신하지 못한다. 교시·프로브 검산용.
⚠️ 가속도계는 보정이 안 된 값이라(크기가 9.8 이 아니라 9.6 근처) 수평 대비 기울기는 ±1° 쯤 틀릴 수 있다.
"""
import argparse
import json
import os
import subprocess
import sys
import time
from datetime import datetime

import numpy as np

DEPTH_W, DEPTH_H, COLOR_W, COLOR_H, FPS = 1280, 800, 1280, 720, 15
N_FRAMES = 20               # 평균할 깊이 장수
SETTLE_S = 1.5              # 켠 뒤 노출이 잡힐 때까지 버리는 시간
MIN_FRAMES_VALID = 0.5      # 이 비율 이상의 장에서 거리가 잡힌 화소만 쓴다
BASELINE_MM = 50.0          # Gemini 2 적외선 카메라 사이 거리 (깊이 잡음 모형용)
DISPARITY_NOISE_PX = 0.08   # 한 장의 시차 잡음 (실측: 1 m 에서 시간 표준편차 약 2.6 mm)
TOL_MIN_MM = 0.8            # 평면에 붙었다고 보는 거리 tol 의 하한
TOL_K = 2.5                 # tol = 누른 자리 둘레에서 잰 잔차 크기(중앙값 절대편차 × 1.4826) 의 이 배수
TOL_SIGMA_LO = 1.0          # 다만 한 장 잡음 모형의 이 배수보다 작지 않고
TOL_SIGMA_HI = 4.0          # 이 배수(적어도 TOL_HI_MIN_MM)보다 크지 않게
TOL_HI_MIN_MM = 3.0
LOCAL_RADIUS_MM = 25.0      # 잔차 크기를 재는 둘레의 반지름
LOCAL_RADIUS_PX = 25
SEED_RADIUS_PX = 8
TAP_RADIUS_PX = 6
ERODE_PX = 3                # 면 가장자리(깊이가 번지는 곳)를 이만큼 깎고 마지막 맞춤
DISC_GRID_MM = 2.0          # 판 위 원을 찾는 격자
DISC_WINDOW_MM = 250.0      # 누른 자리에서 이 거리 안에서만 찾는다
DISC_MARGIN_MM = 3.0        # 원을 변에서 이만큼 안쪽으로
DISC_UPHILL_MIN_DEG = 2.0   # 면이 이보다 기울었을 때만 오르막 쪽 원을 고른다
MIN_POINTS = 200
CAPTURE_TIMEOUT_S = 40
SDK_CWD = os.path.join(os.path.expanduser("~"), ".cache", "my_robot_operator_tools", "orbbec")


class DepthError(Exception):
    """사용자에게 그대로 보여 줄 수 있는 실패 까닭."""


# ─────────────────────────── 찍기 (Orbbec SDK, 따로 띄운 프로세스) ───────────────────────────

def capture_to_file(path, n_frames=N_FRAMES):
    """SDK 로 깊이 n 장 평균 + 컬러 + 보정값 + 가속도계를 npz 로 쓴다. 이 함수는 카메라를 통째로 잡는다."""
    import cv2
    try:
        import pyorbbecsdk as ob
    except ImportError as exc:
        raise DepthError("파이썬용 Orbbec SDK 가 없습니다 (pip install --user --no-deps pyorbbecsdk2)") from exc
    try:
        ob.Context.set_logger_level(ob.OBLogLevel.ERROR)
    except Exception:                                    # noqa: BLE001  (로그 수준은 못 바꿔도 된다)
        pass
    try:
        pipe = ob.Pipeline()
    except Exception as exc:                             # noqa: BLE001
        raise DepthError("카메라를 못 열었습니다 (USB 연결, OrbbecViewer 가 켜져 있는지 확인)") from exc
    cfg = ob.Config()
    dp = pipe.get_stream_profile_list(ob.OBSensorType.DEPTH_SENSOR).get_video_stream_profile(
        DEPTH_W, DEPTH_H, ob.OBFormat.Y16, FPS)
    cp = pipe.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR).get_video_stream_profile(
        COLOR_W, COLOR_H, ob.OBFormat.MJPG, FPS)
    cfg.enable_stream(dp)
    cfg.enable_stream(cp)
    try:
        cfg.enable_accel_stream()
    except Exception:                                    # noqa: BLE001  (가속도계가 없어도 잰다)
        pass
    cfg.set_frame_aggregate_output_mode(ob.OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE)
    try:
        pipe.enable_frame_sync()
    except Exception:                                    # noqa: BLE001
        pass
    pipe.start(cfg)
    try:
        info = pipe.get_device().get_device_info()
        depths, accel, color_jpeg = [], [], None
        t0 = time.monotonic()
        while len(depths) < n_frames:
            if time.monotonic() - t0 > SETTLE_S + n_frames / FPS + 12:
                break
            fs = pipe.wait_for_frames(1000)
            if fs is None:
                continue
            d, c = fs.get_depth_frame(), fs.get_color_frame()
            if d is None or c is None or time.monotonic() - t0 < SETTLE_S:
                continue
            a = fs.get_accel_frame()
            if a is not None:
                v = a.get_value()
                accel.append((v.x, v.y, v.z))
            arr = np.frombuffer(d.get_data(), dtype=np.uint16).reshape(d.get_height(), d.get_width())
            depths.append(arr.astype(np.float32) * float(d.get_depth_scale()))
            color_jpeg = np.frombuffer(c.get_data(), np.uint8).copy()
        if len(depths) < max(3, n_frames // 2):
            raise DepthError(f"깊이 영상이 {len(depths)}장만 들어왔습니다 (USB 3.0 포트인지 확인)")
        if cv2.imdecode(color_jpeg, cv2.IMREAD_COLOR) is None:
            raise DepthError("컬러 영상을 못 읽었습니다")
        p = pipe.get_camera_param()
    finally:
        pipe.stop()
    stack = np.stack(depths)
    ok = stack > 0
    cnt = ok.sum(0)
    mean = (stack * ok).sum(0) / np.maximum(cnt, 1)
    keep = cnt >= np.ceil(len(depths) * MIN_FRAMES_VALID)
    var = ((stack - mean) ** 2 * ok).sum(0) / np.maximum(cnt - 1, 1)
    noise = float(np.median(np.sqrt(var[keep & (cnt > 1)]))) if (keep & (cnt > 1)).any() else 0.0
    di, ci, dc, ex = p.depth_intrinsic, p.rgb_intrinsic, p.rgb_distortion, p.transform
    meta = {
        "at": datetime.now().isoformat(timespec="seconds"),
        "camera": info.get_name(), "serial": info.get_serial_number(), "firmware": info.get_firmware_version(),
        "sdk": ob.get_version(), "frames": len(depths), "fps": FPS,
        "temporal_noise_median_mm": round(noise, 3),
        "Kd": [di.fx, di.fy, di.cx, di.cy], "Kc": [ci.fx, ci.fy, ci.cx, ci.cy],
        "Dc": [dc.k1, dc.k2, dc.p1, dc.p2, dc.k3, dc.k4, dc.k5, dc.k6],
        "R": np.array(ex.rot, float).reshape(3, 3).tolist(), "t": np.array(ex.transform, float).tolist(),
        "accel": np.mean(accel, axis=0).tolist() if accel else None, "accel_n": len(accel),
    }
    np.savez_compressed(path, depth=np.where(keep, mean, 0).astype(np.float32), color_jpeg=color_jpeg,
                        meta=json.dumps(meta, ensure_ascii=False))
    return meta


def capture_subprocess(timeout=CAPTURE_TIMEOUT_S, out_dir=None):
    """따로 띄운 프로세스로 찍고 Scene 을 돌려준다. 실패하면 DepthError (까닭은 그 프로세스가 말한 것)."""
    import tempfile
    fd, path = tempfile.mkstemp(prefix="camdepth_", suffix=".npz", dir=out_dir)
    os.close(fd)
    try:
        try:
            os.makedirs(SDK_CWD, exist_ok=True)             # SDK 가 실행 폴더에 Log/ 를 만든다: 소스 폴더 말고 여기에
            r = subprocess.run([sys.executable, os.path.abspath(__file__), "--capture", path],
                               capture_output=True, text=True, timeout=timeout, stdin=subprocess.DEVNULL, cwd=SDK_CWD)
        except subprocess.TimeoutExpired as exc:
            raise DepthError(f"카메라가 {timeout}초 안에 응답하지 않았습니다") from exc
        if r.returncode != 0:
            why = [ln[len("DEPTH_ERROR: "):] for ln in r.stdout.splitlines() if ln.startswith("DEPTH_ERROR: ")]
            raise DepthError(why[-1] if why else f"깊이 찍기 실패 (종료 {r.returncode}): "
                             + (r.stderr.strip().splitlines() or ["까닭 모름"])[-1][:200])
        return Scene.load(path)
    finally:
        try:
            os.remove(path)
        except OSError:
            pass


# ─────────────────────────── 장면: 깊이 → 3차원 점, 누른 자리, 면 ───────────────────────────

def fit_plane(pts):
    """점 (N,3) → (법선, 중심, 잔차 RMS). 법선은 카메라 쪽(중심에서 원점 방향)을 본다."""
    pts = np.asarray(pts, np.float64)
    c = pts.mean(0)
    w, v = np.linalg.eigh(np.cov((pts - c).T))
    n = v[:, 0]
    if n @ c > 0:
        n = -n
    return n, c, float(np.sqrt(max(w[0], 0.0) * (len(pts) - 1) / len(pts)))


class Scene:
    """찍은 한 장면. depth: (H,W) mm (0 = 못 잼), color: BGR, meta: 보정값."""

    def __init__(self, depth, color, meta):
        import cv2
        self.depth, self.color, self.meta = np.asarray(depth, np.float32), color, dict(meta)
        fx, fy, cx, cy = self.meta["Kd"]
        self.fx = float(fx)
        h, w = self.depth.shape
        u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
        z = self.depth
        self.P = np.dstack([(u - cx) / fx * z, (v - cy) / fy * z, z]).astype(np.float32)
        self.valid = z > 0
        # 깊이 점 → 컬러 화면 좌표 (누른 자리 찾기, 겹쳐 그리기)
        self.Kc = np.array([[self.meta["Kc"][0], 0, self.meta["Kc"][2]],
                            [0, self.meta["Kc"][1], self.meta["Kc"][3]], [0, 0, 1]], np.float64)
        self.Dc = np.array(self.meta["Dc"], np.float64)
        self.R, self.t = np.array(self.meta["R"], np.float64), np.array(self.meta["t"], np.float64)
        self.rvec = cv2.Rodrigues(self.R)[0]
        self.uv = np.full((h, w, 2), np.nan, np.float32)
        if self.valid.any():
            self.uv[self.valid] = self.to_color(self.P[self.valid])
        a = self.meta.get("accel")
        self.up = None
        if a is not None and np.linalg.norm(a) > 1.0:
            self.up = np.array(a, np.float64) / np.linalg.norm(a)     # 정지한 가속도계는 '위'를 가리킨다

    @classmethod
    def load(cls, path):
        import cv2
        with np.load(path, allow_pickle=False) as z:
            meta = json.loads(str(z["meta"]))
            color = cv2.imdecode(z["color_jpeg"], cv2.IMREAD_COLOR)
            return cls(z["depth"], color, meta)

    def save(self, path):
        import cv2
        ok, jpg = cv2.imencode(".jpg", self.color, [int(cv2.IMWRITE_JPEG_QUALITY), 92])
        np.savez_compressed(path, depth=self.depth, color_jpeg=jpg if ok else np.zeros(0, np.uint8),
                            meta=json.dumps(self.meta, ensure_ascii=False))

    def to_color(self, pts):
        """깊이 카메라 좌표 점 (N,3) → 컬러 화면 좌표 (N,2)."""
        import cv2
        pts = np.asarray(pts, np.float64).reshape(-1, 1, 3)
        return cv2.projectPoints(pts, self.rvec, self.t, self.Kc, self.Dc)[0].reshape(-1, 2)

    def noise_mm(self, z):
        """한 장의 깊이 잡음 모형: 거리의 제곱에 비례 (스테레오)."""
        return DISPARITY_NOISE_PX * np.square(z) / (self.fx * BASELINE_MM)

    def seed_at(self, u, v):
        """컬러 화면에서 누른 자리 (화소) → 깊이 화소 (행, 열)."""
        d2 = (self.uv[..., 0] - u) ** 2 + (self.uv[..., 1] - v) ** 2
        d2 = np.where(np.isnan(d2), np.inf, d2)
        i = int(np.argmin(d2))
        if d2.flat[i] > TAP_RADIUS_PX ** 2:
            raise DepthError("누른 자리는 거리가 안 잡혔습니다 (반짝이거나 투명하거나, 너무 가깝거나, 가려진 곳). "
                             "근처의 다른 자리를 눌러 보세요")
        return np.unravel_index(i, d2.shape)

    def grow_plane(self, seed, compact=False):
        """씨앗 (행, 열) 을 지나는 평평한 면. dict(n, c, rms, points, mask, outline, ...)

        평면에 붙어 있고(거리 < tol) 씨앗과 이어진 점들을 모아 다시 맞추기를 되풀이한다.
        compact=True (판): 이어진 영역 안에서 **누른 자리를 품는 가장 큰 원** 안의 점만 쓴다. 얇은 판은 낮은 변
        너머에서 판 평면의 연장이 받침·테이블과 만나므로 거리만으로는 영역이 그쪽으로 번진다. 옆 변·높은 변은
        단차가 커서 확실히 잡히니, 그 변들에 닿는 원으로 자르면 번진 쪽을 빼고 판 안쪽만 남는다.
        compact=False (기준면): 이어진 영역 전부 (가장자리만 조금 깎는다).
        """
        import cv2
        r0, c0 = int(seed[0]), int(seed[1])
        h, w = self.depth.shape
        win = np.zeros((h, w), bool)
        win[max(0, r0 - SEED_RADIUS_PX):r0 + SEED_RADIUS_PX + 1, max(0, c0 - SEED_RADIUS_PX):c0 + SEED_RADIUS_PX + 1] = True
        win &= self.valid
        if win.sum() < 30:
            raise DepthError("누른 자리 둘레에 거리가 잡힌 점이 너무 적습니다")
        pts = self.P[win].astype(np.float64)
        n, c, _ = fit_plane(pts)
        for _ in range(3):                                  # 씨앗 창이 모서리에 걸쳤으면 먼 점을 버리고 다시
            d = np.abs((pts - c) @ n)
            keep = d <= max(TOL_MIN_MM, 2.5 * np.median(d))
            if keep.sum() < 20 or keep.all():
                break
            n, c, _ = fit_plane(pts[keep])
        n, c, tol0 = self._local_fit((r0, c0), n, c)
        z0 = max(float(self.depth[r0, c0]), 1.0)
        tol = np.maximum(TOL_MIN_MM, tol0 * np.square(self.depth / z0))     # 먼 곳은 거리 제곱만큼 너그럽게
        used = region = None
        for _ in range(12):
            dist = self.P @ n.astype(np.float32) - np.float32(c @ n)
            near = self.valid & (np.abs(dist) < tol)
            closed = cv2.morphologyEx(near.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
            _, lab = cv2.connectedComponents(closed, connectivity=4)
            if lab[r0, c0] == 0:                            # 씨앗 자신이 평면에서 벗어남 (모서리를 눌렀다)
                sr, scol = np.nonzero(closed[max(0, r0 - 3):r0 + 4, max(0, c0 - 3):c0 + 4])
                if not len(sr):
                    raise DepthError("누른 자리가 면의 모서리입니다. 면 안쪽을 눌러 보세요")
                r0, c0 = max(0, r0 - 3) + int(sr[0]), max(0, c0 - 3) + int(scol[0])
            comp = lab == lab[r0, c0]
            region = near & comp
            if compact:
                new = self._inscribed_disc(region, (r0, c0), n)
            else:
                core = cv2.erode(comp.astype(np.uint8), np.ones((2 * ERODE_PX + 1, 2 * ERODE_PX + 1), np.uint8)).astype(bool)
                new = region & core if (region & core).sum() >= max(MIN_POINTS, 0.5 * region.sum()) else region
            if new.sum() < MIN_POINTS:
                raise DepthError("평평한 면이 너무 작습니다 (점 %d개). 더 가까이서 찍거나 면 안쪽을 눌러 보세요" % new.sum())
            done = used is not None and (new ^ used).sum() < 0.002 * new.sum()
            used = new
            n, c, _ = fit_plane(self.P[used])
            if done:
                break
        pts = self.P[used].astype(np.float64)
        n, c, rms = fit_plane(pts)
        # 잰 자리의 크기: 평면 위 좌표로 펴서 가장 작은 직사각형
        e1 = np.cross(n, [0.0, 0.0, 1.0] if abs(n[2]) < 0.9 else [1.0, 0.0, 0.0])
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(n, e1)
        q = np.column_stack([(pts - c) @ e1, (pts - c) @ e2]).astype(np.float32)
        (_, _), (sw, sh), _ = cv2.minAreaRect(np.ascontiguousarray(q[:: max(1, len(q) // 20000)]))
        ray = self.P[r0, c0].astype(np.float64)
        tap = ray * ((n @ c) / (n @ ray))                   # 누른 자리: 그 화소의 시선이 맞춘 평면과 만나는 점
        return {"n": n, "c": c, "rms": rms, "points": int(used.sum()), "mask": used, "outline": region,
                "size_mm": (float(max(sw, sh)), float(min(sw, sh))), "distance_mm": float(np.linalg.norm(tap)),
                "tap": tap, "seed": (r0, c0), "tol_mm": float(tol[r0, c0]), "compact": bool(compact)}

    def _local_fit(self, seed, n, c):
        """누른 자리 둘레(반지름 LOCAL_RADIUS_MM, 적어도 LOCAL_RADIUS_PX)에서 평면을 다시 맞추고 **실제 잔차 크기**를 잰다.
        돌려주는 것: (법선, 중심, 평면에 붙었다고 볼 거리 tol [mm]).

        깊이 잡음은 거리만이 아니라 표면에 따라 다르다 (그물·무늬 판은 같은 거리의 흰 상자보다 두 배 거칠다).
        잡음 모형만 쓰면 거친 판이 구멍투성이로 잡히므로, 그 자리의 잔차(중앙값 절대편차)로 정한다.
        """
        r0, c0 = seed
        z0 = max(float(self.depth[r0, c0]), 1.0)
        sig = float(self.noise_mm(z0))
        rad = int(max(LOCAL_RADIUS_PX, LOCAL_RADIUS_MM * self.fx / z0))
        h, w = self.depth.shape
        sl = (slice(max(0, r0 - rad), r0 + rad + 1), slice(max(0, c0 - rad), c0 + rad + 1))
        rr, cc = np.mgrid[sl[0], sl[1]]
        loc = self.valid[sl] & (np.hypot(rr - r0, cc - c0) <= rad)
        pts = self.P[sl][loc].astype(np.float64)
        lo, hi = max(TOL_MIN_MM, TOL_SIGMA_LO * sig), max(TOL_HI_MIN_MM, TOL_SIGMA_HI * sig)
        band, s = hi, None
        for _ in range(4):
            d = (pts - c) @ n
            keep = np.abs(d) < band
            if keep.sum() < 30:
                break
            n, c, _ = fit_plane(pts[keep])
            d = (pts - c) @ n
            d = d[np.abs(d) < hi]
            s = 1.4826 * float(np.median(np.abs(d - np.median(d))))
            band = float(np.clip(TOL_K * s, lo, hi))
        return n, c, (lo if s is None else float(np.clip(TOL_K * s, lo, hi)))

    def _inscribed_disc(self, region, seed, n):
        """영역 안에서 누른 자리를 품는 가장 큰 원(판 위 mm 좌표) 안의 점들. 비스듬히 봐도 원은 판 위에서 원이다.

        같은 크기의 원이 여럿이면 오르막 쪽 것을 고른다 (번지는 쪽은 늘 내리막: 판 평면의 연장이 받침과 만나는 곳).
        가속도계가 없거나 면이 거의 수평이면 누른 자리에 가장 가까운 것.
        """
        import cv2
        p0 = self.P[seed].astype(np.float64)
        e1 = np.cross(n, [0.0, 0.0, 1.0] if abs(n[2]) < 0.9 else [1.0, 0.0, 0.0])
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(n, e1)
        pts = self.P[region].astype(np.float64) - p0
        q = np.column_stack([pts @ e1, pts @ e2])
        half = int(DISC_WINDOW_MM / DISC_GRID_MM)
        ij = np.rint(q / DISC_GRID_MM).astype(np.int64) + half
        ok = (ij >= 0).all(1) & (ij <= 2 * half).all(1)
        occ = np.zeros((2 * half + 1, 2 * half + 1), np.uint8)
        occ[ij[ok, 1], ij[ok, 0]] = 1
        occ = cv2.morphologyEx(occ, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))      # 비스듬한 쪽은 점이 성기다
        _, lab = cv2.connectedComponents(occ, connectivity=4)
        if lab[half, half] == 0:
            return np.zeros_like(region)
        body = (lab == lab[half, half]).astype(np.uint8)
        outside = np.pad(1 - body, 1, constant_values=1)                # 안에 갇힌 구멍(잡음으로 빠진 점)은 메운다
        cv2.floodFill(outside, None, (0, 0), 2)
        body[outside[1:-1, 1:-1] == 1] = 1
        dt = cv2.distanceTransform(body, cv2.DIST_L2, 5)
        gy, gx = np.mgrid[-half:half + 1, -half:half + 1]
        score = np.where(dt >= np.hypot(gx, gy) + 0.5, dt, 0.0)       # 누른 자리를 품는 원의 중심 후보
        best = float(score.max())
        if best <= 0:
            return np.zeros_like(region)
        cand = score >= best - 1.0
        pref = -np.hypot(gx, gy)                                      # 기본: 누른 자리에 가까운 것
        if self.up is not None:
            up_p = self.up - (self.up @ n) * n
            if np.linalg.norm(up_p) > np.sin(np.radians(DISC_UPHILL_MIN_DEG)):
                pref = gx * float(up_p @ e1) + gy * float(up_p @ e2)  # 오르막 쪽
        k = int(np.argmax(np.where(cand, pref, -np.inf)))
        cy, cx = np.unravel_index(k, score.shape)
        radius = float(dt[cy, cx]) * DISC_GRID_MM - DISC_MARGIN_MM
        centre = np.array([(cx - half) * DISC_GRID_MM, (cy - half) * DISC_GRID_MM])
        inside = np.zeros(len(q), bool) if radius <= 0 else (np.hypot(*(q - centre).T) <= radius)
        out = np.zeros_like(region)
        out[region] = inside
        return out

    def plane_at(self, u, v, compact=False):
        return self.grow_plane(self.seed_at(u, v), compact)

    def tilt_from_level(self, plane):
        """가속도계가 말하는 수평에서 면이 기운 각도 [도]. 가속도계가 없으면 None."""
        if self.up is None:
            return None
        return float(np.degrees(np.arccos(np.clip(abs(plane["n"] @ self.up), 0, 1))))


def compare(plate, ref):
    """판과 기준면 → 기울기 [도], 판에서 누른 자리의 높이 [mm], 내리막 방향 (판 위의 단위벡터, 깊이 카메라 좌표).

    높이는 판의 중심이 아니라 **누른 자리**가 기준면에서 떨어진 거리다 (잰 원은 오르막 쪽으로 치우칠 수 있다)."""
    cosang = float(np.clip(abs(plate["n"] @ ref["n"]), 0, 1))
    up = ref["n"]                                           # 기준면에서 카메라 쪽 = 위
    down = -(up - (up @ plate["n"]) * plate["n"])           # 판 위에서 '위'가 가장 빨리 줄어드는 쪽
    norm = np.linalg.norm(down)
    return {"tilt_deg": float(np.degrees(np.arccos(cosang))),
            "height_mm": float((plate["tap"] - ref["c"]) @ up),
            "downhill": (down / norm) if norm > 1e-6 else None}


def downhill_from_up(plate, up):
    down = -(up - (up @ plate["n"]) * plate["n"])
    norm = np.linalg.norm(down)
    return (down / norm) if norm > 1e-6 else None


# ─────────────────────────── 그림 ───────────────────────────

PLATE_BGR, REF_BGR, ARROW_BGR = (178, 88, 149), (111, 182, 67), (72, 85, 235)     # 보라, 초록, 코랄


def draw_overlay(scene, plate=None, ref=None, downhill=None, caption=""):
    """컬러 사진에 잰 면을 칠하고(판 보라, 기준면 초록) 내리막 화살표를 그린다."""
    import cv2
    img = scene.color.copy()
    h, w = img.shape[:2]
    for plane, bgr in ((ref, REF_BGR), (plate, PLATE_BGR)):
        if plane is None:
            continue
        uv = np.rint(scene.uv[plane["mask"]]).astype(np.int32)
        uv = uv[(uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)]
        m = np.zeros((h, w), np.uint8)
        m[uv[:, 1], uv[:, 0]] = 255
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
        tint = np.zeros_like(img)
        tint[:] = bgr
        img = np.where(m[..., None] > 0, cv2.addWeighted(img, 0.5, tint, 0.5, 0), img)
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img, cnts, -1, bgr, 2, cv2.LINE_AA)
        if plane.get("compact"):                            # 판: 평면에 붙은 영역 전체는 가는 흰 테두리로
            uv = np.rint(scene.uv[plane["outline"]]).astype(np.int32)
            uv = uv[(uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)]
            o = np.zeros((h, w), np.uint8)
            o[uv[:, 1], uv[:, 0]] = 255
            o = cv2.morphologyEx(o, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
            cnts, _ = cv2.findContours(o, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(img, cnts, -1, (255, 255, 255), 1, cv2.LINE_AA)
    if plate is not None and downhill is not None:
        length = max(25.0, 0.45 * plate["size_mm"][1])
        a, b = scene.to_color(np.array([plate["tap"], plate["tap"] + length * downhill]))
        a, b = tuple(int(round(x)) for x in a), tuple(int(round(x)) for x in b)
        cv2.arrowedLine(img, a, b, (255, 255, 255), 7, cv2.LINE_AA, tipLength=0.3)
        cv2.arrowedLine(img, a, b, ARROW_BGR, 3, cv2.LINE_AA, tipLength=0.3)
    return put_caption(img, caption)


def put_caption(img, caption):
    """사진 왼쪽 위에 한 줄 (영문·숫자만: OpenCV 글꼴에 한글이 없다). 화면을 돌린 뒤에 써야 글자가 바로 선다."""
    import cv2
    if caption:
        cv2.putText(img, caption, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.putText(img, caption, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1, cv2.LINE_AA)
    return img


def plane_summary(scene, plane):
    """화면·기록용 숫자 (넘파이 배열 없이)."""
    lvl = scene.tilt_from_level(plane)
    return {"points": plane["points"], "rms_mm": round(plane["rms"], 3),
            "size_mm": [round(plane["size_mm"][0], 1), round(plane["size_mm"][1], 1)],
            "distance_mm": round(plane["distance_mm"], 1),
            "tilt_from_level_deg": None if lvl is None else round(lvl, 2),
            "normal": [round(float(x), 5) for x in plane["n"]],
            "center_mm": [round(float(x), 2) for x in plane["c"]],
            "tap_mm": [round(float(x), 2) for x in plane["tap"]], "disc": plane["compact"]}


# ─────────────────────────── 높이 지도: 판을 정면으로 펴서 판에서의 높이를 본다 ───────────────────────────
#
# 3차원 점을 판 평면 좌표(가로 x, 세로 y [mm], 높이 h [mm])로 옮겨 격자에 담는다. 카메라가 비스듬해도 판 위에서는
# 1 mm 가 어디서나 1 mm 다 (사진의 원근·시차가 없다). 압출선의 폭·높이·단면적·부피를 여기서 잰다.

HMAP_MARGIN_MM = 8.0        # 판 영역 둘레로 이만큼 더 담는다
HMAP_HALF_MAX_MM = 150.0    # 누른 자리에서 이 거리까지만
HMAP_H_RANGE_MM = (-5.0, 60.0)      # 판에서 이 높이 범위의 점만 (판 아래 테이블, 위의 팔은 뺀다)
HMAP_FOOT_MIN_MM = 0.3      # '쌓인 것'으로 보는 높이의 하한 (그 위로는 판 잡음의 3배)
PROFILE_BAND_MM = 2.0       # 단면을 낼 때 선 양옆으로 평균하는 폭


def _plate_basis(n, rot180=False):
    """판 위의 가로·세로 단위벡터. 보여 주는 사진과 같은 방향으로 (가로 = 사진 오른쪽, 세로 = 사진 아래)."""
    e1 = np.array([1.0, 0.0, 0.0]) - n[0] * n
    if np.linalg.norm(e1) < 1e-6:
        e1 = np.array([0.0, 1.0, 0.0]) - n[1] * n
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(e1, n)
    return (-e1, -e2) if rot180 else (e1, e2)


def height_map(scene, plane, rot180=False):
    """판 평면에서의 높이 격자. dict(h, g, x0, y0, e1, e2, n, o, noise, foot, volume_mm3, ...)

    h[row, col] = 판에서의 높이 [mm] (못 잰 칸은 NaN). 칸 (row, col) 의 판 좌표는 (x0 + col g, y0 + row g).
    """
    import cv2
    n, o = plane["n"], plane["tap"]
    e1, e2 = _plate_basis(n, rot180)
    P = scene.P.reshape(-1, 3)
    ok = scene.valid.reshape(-1).copy()     # 복사: 아래 &= 가 장면의 valid 를 깎으면 그 뒤 누름이 다 실패한다 (12/4 버그)
    d = P @ n.astype(np.float32) - np.float32(o @ n)
    ok &= (d > HMAP_H_RANGE_MM[0]) & (d < HMAP_H_RANGE_MM[1])
    x = P @ e1.astype(np.float32) - np.float32(o @ e1)
    y = P @ e2.astype(np.float32) - np.float32(o @ e2)
    reg = plane["outline"].reshape(-1)
    # 격자 크기: 깊이 화소 하나가 판에서 차지하는 크기에 맞춘다
    spacing = float(np.median(scene.depth.reshape(-1)[reg])) / scene.fx
    g = 0.25 if spacing < 0.3 else 0.5 if spacing < 0.7 else 1.0
    lo = np.array([max(x[reg].min() - HMAP_MARGIN_MM, -HMAP_HALF_MAX_MM), max(y[reg].min() - HMAP_MARGIN_MM, -HMAP_HALF_MAX_MM)])
    hi = np.array([min(x[reg].max() + HMAP_MARGIN_MM, HMAP_HALF_MAX_MM), min(y[reg].max() + HMAP_MARGIN_MM, HMAP_HALF_MAX_MM)])
    lo, hi = np.floor(lo / g) * g, np.ceil(hi / g) * g      # 칸 경계를 g 의 배수에 (화면을 돌려도 같은 칸)
    ok &= (x >= lo[0]) & (x <= hi[0]) & (y >= lo[1]) & (y <= hi[1])
    if ok.sum() < MIN_POINTS:
        raise DepthError("판 둘레에 거리가 잡힌 점이 너무 적습니다")
    cols, rows = int(round((hi[0] - lo[0]) / g)) + 1, int(round((hi[1] - lo[1]) / g)) + 1
    ci = np.clip(np.rint((x[ok] - lo[0]) / g).astype(np.int64), 0, cols - 1)
    ri = np.clip(np.rint((y[ok] - lo[1]) / g).astype(np.int64), 0, rows - 1)
    flat = ri * cols + ci
    cnt = np.bincount(flat, minlength=rows * cols).astype(np.float32)
    acc = np.bincount(flat, weights=d[ok].astype(np.float64), minlength=rows * cols).astype(np.float32)
    h = np.where(cnt > 0, acc / np.maximum(cnt, 1), np.nan).reshape(rows, cols).astype(np.float32)
    # 비스듬한 쪽은 점이 성겨 한 칸짜리 빈칸이 생긴다: 이웃 8칸 가운데 5칸 이상이 차 있을 때만 메운다.
    # 높은 것 뒤에 가려진 띠(두 칸 이상)는 메우지 않는다: 거기는 못 본 곳이지 낮은 곳이 아니다.
    for _ in range(2):
        m = np.isfinite(h).astype(np.float32)
        wsum = cv2.blur(m, (3, 3), borderType=cv2.BORDER_CONSTANT) * 9
        vsum = cv2.blur(np.nan_to_num(h) * m, (3, 3), borderType=cv2.BORDER_CONSTANT) * 9
        h = np.where((m == 0) & (wsum >= 4.5), vsum / np.maximum(wsum, 1), h).astype(np.float32)
    # 판 잡음: 판으로 잡힌 영역의 칸들
    rc = np.clip(np.rint((y[reg] - lo[1]) / g).astype(np.int64), 0, rows - 1)
    cc = np.clip(np.rint((x[reg] - lo[0]) / g).astype(np.int64), 0, cols - 1)
    on_plate = np.zeros((rows, cols), bool)
    on_plate[rc, cc] = True
    hp = h[on_plate & np.isfinite(h)]
    noise = 1.4826 * float(np.median(np.abs(hp - np.median(hp)))) if len(hp) else 0.0
    foot = max(HMAP_FOOT_MIN_MM, 3.0 * noise)
    fin = np.isfinite(h)
    above = fin & (h > foot)
    # 쌓인 것은 판 영역 안(구멍 포함)에 있는 것만 센다: 판 밖의 받침·물건은 뺀다
    body = cv2.morphologyEx(on_plate.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    outside = np.pad(1 - body, 1, constant_values=1)
    cv2.floodFill(outside, None, (0, 0), 2)
    inplate = (outside[1:-1, 1:-1] != 2)
    dep = above & inplate
    view = float(np.degrees(np.arccos(np.clip(-(o @ n) / np.linalg.norm(o), -1, 1))))    # 시선과 판 법선 사이
    return {"h": h, "g": g, "x0": float(lo[0]), "y0": float(lo[1]), "e1": e1, "e2": e2, "n": n, "o": o,
            "on_plate": on_plate, "in_plate": inplate, "noise_mm": noise, "foot_mm": foot,
            "volume_mm3": float(np.clip(h[dep], 0, None).sum() * g * g), "area_mm2": float(dep.sum() * g * g),
            "max_mm": float(np.percentile(h[dep], 99.5)) if dep.any() else 0.0,
            "filled": float(fin[inplate].mean()) if inplate.any() else 0.0,      # 판 안에서 높이가 잡힌 칸의 비율
            "view_deg": view, "rot180": bool(rot180)}


def _turbo(v):
    """0~1 → BGR (OpenCV TURBO)."""
    import cv2
    return cv2.applyColorMap(np.clip(v * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO)


def render_height_map(hm, target_px=960):
    """높이 지도 그림 (BGR) 과 배율. 오른쪽에 색 눈금, 왼쪽 아래에 10 mm 자. (그림, 칸당 화소 수, 색 눈금 최대 mm)"""
    import cv2
    h = hm["h"]
    rows, cols = h.shape
    scale = int(max(1, min(8, target_px // max(cols, 1))))
    hmax = float(max(2.0, np.ceil(hm["max_mm"])))
    img = _turbo(np.nan_to_num(h, nan=0.0) / hmax)
    img[~np.isfinite(h)] = (205, 205, 205)
    img = cv2.resize(img, (cols * scale, rows * scale), interpolation=cv2.INTER_NEAREST)
    edge = cv2.morphologyEx(hm["in_plate"].astype(np.uint8), cv2.MORPH_GRADIENT, np.ones((3, 3), np.uint8))
    edge = cv2.resize(edge, (cols * scale, rows * scale), interpolation=cv2.INTER_NEAREST)
    img[edge > 0] = (255, 255, 255)                         # 판 테두리
    hh = img.shape[0]
    bar_px = int(round(10.0 / hm["g"] * scale))             # 10 mm 자
    if bar_px < img.shape[1] - 20 and hh > 40:
        cv2.rectangle(img, (10, hh - 16), (10 + bar_px, hh - 11), (0, 0, 0), -1)
        cv2.rectangle(img, (10, hh - 15), (10 + bar_px, hh - 12), (255, 255, 255), -1)
        cv2.putText(img, "10 mm", (10, hh - 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, "10 mm", (10, hh - 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    legend = np.full((hh, 74, 3), 255, np.uint8)            # 색 눈금
    top, bot = 14, hh - 14
    if bot - top > 20:
        ramp = _turbo(np.linspace(1, 0, bot - top).reshape(-1, 1))
        legend[top:bot, 8:26] = ramp
        for frac in (0.0, 0.5, 1.0):
            yy = int(round(bot - frac * (bot - top)))
            cv2.putText(legend, ("%.1f" % (frac * hmax)).rstrip("0").rstrip("."), (30, min(hh - 4, yy + 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1, cv2.LINE_AA)
        cv2.putText(legend, "mm", (30, top + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (90, 90, 90), 1, cv2.LINE_AA)
    return np.hstack([img, legend]), scale, hmax


def profile(hm, p0, p1, band_mm=PROFILE_BAND_MM):
    """격자 좌표 (col, row) 두 점을 잇는 선의 단면. (거리 s [mm], 높이 h [mm], NaN 은 못 잰 곳)

    선 양옆 band_mm 폭을 평균해 잡음을 줄인다 (압출선을 가로지르는 단면은 선 방향으로 평균해도 모양이 같다).
    """
    import cv2
    g = hm["g"]
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    length = float(np.linalg.norm(p1 - p0)) * g
    if length < 2.0:
        raise DepthError("선이 너무 짧습니다 (2 mm 이상)")
    nstep = int(np.ceil(length / (g / 2))) + 1
    t = np.linspace(0, 1, nstep)
    line = p0[None, :] + t[:, None] * (p1 - p0)[None, :]
    u = (p1 - p0) / np.linalg.norm(p1 - p0)
    perp = np.array([-u[1], u[0]])
    offs = np.arange(-band_mm / 2, band_mm / 2 + 1e-6, g) / g if band_mm > g else np.array([0.0])
    hgrid = hm["h"]
    mask = np.isfinite(hgrid).astype(np.float32)
    val = np.nan_to_num(hgrid).astype(np.float32)
    acc, wgt = np.zeros(nstep, np.float64), np.zeros(nstep, np.float64)
    for o in offs:
        pts = (line + o * perp).astype(np.float32)
        mx, my = pts[:, 0].reshape(-1, 1), pts[:, 1].reshape(-1, 1)
        v = cv2.remap(val * mask, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0).ravel()
        w = cv2.remap(mask, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0).ravel()
        acc += v
        wgt += w
    hh = np.where(wgt > 0.5 * len(offs), acc / np.maximum(wgt, 1e-9), np.nan)
    return t * length, hh


def profile_metrics(s, h):
    """단면 하나의 숫자: 바닥, 꼭대기 높이, 윗면 높이, 폭(반높이·바닥), 단면적, 바닥 잡음, 가려진 길이.

    선은 판 위에서 시작해 판 위에서 끝난다고 본다 (양 끝 15% 가 바닥).
    못 잰 곳(높은 것 뒤에 가려진 곳)은 바닥으로 친다. 그래서 폭·단면적은 **적어도 이만큼**이고, 덩어리에 붙은
    가려진 길이 hidden_mm 만큼 더 클 수 있다.
    """
    fin = np.isfinite(h)
    if fin.sum() < 8:
        raise DepthError("이 선 위에는 거리가 잡힌 점이 거의 없습니다")
    hv = h[fin]
    k = max(2, int(0.15 * len(hv)))
    ends = np.r_[hv[:k], hv[-k:]]
    base = float(np.median(ends))
    noise = 1.4826 * float(np.median(np.abs(ends - base)))
    z = np.where(fin, h - base, 0.0)
    sm = np.convolve(np.pad(z, 1, mode="edge"), np.ones(3) / 3, mode="valid")
    ip = int(np.argmax(sm))
    peak = float(sm[ip])
    foot = max(HMAP_FOOT_MIN_MM, 3.0 * noise)
    out = {"length_mm": round(float(s[-1] - s[0]), 2), "base_mm": round(base, 3), "noise_mm": round(noise, 3),
           "peak_mm": round(peak, 3), "plateau_mm": None, "width_half_mm": None, "width_base_mm": None,
           "area_mm2": None, "hidden_mm": 0.0, "foot_mm": round(foot, 3)}
    if peak <= foot:
        return out                                          # 바닥 잡음과 구분되는 것이 없다

    def span(level):
        """꼭대기를 품고 level 보다 높은 구간의 양 끝 (선형 보간)."""
        i = ip
        while i > 0 and sm[i - 1] > level:
            i -= 1
        j = ip
        while j < len(sm) - 1 and sm[j + 1] > level:
            j += 1
        left = s[i] if i == 0 else s[i - 1] + (s[i] - s[i - 1]) * (level - sm[i - 1]) / max(sm[i] - sm[i - 1], 1e-9)
        right = s[j] if j == len(sm) - 1 else s[j] + (s[j + 1] - s[j]) * (sm[j] - level) / max(sm[j] - sm[j + 1], 1e-9)
        return float(left), float(right), i, j
    l, r, _, _ = span(peak / 2)
    out["width_half_mm"] = round(r - l, 2)
    l, r, i, j = span(foot)
    out["width_base_mm"] = round(r - l, 2)
    seg_s, seg_z = s[i:j + 1], np.clip(z[i:j + 1], 0, None)
    out["area_mm2"] = round(float(np.sum((seg_z[1:] + seg_z[:-1]) / 2 * np.diff(seg_s))), 3) if len(seg_s) > 1 else 0.0
    top = z[i:j + 1][(sm[i:j + 1] > 0.8 * peak) & fin[i:j + 1]]
    out["plateau_mm"] = round(float(np.median(top)), 3) if len(top) else None
    ds = float(s[1] - s[0]) if len(s) > 1 else 0.0
    hidden, a, b = 0, i - 1, j + 1                          # 덩어리 양옆에 바로 붙은 못 잰 구간
    while a - 1 >= 0 and fin[a] and not fin[a - 1] and (i - a) <= 2:
        a -= 1                                              # 보간으로 생긴 한두 점은 건너뛴다
    while a >= 0 and not fin[a]:
        hidden += 1
        a -= 1
    while b + 1 < len(fin) and fin[b] and not fin[b + 1] and (b - j) <= 2:
        b += 1
    while b < len(fin) and not fin[b]:
        hidden += 1
        b += 1
    out["hidden_mm"] = round(hidden * ds, 2)
    return out


def surface_for_view(hm, max_points=20000):
    """3D 보기용으로 솎은 격자: dict(nx, ny, step_mm, h(행 우선, 못 잰 곳 None), hmax)."""
    h = hm["h"]
    step = int(max(1, np.ceil(np.sqrt(h.size / max_points))))
    sub = h[::step, ::step]
    return {"nx": int(sub.shape[1]), "ny": int(sub.shape[0]), "step_mm": float(hm["g"] * step),
            "hmax": float(max(2.0, np.ceil(hm["max_mm"]))),
            "h": [None if not np.isfinite(v) else round(float(v), 2) for v in sub.ravel()]}


def write_ply(path, scene, hm):
    """판 좌표계 점구름 (x, y = 판 위 mm, z = 판에서의 높이 mm, 색) 을 이진 PLY 로. MeshLab·CloudCompare 로 열린다.
    돌려주는 것: 점 개수."""
    n, o, e1, e2 = hm["n"], hm["o"], hm["e1"], hm["e2"]
    P = scene.P.reshape(-1, 3)
    ok = scene.valid.reshape(-1).copy()
    d = P @ n.astype(np.float32) - np.float32(o @ n)
    x = P @ e1.astype(np.float32) - np.float32(o @ e1)
    y = P @ e2.astype(np.float32) - np.float32(o @ e2)
    rows, cols = hm["h"].shape
    ok &= (d > HMAP_H_RANGE_MM[0]) & (d < HMAP_H_RANGE_MM[1])
    ok &= (x >= hm["x0"]) & (x <= hm["x0"] + (cols - 1) * hm["g"]) & (y >= hm["y0"]) & (y <= hm["y0"] + (rows - 1) * hm["g"])
    uv = np.rint(scene.uv.reshape(-1, 2)[ok]).astype(np.int64)
    ch, cw = scene.color.shape[:2]
    inside = (uv[:, 0] >= 0) & (uv[:, 0] < cw) & (uv[:, 1] >= 0) & (uv[:, 1] < ch)
    rgb = np.full((int(ok.sum()), 3), 128, np.uint8)
    rgb[inside] = scene.color[uv[inside, 1], uv[inside, 0]][:, ::-1]
    rec = np.zeros(int(ok.sum()), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    rec["x"], rec["y"], rec["z"] = x[ok], y[ok], d[ok]
    rec["r"], rec["g"], rec["b"] = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    with open(path, "wb") as f:
        f.write(("ply\nformat binary_little_endian 1.0\ncomment plate frame: x right, y down in the shown photo, "
                 "z = height above plate, mm\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n"
                 "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n" % len(rec)).encode("ascii"))
        rec.tofile(f)
    return len(rec)


# ─────────────────────────── 실행 ───────────────────────────

def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--capture", metavar="파일.npz", help="깊이·컬러를 찍어 파일로 쓴다 (카메라를 통째로 잡는다)")
    ap.add_argument("--frames", type=int, default=N_FRAMES)
    a = ap.parse_args(argv)
    if not a.capture:
        ap.print_help()
        return 2
    try:
        meta = capture_to_file(a.capture, a.frames)
    except DepthError as exc:
        print(f"DEPTH_ERROR: {exc}", flush=True)
        return 1
    except Exception as exc:                                # noqa: BLE001  (SDK 가 던지는 것은 종류가 많다)
        print(f"DEPTH_ERROR: 카메라 오류: {exc}", flush=True)
        return 1
    print(json.dumps(meta, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
