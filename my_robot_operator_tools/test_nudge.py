#!/usr/bin/env python3
"""Jog 창 '툭툭 이동' 계산 시험 (로봇·화면 불필요).

왜 (2026-10-15): 버튼 한 번에 바로 움직이므로 방향과 거부 조건이 틀리면 곧장 로봇이 엉뚱하게 간다.
여기서 못 박는 것:
  1. 위/아래는 base Z, 멀리/가까이는 기둥->노즐 수평 방향, 좌/우는 그 수직 (좌우 바꾸기 반영)
  2. 관절 한 칸은 그 관절만 바뀌고, 리미트(J3 -20° 등) 밖이면 거부
  3. IK 해가 몇 mm 이동에 관절을 10° 넘게 돌리면(자세 뒤집힘) 거부, 2π 감김은 가까운 쪽으로
  4. 속도 상한: 노즐 10 mm 가 25 mm/s 로 가던 문제(관절 속도만 막음) 재발 방지
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from my_robot_operator_tools.launcher_gui import (  # noqa: E402
    JOINT_LIMITS_DEG, NUDGE_CART_SPEED_MM_S, NUDGE_IK_JOINT_SPEED_DEG_S, NUDGE_JOINT_SPEED_DEG_S,
    nudge_check_ik_target, nudge_direction, nudge_duration, nudge_joint_target)

OK = FAIL = 0


def check(name, cond, extra=""):
    global OK, FAIL
    if cond:
        OK += 1
        print(f"  [OK]   {name}" + (f"  {extra}" if extra else ""))
    else:
        FAIL += 1
        print(f"  [FAIL] {name}" + (f"  {extra}" if extra else ""))


def close(a, b, tol=1e-9):
    return all(abs(x - y) < tol for x, y in zip(a, b))


print("1. 방향")
p = [0.3, 0.4, 0.2]                       # 수평 거리 0.5 m
check("위", close(nudge_direction(p, "up"), [0, 0, 1]))
check("아래", close(nudge_direction(p, "down"), [0, 0, -1]))
check("멀리 = 기둥->노즐", close(nudge_direction(p, "out"), [0.6, 0.8, 0]))
check("가까이 = 반대", close(nudge_direction(p, "in"), [-0.6, -0.8, 0]))
check("왼쪽 = 위에서 반시계", close(nudge_direction(p, "left"), [-0.8, 0.6, 0]))
check("오른쪽 = 왼쪽 반대", close(nudge_direction(p, "right"), [0.8, -0.6, 0]))
check("좌우 바꾸기", close(nudge_direction(p, "left", True), nudge_direction(p, "right")))
check("바꿔도 멀리는 그대로", close(nudge_direction(p, "out", True), [0.6, 0.8, 0]))
for k in ("up", "down", "out", "in", "left", "right"):
    v = nudge_direction(p, k)
    check(f"{k} 단위벡터", abs(math.sqrt(sum(c * c for c in v)) - 1) < 1e-9)
check("높이와 무관", close(nudge_direction([0.3, 0.4, -1.0], "out"), [0.6, 0.8, 0]))
check("기둥 바로 위면 +X 를 멀리로", close(nudge_direction([0.005, 0.0, 0.5], "out"), [1, 0, 0]))
try:
    nudge_direction(p, "sideways")
    check("모르는 방향은 예외", False)
except ValueError:
    check("모르는 방향은 예외", True)

print("2. 관절 한 칸")
cur = [math.radians(d) for d in (10, -30, 60, 0, 30, 0)]
t, err = nudge_joint_target(cur, 1, +2.0)
check("J2 +2°", err is None and abs(math.degrees(t[1]) - (-28.0)) < 1e-9)
check("다른 관절은 그대로", err is None and all(t[i] == cur[i] for i in (0, 2, 3, 4, 5)))
check("원본 리스트 안 바뀜", abs(math.degrees(cur[1]) - (-30.0)) < 1e-9)
t, err = nudge_joint_target(cur, 5, -5.0)
check("J6 -5°", err is None and abs(math.degrees(t[5]) + 5.0) < 1e-9)
near = list(cur); near[2] = math.radians(-19.0)
t, err = nudge_joint_target(near, 2, -2.0)
check("J3 -20° 아래로는 거부", t is None and "J3" in err, err or "")
t, err = nudge_joint_target(near, 2, -1.0)
check("J3 정확히 -20° 는 허용", err is None)
near = list(cur); near[1] = math.radians(-89.0)
t, err = nudge_joint_target(near, 1, -5.0)
check("J2 -90° 밖 거부 (펠티어 자세)", t is None)
t, err = nudge_joint_target(cur, 6, 1.0)
check("없는 관절 거부", t is None)
check("리미트 표 6개", len(JOINT_LIMITS_DEG) == 6)

print("3. IK 해 검사")
ik = [c + math.radians(1.5) for c in cur]
t, err = nudge_check_ik_target(cur, ik)
check("작은 변화 통과", err is None and close(t, ik))
ik = list(cur); ik[0] += 2 * math.pi + math.radians(1.0)
t, err = nudge_check_ik_target(cur, ik)
check("2π 감긴 해는 가까운 쪽으로", err is None and abs(math.degrees(t[0] - cur[0]) - 1.0) < 1e-6)
ik = list(cur); ik[3] += math.radians(40.0)
t, err = nudge_check_ik_target(cur, ik)
check("손목 40° 튀는 해 거부", t is None and "J4" in err, err or "")
ik = list(cur); ik[4] += math.radians(9.0)
t, err = nudge_check_ik_target(cur, ik)
check("9° 는 허용 (경계 아래)", err is None)
c2 = list(cur); c2[2] = math.radians(-19.5)
ik = list(c2); ik[2] = math.radians(-21.0)
t, err = nudge_check_ik_target(c2, ik)
check("IK 해가 J3 리미트 밖이면 거부", t is None and "J3" in err, err or "")

print("4. 속도 상한")
check("관절 1° = 최소 0.4초", abs(nudge_duration(1.0, NUDGE_JOINT_SPEED_DEG_S) - 0.4) < 1e-9)
check("관절 5° = 1초 (5°/s)", abs(nudge_duration(5.0, NUDGE_JOINT_SPEED_DEG_S) - 1.0) < 1e-9)
for mm, delta in ((1.0, 0.3), (5.0, 1.5), (10.0, 3.0)):
    d = nudge_duration(delta, NUDGE_IK_JOINT_SPEED_DEG_S, mm)
    check(f"노즐 {mm:g} mm 평균 속도 <= {NUDGE_CART_SPEED_MM_S:g} mm/s", mm / d <= NUDGE_CART_SPEED_MM_S + 1e-9,
          f"{d:.2f}초, {mm / d:.1f} mm/s")
check("노즐 10 mm 는 1초 이상 (예전 0.4초)", nudge_duration(3.0, NUDGE_IK_JOINT_SPEED_DEG_S, 10.0) >= 1.0)
check("관절이 크게 돌면 관절 상한이 이김", abs(nudge_duration(20.0, NUDGE_IK_JOINT_SPEED_DEG_S, 1.0) - 2.0) < 1e-9)
check("음수 입력도 크기로", nudge_duration(-5.0, NUDGE_JOINT_SPEED_DEG_S, -10.0) >= 1.0)

print(f"\n{OK}개 통과, {FAIL}개 실패")
sys.exit(1 if FAIL else 0)
