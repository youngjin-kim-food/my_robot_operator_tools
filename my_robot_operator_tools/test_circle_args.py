#!/usr/bin/env python3
"""원 그리기 창 -> draw_circle.py 명령 조립 시험 (로봇·화면 불필요).

왜 (2026-10-05): 창에 재료 칸을 넣으면서 명령 조립을 순수 함수(build_circle_args)로
뗐다. 여기서 못 박는 것:
  1. 재료를 비우면 예전 창과 **글자 하나 안 다른** 명령이 나온다 (회귀)
  2. 재료 태그가 --material 로 붙고, draw_circle.py 의 실제 파서가 받아들인다
  3. 셸을 깨는 문자(공백 ; ' " $ ` 등)는 거부한다
  4. 검사(dry-run)에서는 자동 압출을 켜도 절대 --extrude 가 안 붙는다
"""
import itertools
import os
import shlex
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from my_robot_operator_tools.launcher_gui import (  # noqa: E402
    build_circle_args, validate_material_tag)

sys.path.insert(0, os.path.expanduser("~/cubemars_ros2_control/scripts"))
import draw_circle  # noqa: E402

OK = FAIL = 0


def check(name, cond, extra=""):
    global OK, FAIL
    if cond:
        OK += 1
        print(f"  [OK]   {name}" + (f"  {extra}" if extra else ""))
    else:
        FAIL += 1
        print(f"  [FAIL] {name}" + (f"  {extra}" if extra else ""))


def old_parts(o, dry):
    """2026-10-05 이전 DrawCircleWindow._run 의 조립 로직 (그대로 옮김)."""
    sh, fill = o["shape"], o["fill"]
    r, n, lh, hv, sp = o["radius"], max(1, int(o["layers"])), o["layer_height"], o["hover"], o["speed"]
    parts = ['python3 scripts/draw_circle.py', f'--shape {sh}',
             f'--hover {hv:g}', f'--speed {sp:g}']
    if r > 0:
        parts.append(f'--radius {r:g}')
    if fill != "none":
        lw = o["line_width"]
        parts += [f'--fill {fill}', f'--line-width {lw:g}']
        if n > 1:
            parts += [f'--layers {n}', f'--layer-height {lh:g}']
    elif sh == "spiral":
        parts.append(f'--spiral-turns {int(o["turns"])}')
    elif n > 1:
        parts += [f'--layers {n}', f'--layer-height {lh:g}']
    if o["auto_extrude"] and not dry:
        parts += ['--extrude', f'--rate {int(o["rate"])}', f'--lead-in {float(o["lead_in"]):g}']
    else:
        parts.append('--no-extrude')
    if dry:
        parts.append('--dry-run')
    return parts


BASE = {"shape": "circle", "fill": "none", "line_width": 3.0, "turns": 5,
        "radius": 0.0, "layers": 1, "layer_height": 3.0, "hover": 10.0, "speed": 5.0,
        "auto_extrude": False, "rate": 2800, "lead_in": 0.0, "material": ""}


def combos():
    for sh, fill, layers, auto, dry, radius in itertools.product(
            ("circle", "hexagon", "star", "spiral"), ("none", "spiral"), (1, 3),
            (False, True), (False, True), (0.0, 20.0)):
        if fill != "none" and sh == "spiral":
            continue          # 창에서 막는 조합
        o = dict(BASE, shape=sh, fill=fill, layers=layers, auto_extrude=auto, radius=radius)
        yield o, dry


def test_regression():
    print("[회귀] 재료를 비우면 예전과 같은 명령")
    n = diff = 0
    for o, dry in combos():
        n += 1
        if build_circle_args(o, dry) != old_parts(o, dry):
            diff += 1
    check(f"{n}개 조합 전부 동일", diff == 0, f"다른 것 {diff}개")


def test_material_tag():
    print("[재료 태그]")
    o = dict(BASE, fill="spiral", auto_extrude=True, material="potato_2to8")
    parts = build_circle_args(o, dry=False)
    check("--material 이 붙는다", "--material potato_2to8" in parts)
    argv = shlex.split(" ".join(parts))[2:]
    a = draw_circle.build_parser().parse_args(argv)
    check("draw_circle 파서가 받는다 (재료)", a.material == "potato_2to8")
    check("draw_circle 파서가 받는다 (압출)", a.extrude and a.rate == 2800)
    check("draw_circle 파서가 받는다 (채우기)", a.fill == "spiral" and a.line_width == 3.0)
    for tag in ("seaweed_p15_s2", "fat-ink.v2", "A1"):
        check(f"허용: {tag}", validate_material_tag(tag) == (True, tag))
    check("앞뒤 공백은 정리", validate_material_tag("  potato_2to8 ") == (True, "potato_2to8"))
    check("비우면 미기록", validate_material_tag("") == (True, "")
          and not any("--material" in p for p in build_circle_args(BASE, False)))


def test_reject_shell_chars():
    print("[셸 보호] 위험한 문자는 거부")
    for bad in ("potato 2to8", "a;rm -rf ~", "a'b", 'a"b', "a$(id)", "a`id`", "a|b",
                "a&b", "감자", "x" * 41):
        ok, _ = validate_material_tag(bad)
        raised = False
        try:
            build_circle_args(dict(BASE, material=bad), False)
        except ValueError:
            raised = True
        check(f"거부: {bad[:16]!r}", (not ok) and raised)


def test_dry_never_extrudes():
    print("[안전] 검사(dry-run)에서는 압출 안 함")
    bad = 0
    for o, dry in combos():
        if dry:
            p = build_circle_args(dict(o, auto_extrude=True, material="potato_2to8"), True)
            if "--extrude" in p or "--no-extrude" not in p or "--dry-run" not in p:
                bad += 1
    check("자동 압출 켜도 dry-run 은 --no-extrude", bad == 0, f"위반 {bad}개")


def main():
    for t in (test_regression, test_material_tag, test_reject_shell_chars, test_dry_never_extrudes):
        t()
        print()
    print(f"{OK}개 통과, {FAIL}개 실패")
    return 0 if FAIL == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
