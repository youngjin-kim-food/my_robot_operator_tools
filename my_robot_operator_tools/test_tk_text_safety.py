#!/usr/bin/env python3
"""Tk 로 그리는 글자 검사 (로봇·화면 불필요).

왜 (2026-10-15): Tk 8.6.12 + libXft 2.3.4 에서 BMP 밖 글자(🔴 🟠 같은 이모지)를 그리면
컬러 이모지 폰트 때문에 Tcl_Panic -> SIGABRT 로 런처가 죽는다. CAN 두절 배너가 처음 뜨는
순간 4번 죽었다 (경보 + 전체 정지 버튼이 같이 사라짐). 여기서 못 박는 것:
  1. Tk GUI 소스의 문자열 리터럴에 U+FFFF 를 넘는 글자가 없다
  2. tk_safe_text 가 이모지·변형 선택자를 걸러내고 한글/기호(●▲⤒■)는 그대로 둔다
"""
import os
import sys
import tokenize

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from my_robot_operator_tools.launcher_gui import tk_safe_text  # noqa: E402

# Tk 로 화면을 그리는 모듈. sweep_web.py 는 브라우저가 그리므로 뺀다.
TK_MODULES = ["launcher_gui.py", "extruder_gui.py", "logging_gui.py", "sweep_checklist.py"]

OK = FAIL = 0


def check(name, cond, extra=""):
    global OK, FAIL
    if cond:
        OK += 1
        print(f"  [OK]   {name}" + (f"  {extra}" if extra else ""))
    else:
        FAIL += 1
        print(f"  [FAIL] {name}" + (f"  {extra}" if extra else ""))


print("1. Tk 모듈 문자열에 BMP 밖 글자 없음")
for mod in TK_MODULES:
    path = os.path.join(HERE, mod)
    bad = []
    with open(path, "rb") as f:
        for tok in tokenize.tokenize(f.readline):
            if tok.type == tokenize.STRING:
                chars = sorted({c for c in tok.string if ord(c) > 0xFFFF})
                if chars:
                    bad.append(f"{tok.start[0]}행 {''.join(chars)}")
    check(mod, not bad, "; ".join(bad))

print("2. tk_safe_text")
check("빨간 원 이모지 제거", tk_safe_text("🔴 CAN 두절") == " CAN 두절")
check("주황 원 이모지 제거", tk_safe_text("🟠 래치") == " 래치")
check("변형 선택자 제거", tk_safe_text("⚠️ 주의") == "⚠ 주의")
keep = "● CAN 피드백 두절: J1,J2 — 멀리 ▲ 위로 ⤒ ■ 정지 · 92%"
check("한글·BMP 기호는 그대로", tk_safe_text(keep) == keep)
check("문자열 아닌 값도 처리", tk_safe_text(12) == "12")

print(f"\n{OK}개 통과, {FAIL}개 실패")
sys.exit(1 if FAIL else 0)
