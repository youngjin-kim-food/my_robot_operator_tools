# Repository Guidelines

> **먼저 `CLAUDE.md`를 읽을 것.** 이 저장소의 작업 규칙과 런처 구조가 거기 있다.
> 최근 작업 맥락은 `notes/dev-log.md`(최신 항목부터).
> 여기 AGENTS.md는 그 요약이 아니라 **안전 규칙만** 담는다 — 규칙은 포인터를
> 따라가지 않아도 보여야 하기 때문이다.
>
> 로봇 쪽 저장소는 `~/cubemars_ros2_control` (거기 `CLAUDE.md`에 하드웨어 지식).
> 실험 기록은 `~/experiment_records/*/FINDINGS.md`.

## ⚠️ 실물 하드웨어가 붙어 있다

이 저장소의 런처가 **6축 로봇암(CAN 모터) + 스크류 압출기**를 실제로 구동한다.

- **무인 작업(`AI_AGENT_RUNNER=1`)에서는 로봇을 움직일 수 있는 명령을 실행하지 않는다**
  (`ros2 run`, `ros2 launch`, `cansend` 등). 권한 설정에서도 차단돼 있다.
  하드웨어 실행·검증은 **반드시 사람이 현장에서** 한다.
- 런처를 재시작해야 코드 변경이 반영된다 (egg-link로 소스를 직접 가리키므로 재빌드는 불필요).

## 작업 규칙

- `git status`가 깨끗하지 않으면(사람의 미커밋 변경이 있으면) **파일 수정을 시작하지 말고**
  현재 상태와 "미커밋 변경 때문에 보류했다"는 보고만 한다. 읽기/조회는 그대로 해도 된다.
- 파일을 고칠 때는 `ai/<짧은-작업명>` 브랜치를 main에서 새로 만들어 그 위에서만 작업한다.
  main/master 직접 커밋은 pre-commit hook이 막는다.
- **`git push` 금지.** 머지·push·하드웨어 테스트는 사람이 한다.
- 마지막 보고에 반드시: 브랜치명, `git diff main --stat`, 테스트 결과.
  하드웨어가 필요한 검증은 **"현장 검증 필요"**로 표기.

## 코드 규칙 (런처)

- **cubemars의 `config/bed_config.yaml`을 직접 열지 말 것.** 경로가 베드마다 다르다
  (경사/펠티어). `active_bed_config_path()`를 쓰면 활성 베드를 따라간다.
  읽기·쓰기는 cubemars `bed_config_io`로만 — `yaml.dump()`를 부르면 그 파일의
  주석(안전 설명)이 날아간다.
- `JOINT_LIMITS_DEG`는 cubemars의 URDF·ros2_control xacro·`probe_joint.py`와
  **같이 유지**해야 한다. 어긋나면 한쪽만 막고 다른 쪽은 통과시켜 위험하다.
- 실행 판정은 **프로세스 기반**이다(`PROCESS_CHECKS`). ROS 그래프는 죽은 노드를
  유령으로 남기므로 판정에 쓰면 안 된다 — 실제로 버튼이 안 먹는 사고가 났다.
- 버튼을 추가하면 `COMMANDS` + `WORKFLOW` + (터미널이 필요하면) `TERMINAL_COMMANDS`
  + (로봇이 움직이면) `motion_labels` 를 같이 손본다.
  `my_robot_operator_tools/test_launcher_process_check.py`가 배선을 검사한다.

## 기록 규칙

의미 있는 작업을 마치면 `notes/dev-log.md`에 날짜와 함께 항목을 추가하고,
"다음 할 일" 섹션을 갱신한 뒤 커밋한다. 커밋된 것만 매일 밤 데스크탑 허브로 백업된다.

## Remote Work Notes

- This environment is usually accessed through SSH. Do not assume local Obsidian notes are available.
- For debugging, setup, deployment, or system administration work, leave a concise work note under `~/work-notes/`.
- Use filename format `YYYY-MM-DD-HHMM-topic.md`.
- Include these sections: Context, Goal, Commands Run, Files Changed, Findings, Resolution, Follow-up, Sensitive Data Policy.
- Do not record secrets, passwords, API keys, private keys, full tokens, or private customer data. Use aliases such as `robot01`, `training-server`, or `internal-registry` for sensitive host or service details.
