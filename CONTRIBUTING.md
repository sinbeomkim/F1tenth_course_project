# 기여 규칙

> 문서 안내: [README](README.md) · **기여 규칙** · [보정](docs/calibration.md) · [맵과 레이스라인](docs/raceline.md)

브랜치, PR, 리뷰, 태그 규칙이다. 구조와 실행법은 README에 있다.

## 1. 브랜치

| 브랜치 | 용도 | 규칙 |
| --- | --- | --- |
| `main` | 기준 | 항상 빌드와 테스트가 통과하는 상태. 직접 push하지 않는다 |
| `<영역>/<주제>` | 작업 | 짧게 쓰고 PR로 `main`에 합친 뒤 지운다 |
| 태그 `field/<YYYY-MM-DD>` | 실차에서 돌린 커밋 | 같은 날 두 번이면 `field/<YYYY-MM-DD>-2` |

`<영역>`은 아래 중 하나만 쓴다. 새 단어를 만들지 않는다.

| 영역 | 고치는 곳 |
| --- | --- |
| `perception` | `perception/` |
| `planning` | `planning/`, `resources/raceline/` |
| `control` | `control/` |
| `localization` | `localization/`, `resources/maps/` |
| `bringup` | `bringup/`, 차량 상수 |
| `docs` | 문서만 |
| `chore` | `.gitignore`, `install_scripts/`, 빌드 설정 |

`<주제>`는 무엇을 바꾸는지 보이게 소문자 kebab-case 영어로 쓴다. 사람 이름과 날짜는 넣지 않는다.

```text
perception/yolo-lane-mask
control/raceline-speed-scale
planning/guard-threshold
localization/pf-motion-noise
```

## 2. 작업 순서

명령어는 [README](README.md) 9장 "작업 시작하기"에 있다 (처음 clone, 브랜치 만들기, push, PR, 정리, 충돌).

## 3. PR

- 제목은 `<영역>: <무엇을 왜>` 형식의 영어 한 줄이다. 예: `planning: widen wall_far_m for the 1.6 m corridor`
- 설명은 PR 템플릿(무엇을 왜 / 바뀐 것 / 확인한 것 / 남은 일)을 채운다.
- **main에는 김신범(판단 담당, README 8장)만 합친다.** 작성자는 브랜치를 push하고 PR을 연 뒤 기다린다.
  김신범이 확인하고 squash merge한 뒤 브랜치를 지운다. 김신범의 PR은 다른 영역 1명이 먼저 본다.
- 한 PR에는 한 영역만. 폴더 이동과 동작 변경은 한 PR에 섞지 않는다.
- PR이 열려 있는 동안 `main`이 바뀌면 `git switch <내 브랜치> && git merge main`으로 맞춘 뒤 다시 push한다.

## 4. 올리기 전에 확인

- [ ] `colcon build --symlink-install`
- [ ] `colcon test --packages-select <고친 패키지>` 와 `colcon test-result --verbose`
- [ ] gap follow를 고쳤으면 `control/gap_follow/test/sim_regression.py` 결과(충돌 수, 평균 속도)를 PR에 적는다
- [ ] 실차에 영향이 있으면 시뮬에서 `race.launch.py mode:=sim`으로 한 바퀴 돌린 결과를 적는다
- [ ] 새 계산 로직에는 ROS 없이 도는 테스트를 하나 이상 붙인다

## 5. 영역 사이 약속

- **토픽**: README 2장 표가 약속이다. 이름이나 뜻을 바꾸려면 그 표와 받는 쪽 코드를 같은 PR에서 고치고, 받는 영역 담당에게 리뷰를 받는다.
- **차량 상수**: `bringup/f1_bringup/config/vehicle.yaml`에만 둔다. 다른 곳에 복사하지 않는다.
  예외로 수업 코드(`gap_follow`, `wall_follow`) 안의 같은 값은 함께 고친다.
- **튜닝 값**: 각 패키지 `config/*.yaml`에 둔다. 코드에 숫자를 직접 쓰지 않는다.
  yaml 최상위 키는 `/**:`이다 (노드 이름으로 쓰면 launch가 붙인 이름과 달라 조용히 무시될 수 있다).
- **실측값**: yaml 주석에 날짜와 출처를 적는다. 재지 않은 값은 `가정값:` 또는 `확인 필요:`라고 적는다.

## 6. 실차

- 실차에서 돌린 커밋에는 `field/<YYYY-MM-DD>` 태그를 붙여 push한다.
- 문제가 생기면 마지막 `field/` 태그로 돌아간다.
- 실차 bag을 녹화했으면 그 태그를 같이 적어 둔다 (어떤 코드로 찍은 bag인지 알 수 있게).
