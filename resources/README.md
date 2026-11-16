# resources — 맵과 레이스라인 파일

| 폴더 | 파일 | 만드는 곳 |
| --- | --- | --- |
| `maps/` | `<트랙>.pgm/.yaml` 원본 SLAM 맵. **위치추정은 이것만 쓴다** | `f1_localization` mapping.launch.py + map_saver_cli |
| `maps/` | `<트랙>_tape.pgm/.yaml` 카메라 구간 테이프를 벽으로 칠한 맵. **레이스라인 계산용** | `f1_localization` tape_mapping_node |
| `raceline/` | `<트랙>.csv` TUMFTM 형식 (s; x; y; psi; kappa; vx; ax), 맵 좌표 | `~/Raceline-Optimization` |

- 이름은 트랙 하나에 한 단어로 맞춘다: `track.yaml`, `track_tape.yaml`, `track.csv`.
- 시연장에서 새로 찍으면 날짜를 붙이지 말고 덮어쓴 뒤, 커밋 메시지와 `field/` 태그로 구분한다.
- 절차는 [docs/raceline.md](../docs/raceline.md).
