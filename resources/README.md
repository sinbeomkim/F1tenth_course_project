# resources — 시뮬 맵과 기록 도구

| 폴더 | 파일 | 쓰는 곳 |
| --- | --- | --- |
| `maps/sim/` | `demo_track.yaml`(+ 이미지), `demo_track_floor.yaml` 시연 트랙 모양 시뮬 맵과 바닥 그림 (`make_demo_track.py`로 만든다) | 시뮬 (`sim_test.launch.py`, 가상 카메라) |
| `maps/sim/` | `sim_recorder.py`, `analyze_run.py`, `make_run_video.py` | 시뮬 주행 기록·요약·영상 |

- 레이스라인과 실차 SLAM 맵은 2026-11-29에 뺐다 (주행은 gap follow + 카메라 구간 차선 추종).
