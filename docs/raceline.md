# 맵과 레이스라인

> 문서 안내: [README](../README.md) · [기여 규칙](../CONTRIBUTING.md) · [보정](calibration.md) · **맵과 레이스라인**

```text
1. 라이다 SLAM 맵            → resources/maps/track.yaml      위치추정용 원본
2. 카메라 테이프 → 맵        → resources/maps/track_tape.yaml  카메라 extrinsic + 위치추정으로 테이프를 맵에 자동으로 옮긴 맵
3. 레이스라인 계산 (PC)      → resources/raceline/track.csv    ~/Raceline-Optimization (TUM 도구)
4. 주행                      race.launch.py raceline_csv:=.../track.csv
```

레이스라인 **계산**은 TUM 도구가 한다(이 저장소에 없다). 이 저장소는 맵을 만들고(1~2), 계산된 CSV를
따라가는 노드(`f1_control/raceline_follow_node`)만 있다.

## 1. 라이다 SLAM 맵

카메라 구간은 벽이 없어 이 맵에 경계가 안 찍힌다. 그래도 한 바퀴 전체를 돈다 (루프가 닫혀야 한다).

```bash
f110                                                 # 차량, LiDAR, 조이스틱, odom (README 5장)
ros2 launch f1_localization mapping.launch.py         # slam_toolbox
rviz2                                                # Fixed Frame: map, Add → /map
# 조이스틱으로 저속 한 바퀴. 맵이 다 닫히면:
ros2 run nav2_map_server map_saver_cli -f ~/wall_follow/src/f1tenth_wall_gap_follow/resources/maps/track
```

맵 이미지에 사람이나 잡동사니가 찍혔으면 GIMP로 지운다. 이 원본 맵이 위치추정 기준이다.

## 2. 카메라 테이프를 맵에 옮기기 (자동)

손으로 그리지 않는다. 좌표가 이렇게 이어진다:

```text
카메라 픽셀 ─[내부값 + extrinsic]─▶ 차 기준 바닥 좌표(base_link) ─[particle filter 위치]─▶ 라이다 맵 좌표
             lane_detection_node    /perception/lane_center         tape_mapping_node: 차선 양옆을 벽으로 칠함
```

카메라 보정(내부값 + extrinsic, [calibration.md](calibration.md) 2장)과 1장의 라이다 맵이 먼저다.

```bash
f110
ros2 launch spinnaker_camera_driver driver_node.launch.py camera_type:=blackfly_s serial:="'<카메라 시리얼>'"   # 카메라
ros2 launch f1_localization localize.launch.py map:=<repo>/resources/maps/track.yaml      # RViz 2D Pose Estimate
ros2 run f1_perception lane_detection_node --ros-args \
    --params-file $(ros2 pkg prefix f1_perception)/share/f1_perception/config/lane_detection.yaml
ros2 launch f1_localization mapping.launch.py tape_map:=<repo>/resources/maps/track.yaml
# 카메라 구간을 차선 가운데로 천천히(0.5 m/s 이하) 2~3번 지나간다. Ctrl+C로 끝내면 저장된다.
```

결과 `resources/maps/track_tape.pgm/.yaml`을 열어 카메라 구간의 두 테이프가 파이프 끝과 이어지는지 본다.
끊긴 곳이 있으면 그 구간을 같은 방법으로 한 번 더 천천히 지나간다 (`tape_mapping.yaml`의 `min_hits`번 이상 찍힌 칸만 칠한다).
테이프가 파이프에서 어긋나게 찍히면 extrinsic이나 위치추정이 틀린 것이다. 맵을 고치지 말고 보정부터 다시 한다.
**이 맵은 레이스라인 계산에만 쓴다.** 위치추정에 쓰면 라이다에 안 보이는
테이프 때문에 위치가 틀어진다.

## 3. 레이스라인 계산 (~/Raceline-Optimization)

[CL2-UWaterloo/Raceline-Optimization](https://github.com/CL2-UWaterloo/Raceline-Optimization)
(TUMFTM global_racetrajectory_optimization의 F1TENTH용 fork)이 이미 `~/Raceline-Optimization`에 있다.

**ROS가 쓰는 Python에 바로 설치하지 않는다.** 오래된 버전 고정이 많아 setuptools 등이 바뀌면 colcon이 깨진다.

```bash
conda create -n raceline python=3.8 -y && conda activate raceline
cd ~/Raceline-Optimization && pip install -r requirements.txt     # 먼저 sudo apt install python3-dev python3-tk
```

1. `map_converter.ipynb`로 `track_tape` 맵에서 중심선 + 폭 CSV를 만든다 (확인 필요: 노트북의 입력 형식과 출력 열).
   `sanity_check.ipynb`로 확인한다.
2. `params/` 안의 F1TENTH용 차량 설정에서 우리 차 값으로 바꾼다:

   | 값 | 우리 차 | 근거 |
   | --- | --- | --- |
   | `curvlim` | `tan(min(δ_left, δ_right)) / 0.324` (실제 조향각). 2026-11-26 왼쪽 최대 약 0.2855 rad (서보 0.341)면 **약 0.91**. 오른쪽 최대를 다시 재서 더 작으면 그 값으로 ([calibration.md](calibration.md) 1.10) | 최대 곡률 = 1/최소 회전반경 |
   | `width` / `length` | 0.31 / 0.58 | vehicle.yaml, sim.yaml |
   | `width_opt` | **0.6 이상** | 차폭 + 양쪽 여유. `raceline_follow.yaml`의 장애물 띠 폭(0.31 + 2×0.10 = 0.51)보다 커야 벽을 장애물로 보지 않는다 |
   | `v_max` | 4.0 | 실차 속도는 `speed_scale`로 따로 줄인다 |
   | `ggv.csv`, `ax_max_machines.csv` | 처음엔 낮게 | 시연 모터로 바꾼 뒤 잰 가속·감속으로 고친다 |

3. 계산: `python3 main_globaltraj_f110.py --map_name track` (최적화 방식은 `mincurv_iqp`부터).
4. 결과 `outputs/track/traj_race_cl.csv`를 `resources/raceline/track.csv`로 복사해 커밋한다.

## 4. 주행

```bash
ros2 launch f1_bringup race.launch.py mode:=car raceline_csv:=<repo>/resources/raceline/track.csv
```

- RViz에서 `/map`과 `/control/raceline_path`를 같이 띄워 레이스라인이 트랙 위에 제대로 놓였는지 먼저 본다.
  어긋나 있으면 맵 좌표 변환(2번 노트북)이 틀린 것이다.
- `/control/raceline_status`가 `blocked`로 자주 바뀌면 레이스라인이 벽에 너무 붙은 것이다. `width_opt`를 키워 다시 계산한다.
- 처음엔 `raceline_follow.yaml`의 `speed_scale`을 0.4~0.6으로 두고 올린다.
- 카메라 구간에서 위치추정이 유지되는지 bag으로 확인한다. 안 되면 `camera_mode: section`으로 카메라 구간을 카메라에 맡긴다.
