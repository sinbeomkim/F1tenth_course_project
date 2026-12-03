# Rosbag 카메라 모델 실습

이 차량의 카메라 모델은 각 픽셀의 HSV 색상으로 테이프 여부를 예측하는 은닉층 1개의 신경망이다. 차량에서 보정한 색 범위로 가중치를 초기화하고 rosbag 픽셀로 학습한다. 같은 색의 물체를 형태로 구별하는 기능은 없다. 예측 마스크는 기존 바닥 보정과 중앙선 추정기에 연결되고, 주행 판단 노드는 기존 LiDAR Gap Follow와 카메라 차선 추종 명령을 선택한다.

## 정답 마스크 만들기

Jetson의 `~/bags/tape_review_170259`는 학습 후보 30쌍, `~/bags/tape_review_173352`는 다른 주행에서 뽑은 평가 후보 20쌍이다. 각 쌍은 같은 이름 앞부분을 가진 `_image.png`와 `_mask.png`로 구성된다. 마스크는 HSV 자동 라벨 초안이다.

1. 이미지 편집기에서 원본을 아래 레이어, 마스크를 위 레이어에 놓고 위 레이어의 불투명도를 낮춰 정렬을 확인한다.
2. 마스크 레이어에서 실제 차선 테이프가 보이는 부분의 폭 전체를 흰색(255)으로 칠한다. 반사, 차체, 바닥, 테이프 사이 공간은 검은색(0)으로 칠한다. 가려진 구간은 추측해서 잇지 않는다. 차선이 없는 프레임은 전부 검은색으로 둔다.
3. 위 레이어의 불투명도를 100%로 되돌리고 마스크만 원래 크기와 이름의 흑백 PNG로 저장한다. 검토가 끝난 원본과 마스크 쌍만 별도의 `~/bags/tape_train_done`, `~/bags/tape_val_done` 폴더로 복사한다. 주행 단위 분리를 유지한다.
4. 곡선, 한쪽만 보이는 장면, 반사와 그림자, 차선 없는 장면을 포함한다. 같은 실수를 반복하면 해당 조건의 다른 주행에서 프레임을 더 뽑는다.

## 학습과 평가

Jetson의 bash에서 다음을 실행한다. zsh에서는 setup.zsh를 사용한다.

```bash
source ~/f1tenth_ws/install/setup.bash
source ~/wall_follow/install/setup.bash
cd ~/F1tenth_course_project/perception/f1_perception
ros2 run f1_perception train_tape --labels ~/bags/tape_train_done \
  --validation-labels ~/bags/tape_val_done --config config/lane_detection.yaml \
  --output ~/bags/tape_reviewed.npz
```

출력의 reviewed_IoU는 예측과 수작업 정답의 차선 영역 교집합을 합집합으로 나눈 값이다. FP는 잘못 차선으로 잡은 픽셀, FN은 놓친 차선 픽셀이다. 평가 출력과 실제 마스크를 함께 확인한다.

## 기본 학습 모델 재생

```bash
source ~/f1tenth_ws/install/setup.bash
source ~/wall_follow/install/setup.bash
ros2 launch f1_bringup bag.launch.py bag:=$HOME/bags/lane_1129_173620_lap1 rate:=0.6
```

로컬 ROS 도메인 87에서 센서 입력 3개와 재생 시계를 사용한다. 최종 계산 명령은 /replay/drive, 영상으로 복원한 중앙선은 /perception/lane_center에 나온다. 재생 관찰용 터미널에는 ROS_LOCALHOST_ONLY=1과 ROS_DOMAIN_ID=87을 설정한다.
