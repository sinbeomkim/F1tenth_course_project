#!/usr/bin/env python3
"""시연 트랙 모양의 시뮬 맵을 만든다 (f1tenth_gym_ros 시뮬 + RViz).

한 바퀴 루프. 3/4은 덕트 벽(바닥에 눕힌 둥근 관, 라이다 구간), 1/4은 바닥 노란 테이프만(카메라 구간).
테이프는 덕트와 같은 폭으로 덕트 끝에 이어진다 (자공실 최종 시연 안내 5쪽 트랙 그림. 폭 숫자는 안내에 없다).
라이다 구간 박스 3개: A 벽에 붙음, B 벽과의 틈이 차폭보다 좁음(반대쪽으로 지나야 함), C 통로 한가운데.

    cd resources/maps/sim && python3 make_demo_track.py .
    # demo_track.png/.yaml        시뮬 + RViz 맵 (sim.yaml map_path)
    # demo_track_floor.png/.yaml  가상 카메라용 컬러 바닥 그림 (race.launch.py sim_floor:=)
    # demo_track_preview.png      한눈에 보는 그림

- 출발점은 (0, 0), 방향 +x. sim.yaml의 sx, sy, stheta 기본값(0, 0, 0) 그대로 쓴다.
- 시뮬은 밝기 128 이하를 벽으로 본다. 테이프는 TAPE_VALUE(180)로 칠한다:
  시뮬에서는 빈 바닥(LiDAR에 안 보임), RViz(map_server trinary)에서는 unknown 색으로 보인다.
- 크기 값은 시연장 실측 전 가정값이다. 바꾸면 아래 상수만 고치고 다시 돌린다.
- 덕트 높이(= 지름)는 차 LiDAR 평면과 카메라보다 높아야 한다. vehicle.yaml 값으로 확인하고, 아니면 멈춘다.
  시뮬 LiDAR는 2D라 높이와 상관없이 맵의 검은 칸을 본다. 높이는 가상 카메라 화면과 이 확인에만 쓴다.
"""
import argparse
import os

import cv2
import numpy as np
import yaml
from scipy.interpolate import splev, splprep

CORRIDOR_W = 1.60       # 트랙 폭: 두 덕트 안쪽 면 사이 [m]. 가정값
LANE_W = 1.70           # 두 테이프 중심 사이 [m] (lane_detection lane_width_m). 가정값
TAPE_W = 0.05           # 테이프 폭 [m]
PIPE_D = 0.30           # 덕트 지름 = 높이 [m]. 12인치 덕트 가정값. 차 꼭대기(약 0.27 m)보다 높게
ROOM_WALL_T = 0.10      # 로비 벽 두께 [m]
BOX = 0.40              # 박스 한 변 [m]. 가정값
GAP_B = 0.20            # 박스 B와 벽 사이 틈 [m]. 차폭보다 좁아야 한다
CAR_W = 0.31            # 차폭 (vehicle.yaml)
CAMERA_FRACTION = 0.25  # 카메라 구간이 한 바퀴에서 차지하는 비율
ROOM_MARGIN = 2.0       # 트랙 바깥쪽 로비 벽까지 [m]
RES = 0.025             # 맵 해상도 [m/px]
TAPE_VALUE = 180        # 129~204: 시뮬은 빈 바닥, RViz는 unknown
FLOOR_RES = 0.01        # 가상 카메라용 바닥 그림 해상도 [m/px]. 가까운 테이프가 깨지지 않게 맵보다 곱게
FLOOR_BGR, TAPE_BGR = (105, 108, 112), (20, 215, 240)    # 바닥 회색, 노란 테이프 (HSV H 약 27)
BOX_BGR = (30, 120, 240)                                # 주황 박스 (HSV H 약 13: 노랑 아님)
MIN_RADIUS = 1.5        # 중심선 최소 회전 반경 [m] (실차 최대 조향 반경 약 1.2 m + 여유)

# 중심선 조정점 (반시계 방향으로 달린다). 긴 직선, 헤어핀, 시케인(S자), 큰 곡선이 섞인 F1식 루프
CONTROL = [(-5.0, 0.0), (0.0, 0.0), (5.0, 0.0), (7.6, 0.9), (8.7, 3.0), (8.4, 5.2),
           (7.0, 7.1), (4.8, 7.6), (2.4, 7.5), (0.6, 6.7), (-1.2, 6.8), (-3.2, 7.6),
           (-5.6, 7.3), (-7.4, 5.8), (-7.8, 3.6), (-7.1, 1.2)]
DS = 0.02               # 중심선 점 간격 [m]
VEHICLE_YAML = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../../bringup/f1_bringup/config/vehicle.yaml')

# 박스: (이름, 한 바퀴 중 위치 비율, 중심선에서 왼쪽(+) 오프셋 [m])
HALF = CORRIDOR_W / 2
BOXES = [
    ('A', 0.12, -(HALF - BOX / 2)),               # 오른쪽 벽에 붙음
    ('B', 0.30, +(HALF - GAP_B - BOX / 2)),       # 왼쪽 벽과 GAP_B 틈
    ('C', 0.47, 0.0),                             # 한가운데
]


def centerline():
    """조정점을 지나는 닫힌 스플라인. 출발점 (0, 0), 방향 +x로 맞춘 점, 접선, 곡률, 길이."""
    pts = np.array(CONTROL + CONTROL[:1])   # per=1은 마지막 점을 첫 점의 반복으로 보고 쓰지 않는다
    tck, _ = splprep([pts[:, 0], pts[:, 1]], s=0, per=1)
    u = np.linspace(0, 1, 40000, endpoint=False)
    x, y = splev(u, tck)
    seg = np.hypot(np.diff(np.r_[x, x[0]]), np.diff(np.r_[y, y[0]]))
    s = np.r_[0.0, np.cumsum(seg)[:-1]]
    length = seg.sum()
    s_new = np.arange(0.0, length, DS)
    u_new = np.interp(s_new, s, u)
    x, y = splev(u_new, tck)
    dx, dy = splev(u_new, tck, der=1)
    ddx, ddy = splev(u_new, tck, der=2)
    kappa = (dx * ddy - dy * ddx) / np.power(dx * dx + dy * dy, 1.5)

    # (0, 0)에 가장 가까운 점을 시작으로 돌리고, 그 접선이 +x가 되게 회전
    i0 = int(np.argmin(np.hypot(x, y)))
    x, y, dx, dy, kappa = (np.roll(a, -i0) for a in (x, y, dx, dy, kappa))
    yaw0 = np.arctan2(dy[0], dx[0])
    c, s_ = np.cos(-yaw0), np.sin(-yaw0)
    xy = np.stack([x - x[0], y - y[0]], axis=1) @ np.array([[c, s_], [-s_, c]])
    tangent = np.stack([dx, dy], axis=1) @ np.array([[c, s_], [-s_, c]])
    tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
    return xy, tangent, kappa, len(xy) * DS


def camera_mask(xy, length):
    """맨 서쪽(x 최소) 점을 가운데로 한 바퀴의 CAMERA_FRACTION 구간."""
    n = len(xy)
    center = int(np.argmin(xy[:, 0]))
    half = int(round(CAMERA_FRACTION * n / 2))
    idx = (np.arange(center - half, center + half)) % n
    mask = np.zeros(n, bool)
    mask[idx] = True
    return mask


def runs(mask):
    """원형 배열에서 True가 이어진 구간들의 인덱스 목록 (닫힌 루프라 끝과 처음이 이어질 수 있다)."""
    n = len(mask)
    start = int(np.argmin(mask)) if mask.any() and not mask.all() else 0
    order = (np.arange(n) + start) % n
    out, cur = [], []
    for i in order:
        if mask[i]:
            cur.append(i)
        elif cur:
            out.append(np.array(cur))
            cur = []
    if cur:
        out.append(np.array(cur))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('out_dir')
    parser.add_argument('--name', default='demo_track')
    args = parser.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)

    xy, tangent, kappa, length = centerline()
    normal = np.stack([-tangent[:, 1], tangent[:, 0]], axis=1)   # 왼쪽
    cam = camera_mask(xy, length)
    radius = np.abs(1.0 / np.where(np.abs(kappa) < 1e-9, 1e-9, kappa))

    # 크기 확인 (그리기 전에)
    assert radius.min() >= MIN_RADIUS, f'중심선 최소 반경 {radius.min():.2f} m < {MIN_RADIUS}'
    assert radius.min() > HALF + PIPE_D, '안쪽 벽이 스스로 겹친다'
    vehicle = yaml.safe_load(open(VEHICLE_YAML))['/**']['ros__parameters']
    assert vehicle['lidar_z_m'] <= PIPE_D - 0.03, f"LiDAR 평면({vehicle['lidar_z_m']} m)이 덕트 꼭대기 3 cm 안쪽에 안 든다"
    assert vehicle['camera_z_m'] < PIPE_D, f"덕트({PIPE_D} m)가 카메라({vehicle['camera_z_m']} m)보다 낮다"
    assert GAP_B < CAR_W, '박스 B 틈이 차폭보다 넓다'
    assert (CORRIDOR_W - BOX) / 2 > CAR_W + 0.2, '박스 C 양옆이 너무 좁다'
    box_idx = {name: int(frac * len(xy)) for name, frac, _ in BOXES}
    for name, i in box_idx.items():
        near = (np.arange(i - 100, i + 100)) % len(xy)   # 박스 앞뒤 2 m
        assert not cam[near].any(), f'박스 {name}가 카메라 구간에 걸친다'

    # 박스 (트랙 방향에 맞춰 돌린 정사각형)
    box_info = []
    for name, frac, offset in BOXES:
        i = box_idx[name]
        t, nrm = tangent[i], normal[i]
        center = xy[i] + nrm * offset
        corners = [center + a * t * BOX / 2 + b * nrm * BOX / 2 for a, b in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
        box_info.append((name, i * DS, center, corners, HALF - (offset + BOX / 2), HALF + (offset - BOX / 2)))

    # 그림 범위: 트랙 + 로비 여유. 원점은 맵과 바닥 그림이 같다
    reach = HALF + PIPE_D + ROOM_MARGIN + 0.5
    xmin, ymin = xy.min(axis=0) - reach
    xmax, ymax = xy.max(axis=0) + reach
    origin = [float(round(xmin, 4)), float(round(ymin, 4)), 0.0]
    xmin, ymin = origin[:2]
    tape_line, pipe_line = LANE_W / 2, HALF + PIPE_D / 2    # 중심선에서 테이프 중심, 덕트 축까지

    def draw(res, floor, wall, tape, box):
        """트랙을 res [m/px]로 그린다. 색은 (밝기,) 또는 (B, G, R). 행 0 = ymin (저장할 때 뒤집는다).
        wall은 [(덕트 폭 비율, 색)]: 넓은 것부터 겹쳐 그려 가운데로 갈수록 색이 바뀐다. 로비 벽은 첫 색."""
        w, h = int(np.ceil((xmax - xmin) / res)), int(np.ceil((ymax - ymin) / res))
        img = np.full((h, w) if len(floor) == 1 else (h, w, 3), floor if len(floor) == 3 else floor[0], np.uint8)

        def px(p):
            return np.round((np.asarray(p) - [xmin, ymin]) / res).astype(np.int32)

        def line(points, color, width):
            cv2.polylines(img, [px(points).reshape(-1, 1, 2)], False, color,
                          max(1, int(round(width / res))), cv2.LINE_8)

        # 테이프 (카메라 구간), 덕트 벽 (라이다 구간). 덕트는 양 끝을 한 점씩 늘려 테이프 끝점과 겹치게 한다
        # shortcut: 굵은 선이라 덕트 끝이 반지름(0.15 m)만큼 둥글게 더 나온다 (가상 카메라는 평평한 끝).
        # 시연장 실측으로 트랙을 다시 만들 때 끝을 맞추려면 덕트를 다각형으로 그린다
        n = len(xy)
        for seg in runs(cam):
            for side in (+1, -1):
                line(xy[seg] + side * normal[seg] * tape_line, tape, TAPE_W)
        for seg in runs(~cam):
            seg = np.r_[(seg[0] - 1) % n, seg, (seg[-1] + 1) % n]
            for side in (+1, -1):
                for frac, color in wall:
                    line(xy[seg] + side * normal[seg] * pipe_line, color, PIPE_D * frac)
        rx0, ry0 = xy.min(axis=0) - (HALF + PIPE_D + ROOM_MARGIN)      # 로비 벽
        rx1, ry1 = xy.max(axis=0) + (HALF + PIPE_D + ROOM_MARGIN)
        line([(rx0, ry0), (rx1, ry0), (rx1, ry1), (rx0, ry1), (rx0, ry0)], wall[0][1], ROOM_WALL_T)
        for *_, corners, _, _ in box_info:
            cv2.fillPoly(img, [px(corners).reshape(-1, 1, 2)], box)
        return img, px

    img, px = draw(RES, (255,), [(1.0, (0,))], (TAPE_VALUE,), (0,))
    h, w = img.shape

    # 그린 뒤 확인: 출발점이 비었는지, 박스 B 틈이 막히지 않았는지
    def is_free(p):
        c, r = px(p)
        return img[r, c] > 128
    assert is_free((0.0, 0.0)), '출발점이 벽 안이다'
    iB = box_idx['B']
    assert is_free(xy[iB] + normal[iB] * (HALF - GAP_B / 2)), '박스 B 틈이 그림에서 막혔다'

    # 저장 (이미지 위쪽 = y 큰 쪽)
    png = os.path.join(args.out_dir, args.name + '.png')
    cv2.imwrite(png, np.flipud(img))
    meta = {'image': args.name + '.png', 'mode': 'trinary', 'resolution': RES, 'origin': origin,
            'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196}
    with open(os.path.join(args.out_dir, args.name + '.yaml'), 'w') as f:
        yaml.safe_dump(meta, f, sort_keys=False)

    # 가상 카메라용 컬러 바닥 그림 (f1_perception sim_camera_node가 읽는다)
    # 덕트 밑 그림자: 바닥에 닿는 가운데일수록 어둡다. 카메라는 덕트 아래쪽 틈으로 이 바닥을 본다
    shadow = [(f, tuple(int(c * (0.3 + 0.5 * f)) for c in FLOOR_BGR)) for f in (1.0, 0.8, 0.6, 0.4, 0.2)]
    floor, _ = draw(FLOOR_RES, FLOOR_BGR, shadow, TAPE_BGR, BOX_BGR)
    cv2.imwrite(os.path.join(args.out_dir, args.name + '_floor.png'), np.flipud(floor))
    # 가상 카메라가 세워서 그릴 물체: 덕트 축을 바닥에 내린 선(0.1 m 간격), 박스 바닥 꼭짓점 [m]
    n = len(xy)
    pipes = []
    for seg in runs(~cam):
        seg = np.r_[(seg[0] - 1) % n, seg, (seg[-1] + 1) % n]
        for side in (+1, -1):
            line = xy[seg] + side * normal[seg] * pipe_line
            pipes.append(np.round(np.vstack([line[::5], line[-1:]]), 3).tolist())
    floor_meta = {'image': args.name + '_floor.png', 'resolution': FLOOR_RES, 'origin': origin,
                  'lane_width_m': LANE_W,   # 두 테이프 중심 사이 (lane_detection의 lane_width_m)
                  'pipe_diameter_m': PIPE_D, 'box_height_m': BOX,
                  'boxes': [np.round(corners, 3).tolist() for *_, corners, _, _ in box_info],
                  'pipes': pipes}
    with open(os.path.join(args.out_dir, args.name + '_floor.yaml'), 'w') as f:
        yaml.safe_dump(floor_meta, f, sort_keys=False, default_flow_style=None)

    # 미리보기
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(12, 7))
    ax.imshow(img, cmap='gray', origin='lower', extent=(xmin, xmin + w * RES, ymin, ymin + h * RES))
    for seg in runs(~cam):
        ax.plot(xy[seg, 0], xy[seg, 1], color='tab:blue', lw=1, ls='--')
    for seg in runs(cam):
        ax.plot(xy[seg, 0], xy[seg, 1], color='tab:orange', lw=2, ls='--')
    ax.annotate('', xy=(1.2, 0), xytext=(0, 0), arrowprops=dict(color='tab:green', width=3))
    ax.text(0, -0.5, 'start (0,0)', color='tab:green', ha='center', va='top')
    for name, s_box, center, corners, left, right in box_info:
        ax.text(center[0], center[1] + 0.55, name, color='tab:red', ha='center', fontsize=13, weight='bold')
    cx, cy = xy[cam].mean(axis=0)
    ax.text(cx + 1.6, cy, 'camera\n(tape only)', color='tab:orange', ha='left', va='center')
    ax.set_title(f'{args.name}: loop {length:.1f} m, camera {cam.sum() * DS:.1f} m, '
                 f'min radius {radius.min():.2f} m')
    ax.set_aspect('equal')
    fig.tight_layout()
    fig.savefig(os.path.join(args.out_dir, args.name + '_preview.png'), dpi=110)

    # 요약
    print(f'{png}: {w}x{h} px, {RES} m/px, origin ({xmin:.2f}, {ymin:.2f})')
    print(f'한 바퀴 {length:.1f} m, 카메라 구간 {cam.sum() * DS:.1f} m ({cam.mean() * 100:.0f}%), '
          f'중심선 최소 반경 {radius.min():.2f} m (카메라 구간 {radius[cam].min():.2f} m)')
    for name, s_box, center, corners, left, right in box_info:
        print(f'박스 {name}: 출발점에서 {s_box:.1f} m, 중심 ({center[0]:.2f}, {center[1]:.2f}), '
              f'왼쪽 틈 {left:.2f} m, 오른쪽 틈 {right:.2f} m')


if __name__ == '__main__':
    main()
