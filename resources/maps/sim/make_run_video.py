#!/usr/bin/env python3
"""sim_recorder.py 기록(csv)으로 주행 영상(mp4)을 만든다. 화면 녹화 없이 PPT용 영상을 얻으려고 쓴다.

    python3 make_run_video.py <기록 csv> <출력 mp4> [--laps 3]

주행 중에 화면을 녹화하면 CPU를 나눠 써서 주행이 흔들린다 (2026-11-22 시뮬에서 확인). 그래서 주행은 녹화 없이
기록만 하고, 영상은 끝난 뒤 기록으로 그린다.
    왼쪽   위에서 본 트랙 (demo_track_floor.png), 차, 지나온 길 (색 = 주행 방식: gap 초록, 차선 주황, 정지 빨강)
    오른쪽 기록된 위치에서 가상 카메라 화면을 다시 그리고 차선 인식(detect_center)을 다시 돌린 결과 (빨간 선 = 중앙선)
           주행 중 화면 그대로가 아니라 같은 위치·같은 코드로 다시 계산한 화면이다 (지연·잡음 없음)
영상 속도는 실제 시간과 같다 (기록 20 Hz = 20 fps). 필요: ROS 환경 (f1_perception 설치본).
"""
import argparse
import csv
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import make_demo_track as track  # noqa: E402
from f1_perception.lane_detection_node import PARAMS, STRAIGHT, detect_center, ground_homography  # noqa: E402
from f1_perception.sim_camera_node import (  # noqa: E402
    CALIB_GROUND, base_floor_to_pixel, calib_pixels, intrinsics, load_yaml, mount_from_vehicle, obstacle_faces, render)

REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
W, H = 1920, 1080
MAP_BOX = (0, 110, 1280, 1080)             # x0, y0, x1, y1
CAM_BOX = (1290, 150, 1910, 538)           # 1920x1200 영상을 같은 비율로
MODE_BGR = {'gap': (60, 180, 60), 'lane': (0, 140, 255), 'raceline': (255, 120, 0), 'stop': (0, 0, 230), '': (150, 150, 150)}
BODY = (-0.12, 0.46, 0.155)                # 뒤축 기준 차체 뒤·앞·반폭 [m]


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('csv')
    ap.add_argument('mp4')
    ap.add_argument('--laps', type=int, default=3, help='출발 후 이만큼 돌고 1초 뒤에서 끝 (0이면 기록 전부)')
    args = ap.parse_args()

    rows = list(csv.DictReader(open(args.csv)))
    t = np.array([float(r['t']) for r in rows])
    xs, ys, yaws = (np.array([float(r[k]) for r in rows]) for k in ('x', 'y', 'yaw'))
    s = np.array([float(r['s']) for r in rows])
    v = np.array([float(r['v']) for r in rows])
    cam_sec = np.array([int(r['camera_sec']) for r in rows])
    mode = [r['mode'] for r in rows]

    # 바퀴 세기: 트랙 위 거리 s를 출발선에서 끊기지 않게 이어 붙인 실제 주행 거리로 센다
    # (출발선 근처에서 s가 0과 끝값 사이를 오가도 바퀴 수가 늘지 않게)
    length = track.centerline()[3]
    ds = np.diff(s)
    ds[ds < -length / 2] += length
    ds[ds > length / 2] -= length
    lap_at = (np.r_[0.0, np.cumsum(ds)] // length).astype(int)
    end = len(rows)
    if args.laps > 0:
        done = np.flatnonzero(lap_at >= args.laps)
        if not len(done):
            sys.exit(f'기록에 {args.laps}바퀴가 없다 (최대 {lap_at[-1]}바퀴)')
        end = min(len(rows), done[0] + 20)

    # 위에서 본 트랙: 바닥 그림을 트랙 범위로 잘라 패널에 맞춘다
    meta = load_yaml(os.path.join(HERE, 'demo_track_floor.yaml'))
    floor = cv2.imread(os.path.join(HERE, meta['image']))
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    cxy, _, _, _ = track.centerline()
    lo, hi = cxy.min(axis=0) - 1.3, cxy.max(axis=0) + 1.3
    rows_px = floor.shape[0]
    c0, c1 = int((lo[0] - ox) / res), int((hi[0] - ox) / res)
    r0, r1 = rows_px - 1 - int((hi[1] - oy) / res), rows_px - 1 - int((lo[1] - oy) / res)
    crop = floor[r0:r1, c0:c1]
    bw, bh = MAP_BOX[2] - MAP_BOX[0], MAP_BOX[3] - MAP_BOX[1]
    k = min(bw / crop.shape[1], bh / crop.shape[0])
    base = cv2.resize(crop, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
    mx, my = MAP_BOX[0] + (bw - base.shape[1]) // 2, MAP_BOX[1] + (bh - base.shape[0]) // 2

    def to_px(x, y):
        return np.stack([mx + (np.asarray(x) - lo[0]) / res * k, my + (hi[1] - np.asarray(y)) / res * k], -1).astype(np.int32)

    # 가상 카메라와 차선 인식 (실제 노드와 같은 함수·설정)
    K, size = intrinsics(load_yaml(os.path.join(REPO, 'perception/f1_perception/config/camera_info.yaml')))
    mount = mount_from_vehicle(load_yaml(os.path.join(REPO, 'bringup/f1_bringup/config/vehicle.yaml')))
    p = dict(PARAMS)
    p.update(load_yaml(os.path.join(REPO, 'perception/f1_perception/config/lane_detection.yaml'))['/**']['ros__parameters'])
    p['lane_width_m'] = meta['lane_width_m']
    homography = ground_homography(calib_pixels(mount, K), CALIB_GROUND)
    to_image = base_floor_to_pixel(mount, K)
    faces = obstacle_faces(meta)

    canvas_bg = np.full((H, W, 3), 245, np.uint8)
    canvas_bg[MAP_BOX[1]:MAP_BOX[1] + bh, MAP_BOX[0]:MAP_BOX[0] + bw] = 255
    canvas_bg[my:my + base.shape[0], mx:mx + base.shape[1]] = base
    cv2.putText(canvas_bg, f'F1TENTH simulation - {args.laps if args.laps else lap_at[end - 1]} laps on the demo-shaped track',
                (20, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (30, 30, 30), 3, cv2.LINE_AA)
    cv2.putText(canvas_bg, 'LiDAR section: gap follow   |   camera section: yellow tape (HSV) + pure pursuit',
                (20, 98), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (90, 90, 90), 2, cv2.LINE_AA)
    cv2.putText(canvas_bg, 'virtual camera (re-rendered from the logged pose)', (CAM_BOX[0], CAM_BOX[1] - 14),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (60, 60, 60), 1, cv2.LINE_AA)
    trail = canvas_bg.copy()          # 지나온 길은 여기에 쌓아 그린다

    writer = cv2.VideoWriter(args.mp4, cv2.VideoWriter_fourcc(*'avc1'), 20, (W, H))
    if not writer.isOpened():
        writer = cv2.VideoWriter(args.mp4, cv2.VideoWriter_fourcc(*'mp4v'), 20, (W, H))
    prev, last_found = STRAIGHT, None
    for i in range(end):
        if i:
            cv2.line(trail, tuple(to_px(xs[i - 1], ys[i - 1])), tuple(to_px(xs[i], ys[i])), MODE_BGR.get(mode[i], (150, 150, 150)), 3, cv2.LINE_AA)
        frame = trail.copy()

        c, sn = np.cos(yaws[i]), np.sin(yaws[i])
        body = [(BODY[0], BODY[2]), (BODY[1], BODY[2]), (BODY[1], -BODY[2]), (BODY[0], -BODY[2])]
        corners = to_px([xs[i] + a * c - b * sn for a, b in body], [ys[i] + a * sn + b * c for a, b in body])
        cv2.fillPoly(frame, [corners], (200, 60, 20), cv2.LINE_AA)
        nose = to_px(xs[i] + 0.7 * c, ys[i] + 0.7 * sn)
        cv2.line(frame, tuple(to_px(xs[i], ys[i])), tuple(nose), (200, 60, 20), 3, cv2.LINE_AA)

        img = render(floor, meta, (xs[i], ys[i], yaws[i]), mount, K, size, faces)
        if last_found is None or t[i] - last_found > p['lost_reset_s']:
            prev = STRAIGHT
        center = detect_center(img, homography, prev, p)
        if center is not None:
            prev, last_found = center, t[i]
            gx = np.linspace(p['view_min_m'], p['view_max_m'], 20)
            pts = np.column_stack([gx, center(gx), np.ones(20)]) @ to_image.T
            cv2.polylines(img, [np.int32(pts[:, :2] / pts[:, 2:])], False, (0, 0, 255), 8, cv2.LINE_AA)
        frame[CAM_BOX[1]:CAM_BOX[3], CAM_BOX[0]:CAM_BOX[2]] = cv2.resize(
            img, (CAM_BOX[2] - CAM_BOX[0], CAM_BOX[3] - CAM_BOX[1]), interpolation=cv2.INTER_AREA)

        lines = [(f'time  {t[i] - t[0]:5.1f} s', (30, 30, 30)), (f'lap   {min(lap_at[i] + 1, max(args.laps, 1)) if args.laps else lap_at[i] + 1}', (30, 30, 30)),
                 (f'speed {v[i]:4.1f} m/s', (30, 30, 30)),
                 ('section  ' + ('CAMERA (tape)' if cam_sec[i] else 'LiDAR (pipes)'), (30, 30, 30)),
                 ('driving  ' + {'gap': 'gap follow', 'lane': 'lane follow', 'stop': 'STOP', 'raceline': 'raceline'}.get(mode[i], '-'),
                  MODE_BGR.get(mode[i], (150, 150, 150)))]
        for j, (text, color) in enumerate(lines):
            cv2.putText(frame, text, (CAM_BOX[0], 600 + 52 * j), cv2.FONT_HERSHEY_SIMPLEX, 1.1, color, 2, cv2.LINE_AA)
        cv2.putText(frame, 'red line = lane center found by HSV', (CAM_BOX[0], 600 + 52 * 5 + 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 200), 1, cv2.LINE_AA)
        writer.write(frame)
    writer.release()
    print(f'{args.mp4}: {end}장, {end / 20:.1f} s, {lap_at[end - 1]}바퀴, 멈춤 {sum(1 for j in range(1, end) if mode[j] == "stop" and mode[j - 1] != "stop")}번')


if __name__ == '__main__':
    main()
