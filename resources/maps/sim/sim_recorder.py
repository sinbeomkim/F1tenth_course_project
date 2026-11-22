#!/usr/bin/env python3
"""시뮬 주행 기록기 (demo_track 전용). 20 Hz로 한 줄씩 csv에 쓴다.

    python3 sim_recorder.py <기록 csv> [초]        # 초를 비우면 Ctrl+C까지
    python3 analyze_run.py <기록 csv>              # 결과 요약

열: 시각, 위치(뒤축), 트랙 위 거리 s, 맵 카메라 구간인지, 중앙선에서 왼쪽(+) 거리 lat, 방향 오차, 주행 방식,
    중앙선(/perception/lane_center)과 영상이 마지막으로 온 뒤 시간, 앞 0.9 m 중앙선 y, 받은 영상 수,
    /drive 조향·속도, 시뮬 속도. 위치 → 중앙선 거리는 make_demo_track.py의 중앙선으로 계산한다.
sim_test.launch.py가 함께 띄운다.
"""
import csv
import os
import sys
import time

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry, Path
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import make_demo_track as track  # noqa: E402

COG_X = 0.17145     # 시뮬 odom은 무게중심. 뒤축(base_link)은 이만큼 뒤 (vehicle.yaml cog_x_m)


def main():
    out = sys.argv[1]
    duration = float(sys.argv[2]) if len(sys.argv) > 2 else float('inf')
    xy, tangent, _, length = track.centerline()
    camera = track.camera_mask(xy, length)

    rclpy.init()
    node = Node('sim_recorder')
    st = dict(odom=None, mode='', lane_t=None, lane_y=np.nan, img_t=None, img_n=0, steer=np.nan, speed=np.nan)

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def on_lane(msg):
        st['lane_t'] = now()
        if msg.poses:
            xs = [p.pose.position.x for p in msg.poses]
            st['lane_y'] = float(np.interp(0.9, xs, [p.pose.position.y for p in msg.poses]))

    def on_image(_):
        st['img_t'] = now()
        st['img_n'] += 1

    def on_drive(msg):
        st['steer'], st['speed'] = msg.drive.steering_angle, msg.drive.speed

    node.create_subscription(Odometry, '/ego_racecar/odom', lambda m: st.__setitem__('odom', m), 10)
    node.create_subscription(String, '/planning/drive_mode', lambda m: st.__setitem__('mode', m.data), 10)
    node.create_subscription(Path, '/perception/lane_center', on_lane, 10)
    node.create_subscription(Image, '/flir_camera/image_raw', on_image, qos_profile_sensor_data)
    node.create_subscription(AckermannDriveStamped, '/drive', on_drive, 10)

    f = open(out, 'w', newline='')
    w = csv.writer(f)
    w.writerow(['t', 'x', 'y', 'yaw', 's', 'camera_sec', 'lat', 'head_err_deg', 'mode', 'lane_age', 'lane_y09',
                'img_age', 'img_n', 'cmd_steer', 'cmd_speed', 'v'])
    t0 = now()

    def tick():
        o = st['odom']
        if o is None:
            return
        q = o.pose.pose.orientation
        yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x = o.pose.pose.position.x - COG_X * np.cos(yaw)
        y = o.pose.pose.position.y - COG_X * np.sin(yaw)
        i = int(np.argmin(np.hypot(xy[:, 0] - x, xy[:, 1] - y)))
        lat = float((np.array([x, y]) - xy[i]) @ [-tangent[i, 1], tangent[i, 0]])
        head = np.degrees((yaw - np.arctan2(tangent[i, 1], tangent[i, 0]) + np.pi) % (2 * np.pi) - np.pi)
        tn = now()

        def age(key):
            return round(tn - st[key], 3) if st[key] else ''
        w.writerow([round(tn - t0, 3), round(x, 3), round(y, 3), round(yaw, 3), round(i * track.DS, 2),
                    int(camera[i]), round(lat, 3), round(head, 1), st['mode'], age('lane_t'), round(st['lane_y'], 3),
                    age('img_t'), st['img_n'], round(st['steer'], 3), round(st['speed'], 2),
                    round(o.twist.twist.linear.x, 2)])
        f.flush()     # 갑자기 꺼져도 그때까지는 남는다

    node.create_timer(0.05, tick)
    print('기록 중 (Ctrl+C로 끝냄):', out, flush=True)
    end = time.time() + duration
    try:
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    f.close()
    print('기록 끝:', out, flush=True)


if __name__ == '__main__':
    main()
