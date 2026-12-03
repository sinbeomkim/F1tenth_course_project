#!/usr/bin/env python3
"""
실차 bag에서 라이다 → 카메라 구간 전환을 통과마다 뽑아 본다 (판단 drive_selector).

    source ~/f1tenth_ws/install/setup.bash          # ackermann_msgs 등 메시지 타입
    python3 ~/F1tenth_course_project/planning/f1_planning/tools/transition_report.py ~/bags/lane_1204_*_A_1
    python3 .../transition_report.py <bag>... --plot ~/transition.png     # 통과마다 시간 그래프
    python3 .../transition_report.py <bag> --set wall_far_m=1.5           # 설정을 바꾸면 어땠을지

bag은 car.launch.py record:=<이름>으로 찍은 것 (60초마다 나뉜 폴더 하나 = bag 하나). 영상 토픽은 읽지 않는다.
시뮬 bag은 --odom /ego_racecar/odom.

하는 일
  1. 녹화된 /scan, /perception/lane_center로 판단 노드의 카메라 구간 판단을 다시 돌린다 (재생).
     규칙 코드는 이 파일과 같은 커밋의 drive_selector_node.py를 그대로 쓰고, 설정은 drive_selector.yaml (--set으로 덮어씀).
     enter_open_sides 1(한쪽 벽만 끝나도)과 2(양쪽 다)를 둘 다 돌려 넘겨받는 시각을 비교한다.
  2. 녹화된 /planning/drive_mode가 gap → lane(또는 stop)으로 바뀐 곳마다 앞 5초, 뒤 3초를 본다.
     - 차선이 처음 보인 시각, 옆 벽이 끝난 시각 (왼쪽/오른쪽), 넘겨받은 시각 (녹화, 재생 1, 재생 2)
     - 그 사이 /drive 조향 (넘겨받기 전 = gap follow가 낸 조향), 명령 속도와 실제 속도 (odom)
     - 중앙선: 차 앞 lookahead(0.9 m)에서 중앙선이 차 옆으로 얼마나 떨어졌는지 (y, + = 왼쪽)와 방향 차이
     - 넘겨받은 뒤 차선을 놓쳐 stop이 됐는지
시각은 모두 넘겨받은 순간(녹화 drive_mode가 lane이 된 때) = 0 기준 [s].
"""

import argparse
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))          # 같은 커밋의 f1_planning (설치본이 옛 코드여도)
from f1_planning.drive_selector_node import PARAMS, section_step, walls_beside  # noqa: E402

REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
SELECTOR_YAML = os.path.join(REPO, 'planning', 'f1_planning', 'config', 'drive_selector.yaml')
LANE_FOLLOW_YAML = os.path.join(REPO, 'control', 'f1_control', 'config', 'lane_follow.yaml')
BEFORE_S, AFTER_S = 5.0, 3.0


def ros_params(path):
    return yaml.safe_load(open(path))['/**']['ros__parameters']


def read_bag(path, topics):
    """bag 폴더 → {토픽: [(t [s], 메시지)]}. 없는 토픽은 빈 목록."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    meta_path = os.path.join(path, 'metadata.yaml')
    if not os.path.isfile(meta_path):
        sys.exit(f'{path}: bag 폴더가 아니다 (metadata.yaml 없음). ~/bags/lane_... 폴더를 준다')
    meta = yaml.safe_load(open(meta_path))['rosbag2_bagfile_information']
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id=meta['storage_identifier']),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in topics if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    classes = {t: get_message(types[t]) for t in wanted}
    out = {t: [] for t in topics}
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        out[topic].append((stamp * 1e-9, deserialize_message(data, classes[topic])))
    return out


def lane_geometry(path_msg, lookahead_m):
    """중앙선 Path(base_link) → (lookahead에서 y [m], 그 근처 방향 [deg]). 점이 모자라면 nan."""
    pts = np.array([[q.pose.position.x, q.pose.position.y] for q in path_msg.poses])
    if len(pts) < 2:
        return np.nan, np.nan
    y = float(np.interp(lookahead_m, pts[:, 0], pts[:, 1]))
    k = int(np.clip(np.searchsorted(pts[:, 0], lookahead_m), 1, len(pts) - 1))
    head = np.degrees(np.arctan2(pts[k, 1] - pts[k - 1, 1], pts[k, 0] - pts[k - 1, 0]))
    return y, float(head)


def replay(scans, lanes, p, enter_open_sides):
    """녹화 /scan, 중앙선 도착 시각으로 카메라 구간 판단을 다시 돌린다 → (시각, 왼쪽 벽, 오른쪽 벽, 차선 보임, 카메라 구간)."""
    lane_t = np.array([t for t, _ in lanes]) if lanes else np.array([])
    camera, since, rows = False, None, []
    for t, s in scans:
        k = np.searchsorted(lane_t, t, side='right')
        lane_seen = k > 0 and t - lane_t[k - 1] < p['lane_timeout_s']
        left, right = walls_beside(s.ranges, s.angle_min, s.angle_increment, p['wall_near_m'], p['wall_far_m'],
                                   p['wall_along_m'], p['wall_min_points'])
        camera, since = section_step(camera, since, left, right, lane_seen, t, p['switch_hold_s'], enter_open_sides)
        rows.append((t, left, right, lane_seen, camera))
    return np.array(rows, dtype=float).reshape(-1, 5)


def first_true(t, flag, lo, hi):
    """[lo, hi]에서 flag가 False → True가 된 마지막 시각 (hi 직전에 이어지던 True의 시작). 없으면 nan."""
    m = (t >= lo) & (t <= hi)
    tt, ff = t[m], flag[m].astype(bool)
    if not len(tt) or not ff[-1]:
        return np.nan
    off = np.flatnonzero(~ff)
    return tt[off[-1] + 1] if len(off) else tt[0]


def value_at(series, t):
    """[(시각, 값)]에서 t 직전 값. 없으면 nan."""
    if not series:
        return np.nan
    ts = np.array([a for a, _ in series])
    k = np.searchsorted(ts, t, side='right') - 1
    return series[k][1] if k >= 0 else np.nan


def window(series, lo, hi):
    return np.array([v for t, v in series if lo <= t <= hi], dtype=float)


def analyze(bag, args, p, lookahead_m):
    data = read_bag(bag, ['/scan', '/perception/lane_center', '/planning/drive_mode', '/drive', args.odom, '/joy'])
    scans, lanes, modes = data['/scan'], data['/perception/lane_center'], data['/planning/drive_mode']
    if not scans or not modes:
        print(f'{bag}: /scan 또는 /planning/drive_mode가 없다 (car.launch.py record:=로 찍었는지)')
        return [], None
    rep = {n: replay(scans, lanes, p, n) for n in (1, 2)}
    t_rep = rep[1][:, 0]
    steer = [(t, m.drive.steering_angle) for t, m in data['/drive']]
    speed_cmd = [(t, m.drive.speed) for t, m in data['/drive']]
    speed = [(t, abs(m.twist.twist.linear.x)) for t, m in data[args.odom]]
    lane_geo = [(t, lane_geometry(m, lookahead_m)) for t, m in lanes]
    lane_y = [(t, g[0]) for t, g in lane_geo]
    lane_head = [(t, g[1]) for t, g in lane_geo]
    rb = [(t, bool(len(m.buttons) > 5 and m.buttons[5])) for t, m in data['/joy']]
    mode_t = np.array([t for t, _ in modes])
    mode_v = np.array([m.data for _, m in modes])

    passes = []
    change = np.flatnonzero((mode_v[1:] != 'gap') & (mode_v[:-1] == 'gap')) + 1
    for i in change:
        t0 = mode_t[i]
        if passes and t0 - passes[-1]['t0'] < 3.0:       # 넘겨받자마자 다시 바뀐 것은 같은 통과
            continue
        lo, hi = t0 - BEFORE_S, t0 + AFTER_S
        left, right, seen = (rep[1][:, k] for k in (1, 2, 3))
        both = left.astype(bool) & right.astype(bool)
        lane_first = first_true(t_rep, seen, lo, t0)
        wall_first = first_true(t_rep, ~both, lo, t0 + 1.0)            # 한쪽이라도 끝난 시각
        wall_both = first_true(t_rep, ~(left.astype(bool) | right.astype(bool)), lo, t0 + 1.0)
        left_end = first_true(t_rep, ~left.astype(bool), lo, t0 + 1.0)
        right_end = first_true(t_rep, ~right.astype(bool), lo, t0 + 1.0)
        enter = {n: first_true(t_rep, rep[n][:, 4], lo, t0 + 1.0) for n in (1, 2)}
        after_modes = mode_v[(mode_t > t0) & (mode_t <= hi)]
        stop_t = mode_t[(mode_t > t0) & (mode_t <= hi) & (mode_v == 'stop')]
        pre = lane_first if np.isfinite(lane_first) else t0 - 1.0
        ys = window(lane_y, t0, t0 + 2.0)
        passes.append(dict(
            bag=os.path.basename(bag.rstrip('/')), t0=t0, t_in_bag=t0 - scans[0][0], to=mode_v[i],
            lane_first=lane_first - t0, wall_first=wall_first - t0, wall_both=wall_both - t0,
            left_end=left_end - t0, right_end=right_end - t0,
            enter1=enter[1] - t0, enter2=enter[2] - t0,
            v_lane_first=value_at(speed, pre), v0=value_at(speed, t0), cmd0=value_at(speed_cmd, t0),
            steer_pre=np.nanmax(np.abs(window(steer, pre, t0))) if len(window(steer, pre, t0)) else np.nan,
            steer_post=np.nanmax(np.abs(window(steer, t0, t0 + 2.0))) if len(window(steer, t0, t0 + 2.0)) else np.nan,
            y0=value_at(lane_y, t0 + 0.1), head0=value_at(lane_head, t0 + 0.1),
            y_max=np.nanmax(np.abs(ys)) if len(ys) else np.nan,
            stop=(stop_t[0] - t0) if len(stop_t) else np.nan, rb0=value_at(rb, t0),
            modes_after='→'.join(dict.fromkeys(after_modes)) if len(after_modes) else '',
        ))
    series = dict(rep=rep, steer=steer, speed_cmd=speed_cmd, speed=speed, lane_y=lane_y, modes=modes)
    return passes, series


def fmt(v, spec='+.2f'):
    return '   -  ' if v is None or (isinstance(v, float) and not np.isfinite(v)) else format(v, spec)


def print_report(passes, p):
    print(f"설정: enter_open_sides {p['enter_open_sides']}, switch_hold_s {p['switch_hold_s']}, "
          f"wall_far_m {p['wall_far_m']}, lane_ahead_speed_mps {p['lane_ahead_speed_mps']}, "
          f"entry_settle_s {p['entry_settle_s']}")
    print('시각은 녹화에서 넘겨받은 순간 = 0 [s]. 재생1/재생2 = 한쪽 벽/양쪽 벽 규칙으로 다시 돌렸을 때 들어가는 시각.')
    print('y = 차 앞 lookahead에서 중앙선이 차 옆으로 떨어진 거리 (+ 왼쪽), 방향 = 중앙선과 차 방향 차이.\n')
    head = (f"{'bag':<28}{'bag 안 [s]':>10}{'→':>5}{'차선보임':>8}{'벽끝L':>7}{'벽끝R':>7}{'재생1':>7}{'재생2':>7}"
            f"{'속도(보임)':>10}{'속도(0)':>8}{'명령':>6}{'조향 전':>8}{'조향 후':>8}{'y(0)':>7}{'방향(0)':>8}"
            f"{'|y|최대':>8}{'stop':>7}  뒤 모드")
    print(head)
    for q in passes:
        print(f"{q['bag'][-28:]:<28}{q['t_in_bag']:>10.1f}{q['to']:>5}{fmt(q['lane_first']):>8}{fmt(q['left_end']):>7}"
              f"{fmt(q['right_end']):>7}{fmt(q['enter1']):>7}{fmt(q['enter2']):>7}"
              f"{fmt(q['v_lane_first'], '.2f'):>10}{fmt(q['v0'], '.2f'):>8}{fmt(q['cmd0'], '.2f'):>6}"
              f"{fmt(q['steer_pre'], '.2f'):>8}{fmt(q['steer_post'], '.2f'):>8}{fmt(q['y0']):>7}"
              f"{fmt(q['head0'], '+.0f'):>8}{fmt(q['y_max'], '.2f'):>8}{fmt(q['stop']):>7}  {q['modes_after']}")
    if not passes:
        print('(gap에서 다른 모드로 바뀐 곳이 없다: 카메라 구간까지 안 갔거나 RB를 안 눌렀다)')
        return
    a = {k: np.array([q[k] for q in passes], dtype=float) for k in ('enter1', 'enter2', 'v0', 'steer_pre', 'y_max')}
    gain = a['enter2'] - a['enter1']
    print(f"\n{len(passes)}번 통과: 넘겨받을 때 실제 속도 평균 {np.nanmean(a['v0']):.2f} m/s, "
          f"넘겨받기 전 gap 조향 최대 평균 {np.nanmean(a['steer_pre']):.2f} rad, "
          f"넘겨받은 뒤 2초 |y| 최대 평균 {np.nanmean(a['y_max']):.2f} m")
    if np.isfinite(gain).any():
        print(f"한쪽 벽 규칙(재생1)이 양쪽 벽 규칙(재생2)보다 평균 {np.nanmean(gain):.2f} s 먼저 넘겨받는다 "
              f"(0이면 이 코스에서 두 벽이 같이 끝난다)")


def plot(passes, all_series, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    n = len(passes)
    fig, axes = plt.subplots(4, n, figsize=(4.2 * n, 9), squeeze=False, sharex=True)
    for j, q in enumerate(passes):
        s, t0 = all_series[q['bag']], q['t0']
        rep = s['rep'][1]
        tt = rep[:, 0] - t0
        ax = axes[0, j]
        ax.step(tt, rep[:, 1] + 2.2, where='post', label='wall L')
        ax.step(tt, rep[:, 2] + 1.1, where='post', label='wall R')
        ax.step(tt, rep[:, 3], where='post', label='lane seen')
        mt = np.array([t for t, _ in s['modes']]) - t0
        mv = [{'gap': 0, 'lane': 1, 'stop': 0.5}.get(m.data, 0) for _, m in s['modes']]
        ax.step(mt, np.array(mv) - 1.3, where='post', color='k', label='mode (gap 0 / lane 1)')
        ax.set_title(f"{q['bag'][-24:]} @ {q['t_in_bag']:.1f} s", fontsize=8)
        ax.set_yticks([])
        axes[1, j].plot([t - t0 for t, _ in s['speed']], [v for _, v in s['speed']], label='actual')
        axes[1, j].plot([t - t0 for t, _ in s['speed_cmd']], [v for _, v in s['speed_cmd']], '--', label='cmd')
        axes[2, j].plot([t - t0 for t, _ in s['steer']], [v for _, v in s['steer']])
        axes[3, j].plot([t - t0 for t, _ in s['lane_y']], [v for _, v in s['lane_y']], '.', ms=3)
        for ax in axes[:, j]:
            ax.axvline(0, color='r', lw=0.8)
            ax.grid(alpha=0.3)
        axes[3, j].set_xlim(-BEFORE_S, AFTER_S)
    axes[0, 0].legend(fontsize=7, loc='upper left')
    axes[1, 0].legend(fontsize=7)
    for ax, lab in zip(axes[:, 0], ('selector', 'speed [m/s]', 'steer [rad]', 'lane y @lookahead [m]')):
        ax.set_ylabel(lab)
    for ax in axes[-1]:
        ax.set_xlabel('t - handover [s]')
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print(f'그래프: {out}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bags', nargs='+', help='bag 폴더 (metadata.yaml이 있는 곳)')
    ap.add_argument('--odom', default='/odom_corrected', help='실제 속도 토픽 (시뮬 /ego_racecar/odom)')
    ap.add_argument('--set', nargs='*', default=[], metavar='이름=값', help='drive_selector 설정 덮어쓰기')
    ap.add_argument('--plot', help='통과마다 시간 그래프 png')
    args = ap.parse_args()

    p = dict(PARAMS)
    p.update(ros_params(SELECTOR_YAML))
    for kv in args.set:
        k, v = kv.split('=', 1)
        if k not in PARAMS:
            sys.exit(f'모르는 설정: {k} (가능: {", ".join(PARAMS)})')
        p[k] = type(PARAMS[k])(float(v)) if isinstance(PARAMS[k], (int, float)) else v
    lookahead_m = ros_params(LANE_FOLLOW_YAML)['lookahead_m']

    passes, series = [], {}
    for bag in sorted(args.bags):
        got, s = analyze(bag, args, p, lookahead_m)
        passes += got
        if s is not None:
            series[os.path.basename(bag.rstrip('/'))] = s
    print_report(passes, p)
    if args.plot and passes:
        plot(passes, series, args.plot)


if __name__ == '__main__':
    main()
