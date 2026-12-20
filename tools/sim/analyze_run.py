#!/usr/bin/env python3
"""sim_recorder.py 기록 요약: 카메라 구간에서 중앙선과의 거리, 차선이 끊긴 시간, 멈춤(stop), 통과마다 넘겨받은 상태.

    python3 analyze_run.py <기록 csv>

테이프는 중앙선에서 ±0.85 m(트랙 폭 1.6 m 가정)다. 차폭 절반 0.155 m를 빼면 ±0.7 m부터 테이프를 밟는다.
"""
import csv
import sys

import numpy as np

DT = 0.05   # 기록 주기 [s]


def main():
    rows = list(csv.DictReader(open(sys.argv[1])))
    if not rows:
        sys.exit('기록이 비어 있다 (시뮬 위치 /ego_racecar/odom을 한 번도 못 받았다)')

    def col(key):
        return np.array([float(r[key]) if r[key] not in ('', 'nan') else np.nan for r in rows])
    t, lat, head, cam, v = col('t'), col('lat'), col('head_err_deg'), col('camera_sec'), col('v')
    lane_age, img_age, img_n = col('lane_age'), col('img_age'), col('img_n')
    mode = np.array([r['mode'] for r in rows])
    lane = mode == 'lane'
    stops = int(np.sum((mode[1:] == 'stop') & (mode[:-1] != 'stop')))

    print(f'기록 {t[-1]:.0f} s, 평균 속도 {np.nanmean(v):.2f} m/s, 영상 {int(img_n[-1])}장 (약 {img_n[-1] / max(t[-1], 1e-9):.1f} Hz)')
    if (cam == 1).any():
        print(f'맵 카메라 구간 안: 중앙선과 거리 평균 {np.nanmean(np.abs(lat[cam == 1])):.2f} m, '
              f'최대 {np.nanmax(np.abs(lat[cam == 1])):.2f} m (±0.7 m부터 테이프를 밟는다)')
    if lane.any():
        print(f'lane 모드: 중앙선이 끊긴 최대 {np.nanmax(lane_age[lane]):.2f} s (0.5 s 넘으면 멈춤), '
              f'영상이 끊긴 최대 {np.nanmax(img_age[lane]):.2f} s')
    print(f'stop으로 바뀐 횟수 {stops}')
    for k, e in enumerate(np.flatnonzero(np.diff(cam) == 1) + 1):
        seg = np.arange(e, min(len(t), e + int(6 / DT)))
        hand = seg[lane[seg]]
        inside = seg[cam[seg] == 1]
        stopped = seg[mode[seg] == 'stop']
        print(f' 통과 {k + 1} ({t[e]:.0f} s): 맵 구간 진입 {lat[e]:+.2f} m {head[e]:+.0f}° | lane 넘겨받음 '
              + (f'{(hand[0] - e) * DT:.2f} s 뒤 {lat[hand[0]]:+.2f} m {head[hand[0]]:+.0f}°' if len(hand) else '없음')
              + f' | 구간 안 최대 거리 {np.nanmax(np.abs(lat[inside])):.2f} m'
              + (f' | 멈춤 {t[stopped[0]]:.1f} s (그때 {lat[stopped[0]]:+.2f} m {head[stopped[0]]:+.0f}°, '
                 f'중앙선 {lane_age[stopped[0]]:.2f} s 전, 영상 {img_age[stopped[0]]:.2f} s 전)' if len(stopped) else ''))


if __name__ == '__main__':
    main()
