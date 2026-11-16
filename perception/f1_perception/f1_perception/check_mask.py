#!/usr/bin/env python3
"""
노란 테이프 HSV 범위 확인 도구. 사진 파일로 돌린다.

    ros2 run f1_perception check_mask 사진.jpg [사진2.jpg ...]
    ros2 run f1_perception check_mask 사진.jpg --config perception/f1_perception/config/lane_detection.yaml

사진마다 <이름>_mask.png를 쓴다. 왼쪽은 원본, 오른쪽은 노랑으로 잡힌 픽셀을 자홍색으로
칠한 것이다. 테이프만 칠해지고 바닥 반사나 주황 박스가 안 칠해질 때까지 yaml의
hsv_low/hsv_high를 고친다. 휴대폰 사진은 차 카메라와 색감이 달라 시작값을 잡는 데만 쓴다.
"""

import argparse
import os
import sys

import cv2
import numpy as np
import yaml

from f1_perception.lane_detection_node import PARAMS, yellow_mask

PREVIEW_WIDTH_PX = 960


def main(argv=None):
    parser = argparse.ArgumentParser(description='노란 테이프 HSV 마스크 확인')
    parser.add_argument('images', nargs='+')
    parser.add_argument('--config', help='hsv_low/hsv_high를 읽을 lane_detection.yaml (기본: 코드 기본값)')
    args = parser.parse_args(argv)

    params = dict(PARAMS)
    if args.config:
        with open(args.config) as f:
            params.update(yaml.safe_load(f)['/**']['ros__parameters'])
    low, high = params['hsv_low'], params['hsv_high']
    print(f'HSV low={low} high={high}')

    failed = 0
    for path in args.images:
        img = cv2.imread(path)
        if img is None:
            print(f'못 읽음: {path}', file=sys.stderr)
            failed += 1
            continue
        if img.shape[1] > PREVIEW_WIDTH_PX:
            img = cv2.resize(img, (PREVIEW_WIDTH_PX, img.shape[0] * PREVIEW_WIDTH_PX // img.shape[1]))
        mask = yellow_mask(img, low, high)
        overlay = img.copy()
        overlay[mask > 0] = (255, 0, 255)
        out = os.path.splitext(path)[0] + '_mask.png'
        cv2.imwrite(out, np.hstack([img, overlay]))
        print(f'{out}  노란 픽셀 {100.0 * np.count_nonzero(mask) / mask.size:.1f}%')
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
