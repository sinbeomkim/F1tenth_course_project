"""Export editable PNG image/mask pairs from one recorded run."""
import argparse
from pathlib import Path

import cv2
import yaml

from f1_perception.lane_detection_node import yellow_mask
from f1_perception.train_tape import frames


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--frames', type=int, default=30)
    parser.add_argument('--config', type=Path, required=True)
    args = parser.parse_args()
    if args.frames < 1:
        parser.error('Frame count must be positive')
    cfg = yaml.safe_load(args.config.read_text())['/**']['ros__parameters']
    args.output.mkdir(parents=True, exist_ok=False)
    for i, img in enumerate(frames(args.bag, args.frames)):
        mask = yellow_mask(img, cfg['hsv_low'], cfg['hsv_high'])
        stem = f'{args.bag.name}_{i:04d}'
        for suffix, pixels in [('image', img), ('mask', mask)]:
            path = args.output / f'{stem}_{suffix}.png'
            if not cv2.imwrite(str(path), pixels):
                raise OSError(f'Failed to save {path}')


if __name__ == '__main__':
    main()
