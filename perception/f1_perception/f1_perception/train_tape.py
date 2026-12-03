"""Train a color MLP using bag images and calibrated HSV pseudo-labels."""
import argparse
from contextlib import closing
from pathlib import Path
import sqlite3

import cv2
from cv_bridge import CvBridge
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image
import yaml

from f1_perception.lane_detection_node import yellow_mask
from f1_perception.tape_model import features, TapeModel, train_network


def frames(bag, limit):
    bridge = CvBridge()
    entries = []
    for db in bag.glob('*.db3'):
        with closing(sqlite3.connect(db.resolve().as_uri() + '?mode=ro', uri=True)) as conn:
            sql = """SELECT m.timestamp, m.id FROM messages m JOIN topics t
                     ON m.topic_id=t.id WHERE t.name='/flir_camera/image_raw'"""
            entries.extend((stamp, db, idx) for stamp, idx in conn.execute(sql))
    if not entries:
        raise ValueError(f'No FLIR images in {bag}')
    entries.sort()
    for pos in np.linspace(0, len(entries)-1, min(limit, len(entries)), dtype=int):
        _, db, idx = entries[pos]
        with closing(sqlite3.connect(db.resolve().as_uri() + '?mode=ro', uri=True)) as conn:
            data, = conn.execute('SELECT data FROM messages WHERE id=?', (idx,)).fetchone()
        msg = deserialize_message(data, Image)
        yield bridge.imgmsg_to_cv2(msg, 'bgr8')[::4, ::4].copy()


def reviewed_pairs(directory):
    reviewed = sorted(directory.glob('*_mask.png'))
    if not reviewed:
        raise ValueError(f'No reviewed *_mask.png files in {directory}')
    for path in reviewed:
        img = cv2.imread(str(path.with_name(path.name.replace('_mask.png', '_image.png'))))
        mask = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
        if img is None or mask is None or mask.shape != img.shape[:2]:
            raise ValueError(f'Image and mask dimensions must match: {path}')
        yield img, mask


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--train', type=Path, nargs='*', default=[])
    val = parser.add_mutually_exclusive_group(required=True)
    val.add_argument('--validation', type=Path)
    val.add_argument('--validation-labels', type=Path)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--frames', type=int, default=120, help='maximum images per bag')
    parser.add_argument('--labels', type=Path, help='Directory of reviewed image/mask PNG pairs')
    args = parser.parse_args()
    if bool(args.train) == bool(args.labels):
        parser.error('Select either --train bags or --labels reviewed pairs')
    if args.frames < 1 or (args.validation and args.validation.resolve() in {p.resolve() for p in args.train}):
        parser.error('Use separate training and validation bags and a positive frame count')
    if args.labels and args.validation_labels:
        train_runs = {p.name.rsplit('_', 2)[0] for p in args.labels.glob('*_mask.png')}
        val_runs = {p.name.rsplit('_', 2)[0] for p in args.validation_labels.glob('*_mask.png')}
        if train_runs & val_runs:
            parser.error('Keep entire recording runs separate for training and validation')
    cfg = yaml.safe_load(args.config.read_text())['/**']['ros__parameters']
    rng = np.random.default_rng(42)
    cv2.setRNGSeed(42)
    cv2.setNumThreads(2)
    samples, targets = [], []
    def add_image(img, mask):
        colors = cv2.cvtColor(img, cv2.COLOR_BGR2HSV).reshape(-1, 3)
        foreground = mask.ravel() > 0
        hard = (colors[:, 0] >= 14) & (colors[:, 0] <= 40)
        for pool, target, size in ((foreground, 1., 256), (~foreground & hard, -1., 768),
                                   (~foreground & ~hard, -1., 256)):
            ids = np.flatnonzero(pool)
            chosen = rng.choice(ids, min(size, len(ids)), replace=False)
            samples.append(features(colors[chosen]))
            targets.extend([target] * len(chosen))

    if args.labels:
        for img, mask in reviewed_pairs(args.labels):
            add_image(img, mask)
    else:
        for bag in args.train:
            for img in frames(bag, args.frames):
                add_image(img, yellow_mask(img, cfg['hsv_low'], cfg['hsv_high']))
    if len(set(targets)) != 2:
        raise ValueError('Training bags must contain both tape and background')
    positive = np.flatnonzero(np.array(targets) > 0)
    negative = np.flatnonzero(np.array(targets) < 0)
    size = min(len(positive), len(negative))
    order = rng.permutation(np.concatenate([rng.choice(group, size, replace=False)
                                            for group in (positive, negative)]))
    weights = train_network(np.concatenate(samples)[order], (np.float32(targets)[order] > 0),
                            cfg['hsv_low'], cfg['hsv_high'], rng)
    np.savez(args.output, **weights)
    net = TapeModel(args.output)
    tp = fp = fn = count = 0
    validation = (reviewed_pairs(args.validation_labels) if args.validation_labels else
                  ((img, yellow_mask(img, cfg['hsv_low'], cfg['hsv_high']))
                   for img in frames(args.validation, args.frames)))
    label_type = 'reviewed' if args.validation_labels else 'pseudo_label'
    for img, mask in validation:
        truth = mask > 0
        pred = net.mask(img) > 0
        tp += np.count_nonzero(pred & truth)
        fp += np.count_nonzero(pred & ~truth)
        fn += np.count_nonzero(~pred & truth)
        count += 1
    print(f'training_pixels={len(order)} validation_frames={count} TP={tp} FP={fp} FN={fn} '
          f'{label_type}_IoU={tp/max(1,tp+fp+fn):.4f}')


if __name__ == '__main__':
    main()
