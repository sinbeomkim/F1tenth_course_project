"""One-hidden-layer ReLU network for tape color, with a cached HSV lookup."""
import cv2
import numpy as np


def features(hsv):
    return hsv.astype(np.float32) / np.float32([10, 24, 24])


def train_network(x, y, low, high, rng):
    # Start the six neurons at the calibrated channel boundaries. Gradient
    # descent then adjusts both color mixing and the decision surface.
    scale = np.float32([10, 24, 24])
    w = np.concatenate((-np.eye(3), np.eye(3)), axis=1).astype(np.float32)
    b = np.concatenate(((np.float32(low)-0.5)/scale, -(np.float32(high)+0.5)/scale))
    v = np.full(6, -12, np.float32)
    c = np.float32(0.35)
    for _ in range(12):
        for ids in np.array_split(rng.permutation(len(y)), max(1, len(y)//256)):
            inputs = x[ids]
            hidden = np.maximum(inputs @ w + b, 0)
            logits = hidden @ v + c
            prob = 1 / (1 + np.exp(-np.clip(logits, -32, 32)))
            error = (prob - y[ids]) / len(ids)
            gradient = error[:, None] * v * (hidden > 0)
            w -= 0.00002 * (inputs.T @ gradient)
            b -= 0.0002 * gradient.sum(axis=0)
            v -= 0.001 * (hidden.T @ error)
            c -= 0.001 * error.sum()
    return dict(w=w, b=b, v=v, c=c)


class TapeModel:
    def __init__(self, path):
        with np.load(path, allow_pickle=False) as data:
            w, b, v, c = (data[k] for k in ('w', 'b', 'v', 'c'))
        self.table = np.empty((180, 128, 128), np.uint8)
        s, value = np.indices((128, 128), dtype=np.float32) * 2 + 0.5
        for h in range(180):
            colors = np.stack((np.full_like(s, h), s, value), axis=-1)
            hidden = np.maximum(features(colors) @ w + b, 0)
            self.table[h] = ((np.einsum('ijk,k->ij', hidden, v) + c > 0) * 255).astype(np.uint8)

    def mask(self, image):
        h, s, v = cv2.split(cv2.cvtColor(image, cv2.COLOR_BGR2HSV))
        return self.table[h, s >> 1, v >> 1]
