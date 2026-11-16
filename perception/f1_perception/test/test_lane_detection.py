"""차선 인식을 가짜 카메라 영상으로 확인한다."""

import cv2
import numpy as np
import pytest

from f1_perception.lane_detection_node import (
    STRAIGHT, fit_center, ground_homography, ground_lines, yellow_mask,
)

# 가짜 카메라: 바닥 0.5~1.5 m 사다리꼴이 화면 아래쪽에 보이는 640x480 화면.
PIXELS = [200, 400, 440, 400, 360, 250, 280, 250]
GROUND = [0.5, 0.25, 0.5, -0.25, 1.5, -0.25, 1.5, 0.25]
H = ground_homography(PIXELS, GROUND)
WIDTH, VIEW = 0.90, (0.35, 1.60)
LOW, HIGH = (18, 80, 80), (40, 255, 255)
XS = np.linspace(0.5, 1.5, 11)


def render(lines):
    """바닥 좌표의 선들(y = f(x))을 회색 바닥 위 노란 선으로 그린다."""
    img = np.full((480, 640, 3), 120, np.uint8)
    xs = np.linspace(0.3, 2.5, 80)
    for f in lines:
        ground = np.stack([xs, f(xs)], 1).astype(np.float32)[None]
        px = cv2.perspectiveTransform(ground, np.linalg.inv(H))[0]
        cv2.polylines(img, [np.int32(px)], False, (0, 210, 230), 8)
    return img


def lane(center):
    return [center + WIDTH / 2, center - WIDTH / 2]


def detect(img, previous=STRAIGHT):
    return fit_center(ground_lines(yellow_mask(img, LOW, HIGH), H), previous, WIDTH, VIEW)


def test_straight_centered():
    center = detect(render(lane(STRAIGHT)))
    assert np.max(np.abs(center(XS))) < 0.03


def test_shifted_lane():
    center = detect(render(lane(np.poly1d([0.2]))))
    assert np.max(np.abs(center(XS) - 0.2)) < 0.03


@pytest.mark.parametrize('k', [0.15, 0.3, -0.3])
def test_curve_from_straight_prior(k):
    # 정면 기준(0)에서 바로 커브를 봐도 좌/우 선을 맞게 나눠야 한다
    curve = np.poly1d([k, 0.0, 0.0])
    center = detect(render(lane(curve)))
    assert np.max(np.abs(center(XS) - curve(XS))) < 0.05


def test_curve_outer_line_only():
    # 커브에서 바깥 선 하나만 보이면 차선 폭 절반만큼 안쪽이 중앙이다.
    # 점 하나하나를 나누던 첫 구현은 여기서 중앙선이 반대쪽으로 나왔다.
    curve = np.poly1d([0.3, 0.0, 0.0])
    center = detect(render([curve - WIDTH / 2]))
    assert np.max(np.abs(center(XS) - curve(XS))) < 0.05


def test_no_tape():
    assert detect(np.full((480, 640, 3), 120, np.uint8)) is None


def test_orange_box_is_not_yellow():
    img = np.full((480, 640, 3), 120, np.uint8)
    cv2.rectangle(img, (250, 300), (400, 420), (0, 110, 255), -1)   # 주황 (H 약 13)
    assert np.count_nonzero(yellow_mask(img, LOW, HIGH)) == 0
