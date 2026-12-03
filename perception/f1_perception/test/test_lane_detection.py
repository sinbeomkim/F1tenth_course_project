"""차선 인식을 가짜 카메라 영상으로 확인한다."""

import cv2
import numpy as np
import pytest

from f1_perception.lane_detection_node import (
    STRAIGHT, fit_center, ground_homography, ground_lines, tape_length, yellow_mask,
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
    xs = np.linspace(0.2, 2.2, 60)
    slope = curve.deriv()(xs)
    shift = WIDTH / 2 / np.hypot(1.0, slope)         # 실제 테이프처럼 중앙선에 직각으로 떨어진 바깥 선
    center = detect(render([np.poly1d(np.polyfit(xs + shift * slope, curve(xs) - shift, 4))]))
    assert np.max(np.abs(center(XS) - curve(XS))) < 0.05


def test_oblique_line_is_shifted_along_its_normal():
    # 커브에서 바깥(왼쪽) 테이프가 앞을 비스듬히 가로지를 때도 중앙선은 테이프에서 차선 폭의 절반만큼 떨어져야 한다
    x = np.linspace(0.6, 1.6, 200)
    center = fit_center([np.stack([x, 0.3 - 1.2 * (x - 0.6)], axis=1)], STRAIGHT, WIDTH, (0.5, 1.7))
    distance = (0.3 - 1.2 * (x - 0.6) - center(x)) / np.hypot(1.0, 1.2)
    assert np.allclose(distance, WIDTH / 2, atol=0.01)


def test_jumped_previous_center_does_not_swap_sides():
    # 직전 중앙선이 오른쪽으로 튀었어도 오른쪽 테이프는 오른쪽 테이프다
    x = np.linspace(0.6, 1.6, 200)
    center = fit_center([np.stack([x, np.full_like(x, -WIDTH / 2)], axis=1)], np.poly1d([-1.1]), WIDTH, (0.5, 1.7))
    assert np.max(np.abs(center(XS))) < 0.03


def test_tape_length_separates_patches_from_the_lane():
    piece = lambda n: [np.stack([np.linspace(1.0, 1.0 + n, 40), np.zeros(40)], axis=1)]
    assert tape_length(piece(0.10), (0.5, 1.7)) < 0.15 < tape_length(piece(0.30), (0.5, 1.7))


def test_no_tape():
    assert detect(np.full((480, 640, 3), 120, np.uint8)) is None


def test_orange_box_is_not_yellow():
    img = np.full((480, 640, 3), 120, np.uint8)
    cv2.rectangle(img, (250, 300), (400, 420), (0, 110, 255), -1)   # 주황 (H 약 13)
    assert np.count_nonzero(yellow_mask(img, LOW, HIGH)) == 0
