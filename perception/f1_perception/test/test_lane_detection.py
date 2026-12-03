"""차선 인식을 가짜 카메라 영상으로 확인한다."""

import cv2
import numpy as np
import pytest

from f1_perception.lane_detection_node import (
    STRAIGHT, center_y, fit_center, ground_homography, ground_lines, tape_length, yellow_mask,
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
    """중앙선에서 양쪽으로 직각으로 차선 폭 절반 떨어진 두 테이프 (실제 트랙처럼 커브에서도 폭이 일정하다)."""
    xs = np.linspace(0.2, 2.6, 80)
    slope = center.deriv()(xs)
    shift = WIDTH / 2 / np.hypot(1.0, slope)
    return [np.poly1d(np.polyfit(xs - s * shift * slope, center(xs) + s * shift, 4)) for s in (1, -1)]


def detect(img, previous=STRAIGHT):
    return fit_center(ground_lines(yellow_mask(img, LOW, HIGH), H), previous, WIDTH, VIEW)


def test_straight_centered():
    center = detect(render(lane(np.poly1d([0.0]))))
    assert np.max(np.abs(center_y(center, XS))) < 0.03


def test_shifted_lane():
    center = detect(render(lane(np.poly1d([0.2]))))
    assert np.max(np.abs(center_y(center, XS) - 0.2)) < 0.03


@pytest.mark.parametrize('k', [0.15, 0.3, -0.3])
def test_curve_from_straight_prior(k):
    # 정면 기준(0)에서 바로 커브를 봐도 좌/우 선을 맞게 나눠야 한다
    curve = np.poly1d([k, 0.0, 0.0])
    center = detect(render(lane(curve)))
    assert np.max(np.abs(center_y(center, XS) - curve(XS))) < 0.05


def test_curve_outer_line_only():
    # 커브에서 바깥 선 하나만 보이면 차선 폭 절반만큼 안쪽이 중앙이다.
    # 점 하나하나를 나누던 첫 구현은 여기서 중앙선이 반대쪽으로 나왔다.
    curve = np.poly1d([0.3, 0.0, 0.0])
    xs = np.linspace(0.2, 2.2, 60)
    slope = curve.deriv()(xs)
    shift = WIDTH / 2 / np.hypot(1.0, slope)         # 실제 테이프처럼 중앙선에 직각으로 떨어진 바깥 선
    center = detect(render([np.poly1d(np.polyfit(xs + shift * slope, curve(xs) - shift, 4))]))
    seen = XS[XS <= center[:, 0].max()]             # 중앙선은 보인 테이프 범위까지만 나온다 (앞으로 늘이지 않는다)
    assert seen.max() >= 1.2
    assert np.max(np.abs(center_y(center, seen) - curve(seen))) < 0.05


def test_oblique_line_is_shifted_along_its_normal():
    # 커브에서 바깥(왼쪽) 테이프가 앞을 비스듬히 가로지를 때도 중앙선은 테이프에서 차선 폭의 절반만큼 떨어져야 한다
    x = np.linspace(0.6, 1.6, 200)
    center = fit_center([np.stack([x, 0.3 - 1.2 * (x - 0.6)], axis=1)], STRAIGHT, WIDTH, (0.5, 1.7))
    distance = (0.3 - 1.2 * (center[:, 0] - 0.6) - center[:, 1]) / np.hypot(1.0, 1.2)
    assert np.allclose(distance, WIDTH / 2, atol=0.01)


def test_jumped_previous_center_does_not_swap_sides():
    # 직전 중앙선이 오른쪽으로 튀었어도 오른쪽 테이프는 오른쪽 테이프다
    x = np.linspace(0.6, 1.6, 200)
    center = fit_center([np.stack([x, np.full_like(x, -WIDTH / 2)], axis=1)], STRAIGHT + [0.0, -1.1], WIDTH, (0.5, 1.7))
    assert np.max(np.abs(center_y(center, XS))) < 0.03


def tape(start, end, n=60):
    """바닥 위 곧은 테이프 조각: 폭 4 cm 띠의 점들 (실제 마스크처럼 폭 방향으로도 점이 있다)."""
    t = np.linspace(0.0, 1.0, n)[:, None]
    line = np.float64(start) + t * (np.float64(end) - np.float64(start))
    normal = np.float64([start[1] - end[1], end[0] - start[0]]) / np.hypot(end[0] - start[0], end[1] - start[1])
    return np.vstack([line + 0.02 * normal, line - 0.02 * normal])


def distance_to(points, segments):
    """점들에서 선분들까지 가장 가까운 거리."""
    best = np.full(len(points), np.inf)
    for a, b in segments:
        a, b = np.float64(a), np.float64(b)
        t = np.clip((points - a) @ (b - a) / ((b - a) @ (b - a)), 0.0, 1.0)
        best = np.minimum(best, np.hypot(*(points - (a + t[:, None] * (b - a))).T))
    return best


# 급한 왼쪽 커브의 바깥(오른쪽) 테이프: 앞으로 가다 x 1.3 m에서 왼쪽으로 직각으로 꺾여 차 앞을 가로지른다.
# 2026-12-03 CCW_10 bag: y = f(x) 곡선 하나로 맞추던 구현은 여기서 중앙선이 오른쪽으로 나와 차가 테이프를 넘었다.
CORNER = [((0.6, -WIDTH / 2), (1.3, -WIDTH / 2)), ((1.3, -WIDTH / 2), (1.3, 1.2))]


def test_corner_outer_tape_turns_center_left():
    center = fit_center([np.vstack([tape(*s) for s in CORNER])], STRAIGHT, WIDTH, (0.5, 2.0))
    assert np.allclose(distance_to(center, CORNER), WIDTH / 2, atol=0.05), '중앙선은 테이프에서 차선 폭 절반'
    assert center[-1, 1] > 0.6 and center[-1, 0] < 1.3, '중앙선이 차 앞에서 왼쪽으로 돌아야 한다'


def test_corner_piece_split_from_its_tape_stays_outer_line():
    # 꺾이는 곳에서 마스크가 끊겨 가로지르는 조각이 따로 잡히고 (가까운 끝이 차 정면), 직전 중앙선이 오른쪽으로
    # 튀어 있어도 (bag에서 실패 직전 상태) 그 조각은 바깥 선이 이어진 것이다
    straight, across = tape(*CORNER[0]), tape((1.3, -0.1), (1.3, 1.2))
    center = fit_center([straight, across], STRAIGHT + [0.0, -0.3], WIDTH, (0.5, 2.0))
    assert np.allclose(distance_to(center, CORNER), WIDTH / 2, atol=0.05)
    assert center[-1, 1] > 0.6


def test_scrap_near_bumper_does_not_cut_the_center_short():
    # bag CCW_9 20:40:28: 범퍼 바로 앞 작은 노란 조각의 중앙선이 차에 가장 가까워서, 긴 오른쪽 테이프의 중앙선이 버려졌다
    # (그 프레임의 값: 차선 폭 1.10 m, 조각 0.62~0.69 m, 긴 테이프 (0.74, -0.26) → (1.54, -0.56))
    scrap = tape((0.62, -0.18), (0.69, -0.18), n=40)
    center = fit_center([tape((0.74, -0.26), (1.54, -0.56)), scrap], STRAIGHT, 1.10, (0.6, 2.0))
    assert center[:, 0].max() > 1.3


def test_scrap_does_not_relabel_the_tape_next_to_it():
    # bag CCW_9 20:40:37.55: 범퍼 앞 3 cm 조각이 왼쪽으로 나뉘고 바로 옆 오른쪽 테이프가 그 조각에 '이어진 것'으로
    # 왼쪽이 되어, 중앙선이 차 뒤(x 0.2 m)로 가서 조향이 -0.96 rad로 튀었다
    scrap = tape((0.74, 0.18), (0.77, 0.21), n=40)
    center = fit_center([tape((0.83, -0.18), (0.73, -0.5)), scrap], STRAIGHT + [0.0, 0.05], 1.10, (0.6, 2.0))
    assert center[:, 0].min() > 0.6


def test_only_scraps_is_no_lane():
    # bag CCW_9 20:40:38.89: 5 cm 안팎 조각 둘만 보일 때 방향을 알 수 없다 (그 조각으로 만든 중앙선에 -0.57 rad로 꺾었다)
    scraps = [tape((0.84, -0.22), (0.88, -0.19), n=40), tape((0.68, -0.45), (0.70, -0.43), n=40)]
    assert fit_center(scraps, STRAIGHT, 1.10, (0.6, 2.0)) is None


def test_tape_length_separates_patches_from_the_lane():
    piece = lambda n: [np.stack([np.linspace(1.0, 1.0 + n, 40), np.zeros(40)], axis=1)]
    assert tape_length(piece(0.10), (0.5, 1.7)) < 0.15 < tape_length(piece(0.30), (0.5, 1.7))


def test_no_tape():
    assert detect(np.full((480, 640, 3), 120, np.uint8)) is None


def test_orange_box_is_not_yellow():
    img = np.full((480, 640, 3), 120, np.uint8)
    cv2.rectangle(img, (250, 300), (400, 420), (0, 110, 255), -1)   # 주황 (H 약 13)
    assert np.count_nonzero(yellow_mask(img, LOW, HIGH)) == 0
