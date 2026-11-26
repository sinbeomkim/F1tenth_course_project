"""vesc_odom_node의 계산을 확인한다 (ROS 없이)."""

import math

import pytest

from f1_localization.vesc_odom_node import integrate, speed_from_erpm, steering_from_servo

# 11-26 vesc.yaml 값
ERPM_GAIN = -5583.0
OFFSET = 0.53285
LEFT, RIGHT = -0.72, -0.88
L = 0.324


def test_forward_is_positive():
    # 앞으로 1 m/s 명령 → 드라이버는 ERPM = gain × 1 = −5583을 보낸다 → 속도 +1
    assert speed_from_erpm(ERPM_GAIN * 1.0, ERPM_GAIN) == pytest.approx(1.0)
    assert speed_from_erpm(-ERPM_GAIN * 0.5, ERPM_GAIN) == pytest.approx(-0.5)


def test_slow_is_zero():
    assert speed_from_erpm(ERPM_GAIN * 0.03, ERPM_GAIN) == 0.0


def test_steering_uses_side_gain():
    # 서보가 offset보다 작으면 왼쪽(+), 왼쪽 gain으로 나눈다
    assert steering_from_servo(OFFSET - 0.144, OFFSET, LEFT, RIGHT) == pytest.approx(0.2)
    assert steering_from_servo(OFFSET + 0.176, OFFSET, LEFT, RIGHT) == pytest.approx(-0.2)
    assert steering_from_servo(OFFSET, OFFSET, LEFT, RIGHT) == 0.0


def test_straight():
    x, y, yaw, rate = integrate(0.0, 0.0, 0.0, 1.0, 0.0, L, 2.0)
    assert (x, y, yaw, rate) == pytest.approx((2.0, 0.0, 0.0, 0.0))


@pytest.mark.parametrize('steering', [0.2, -0.2])
def test_full_circle_is_360(steering):
    # 반지름 L / tan(δ)인 원 둘레만큼 가면 360° 돌아 제자리
    radius = L / math.tan(abs(steering))
    steps, speed = 2000, 1.0
    dt = 2 * math.pi * radius / speed / steps
    x = y = yaw = 0.0
    total = 0.0
    for _ in range(steps):
        x, y, yaw, rate = integrate(x, y, yaw, speed, steering, L, dt)
        total += rate * dt
    assert math.degrees(total) == pytest.approx(math.copysign(360.0, steering), abs=0.01)
    assert math.hypot(x, y) < 0.01
