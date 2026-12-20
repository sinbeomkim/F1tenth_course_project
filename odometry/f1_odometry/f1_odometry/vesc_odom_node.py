"""VESC 바퀴 odom (좌우 조향 gain 분리).

f1tenth_system의 vesc_to_odom_node 대체. 그 노드는 이 차와 두 가지가 맞지 않음.
  1. 속도 부호: 전진해도 odom 속도가 음수 (docs/calibration.md 1.7)
  2. 조향 gain 하나: 이 차는 같은 서보 이동에 왼쪽이 오른쪽보다 약 20% 더 꺾여 원 주행 회전량이 좌우 약 10%씩 틀림
기존 노드는 TF를 끄고(vesc.yaml `publish_tf: false`) 이 노드가 odom 토픽과 TF odom → base_link 발행.

입력   /sensors/core                     vesc_msgs/VescStateStamped  state.speed = 모터 ERPM
       /sensors/servo_position_command   std_msgs/Float64            드라이버가 실제로 보낸 서보 값 (잘린 값)
출력   /odom_corrected                   nav_msgs/Odometry           뒤축(base_link) 기준
       TF odom → base_link

값은 vesc.yaml: `/**`의 speed_to_erpm_gain·offset, steering_angle_to_servo_offset, `vesc_odom:`의 좌우 gain, wheelbase.
car.launch.py가 함께 실행.
"""

import math

MIN_SPEED = 0.05   # [m/s] 이보다 느리면 0 (vesc_to_odom과 같은 값)


def speed_from_erpm(erpm, gain, offset=0.0):
    """모터 ERPM → 차 속도 [m/s], 전진 +. (명령 ERPM = gain × speed의 역)"""
    speed = (erpm - offset) / gain
    return 0.0 if abs(speed) < MIN_SPEED else speed


def steering_from_servo(servo, offset, gain_left, gain_right):
    """서보 값 → 조향각 [rad], 왼쪽 +. gain이 음수라 서보가 offset보다 작으면 왼쪽."""
    d = servo - offset
    return d / (gain_left if d < 0.0 else gain_right)


def integrate(x, y, yaw, speed, steering, wheelbase, dt):
    """자전거 모델로 dt만큼 진행 (방향은 구간 가운데 값)."""
    yaw_rate = speed * math.tan(steering) / wheelbase
    mid = yaw + 0.5 * yaw_rate * dt
    x += speed * math.cos(mid) * dt
    y += speed * math.sin(mid) * dt
    yaw = math.atan2(math.sin(yaw + yaw_rate * dt), math.cos(yaw + yaw_rate * dt))
    return x, y, yaw, yaw_rate


def main(args=None):
    import rclpy
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from std_msgs.msg import Float64
    from tf2_ros import TransformBroadcaster
    from vesc_msgs.msg import VescStateStamped

    class VescOdom(Node):
        def __init__(self):
            super().__init__('vesc_odom')
            p = {
                'speed_to_erpm_gain': 0.0, 'speed_to_erpm_offset': 0.0,
                'steering_angle_to_servo_offset': 0.5,
                'steering_gain_left': 0.0, 'steering_gain_right': 0.0, 'wheelbase': 0.324,
                'odom_frame': 'odom', 'base_frame': 'base_link', 'publish_tf': True,
                'odom_topic': '/odom_corrected',
            }
            for name, default in p.items():
                self.declare_parameter(name, default)
            g = lambda n: self.get_parameter(n).value
            self.erpm_gain, self.erpm_offset = g('speed_to_erpm_gain'), g('speed_to_erpm_offset')
            self.servo_offset = g('steering_angle_to_servo_offset')
            self.gain_left, self.gain_right = g('steering_gain_left'), g('steering_gain_right')
            self.wheelbase = g('wheelbase')
            self.odom_frame, self.base_frame = g('odom_frame'), g('base_frame')
            if 0.0 in (self.erpm_gain, self.gain_left, self.gain_right):
                raise SystemExit('vesc.yaml을 --params-file로 넘겨야 한다 (gain 값이 0)')
            self.x = self.y = self.yaw = 0.0
            self.servo = self.servo_offset   # 서보 명령 수신 전에는 직진
            self.last_stamp = None
            self.pub = self.create_publisher(Odometry, g('odom_topic'), 10)
            self.tf = TransformBroadcaster(self) if g('publish_tf') else None
            self.create_subscription(Float64, '/sensors/servo_position_command',
                                     lambda m: setattr(self, 'servo', m.data), 10)
            self.create_subscription(VescStateStamped, '/sensors/core', self.on_state, 10)
            self.get_logger().info(
                f'erpm gain {self.erpm_gain}, servo offset {self.servo_offset}, '
                f'gain 왼쪽 {self.gain_left} / 오른쪽 {self.gain_right}, 축거 {self.wheelbase} → {g("odom_topic")}')

        def on_state(self, msg):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            dt = 0.0 if self.last_stamp is None else max(0.0, stamp - self.last_stamp)
            self.last_stamp = stamp
            speed = speed_from_erpm(msg.state.speed, self.erpm_gain, self.erpm_offset)
            steering = steering_from_servo(self.servo, self.servo_offset, self.gain_left, self.gain_right)
            self.x, self.y, self.yaw, yaw_rate = integrate(
                self.x, self.y, self.yaw, speed, steering, self.wheelbase, dt)

            odom = Odometry()
            odom.header.stamp = msg.header.stamp
            odom.header.frame_id = self.odom_frame
            odom.child_frame_id = self.base_frame
            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            odom.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
            odom.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
            odom.pose.covariance[0] = 0.2    # vesc_to_odom과 같은 값
            odom.pose.covariance[7] = 0.2
            odom.pose.covariance[35] = 0.4
            odom.twist.twist.linear.x = speed
            odom.twist.twist.angular.z = yaw_rate
            self.pub.publish(odom)

            if self.tf is not None:
                t = TransformStamped()
                t.header.stamp = self.get_clock().now().to_msg()   # vesc_to_odom과 같이 현재 시각
                t.header.frame_id = self.odom_frame
                t.child_frame_id = self.base_frame
                t.transform.translation.x = self.x
                t.transform.translation.y = self.y
                t.transform.rotation = odom.pose.pose.orientation
                self.tf.sendTransform(t)

    rclpy.init(args=args)
    node = VescOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
