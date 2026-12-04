import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import LaserScan
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener


class TFListener2(Node):
    def __init__(self):
        super().__init__('tf_listener_2')

        # 변환할 목표 좌표계
        self.target_frame = 'hello_odom'

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        # 다른 컴퓨터가 보내는 LiDAR 데이터 수신
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        # 좌표는 1초마다 출력
        self.last_output = float('-inf')

        self.get_logger().info(
            '/scan과 TF 수신 대기 중'
        )

    def scan_callback(self, scan: LaserScan):
        if time.monotonic() - self.last_output < 1.0:
            return

        # 센서 좌표계는 수신한 메시지에서 확인
        source_frame = scan.header.frame_id

        if not source_frame:
            self.get_logger().warn(
                '수신한 데이터에 frame_id가 없습니다.',
                throttle_duration_sec=2.0
            )
            return

        try:
            # 센서 좌표계 → hello_odom
            # Time()은 사용 가능한 최신 TF를 의미
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                Time()
            )

        except TransformException as e:
            self.get_logger().warn(
                f'TF 변환 대기 중: {e}',
                throttle_duration_sec=2.0
            )
            return

        coordinates = []

        for i, distance in enumerate(scan.ranges):
            # 무한대, NaN, 측정 범위 밖의 값 제외
            if not math.isfinite(distance):
                continue

            if not scan.range_min <= distance <= scan.range_max:
                continue

            # 각 측정값의 각도 계산 (라디안)
            theta = scan.angle_min + i * scan.angle_increment

            # 거리와 각도 → 센서 기준 x, y 좌표
            point = PointStamped()
            point.header = scan.header

            point.point.x = distance * math.cos(theta)
            point.point.y = distance * math.sin(theta)
            point.point.z = 0.0

            # hello_odom 기준 좌표로 변환
            transformed = do_transform_point(
                point, transform
            )

            p = transformed.point

            coordinates.append(
                f'[{i:04d}] '
                f'x={p.x:.3f}, '
                f'y={p.y:.3f}, '
                f'z={p.z:.3f}'
            )

        self.last_output = time.monotonic()

        self.get_logger().info(
            f'기준: {self.target_frame} | '
            f'유효한 점: {len(coordinates)}개 | 단위: m\n'
            + (
                '\n'.join(coordinates)
                if coordinates
                else '유효한 측정값이 없습니다.'
            )
        )


def main(args=None):
    rclpy.init(args=args)
    node = TFListener2()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
