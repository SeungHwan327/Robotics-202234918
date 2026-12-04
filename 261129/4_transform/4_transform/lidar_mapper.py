import math

import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_geometry_msgs import do_transform_point
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros


class LidarMapper(Node):
    def __init__(self):
        super().__init__('lidar_mapper')

        # 좌표 변환과 마커 표시에 동일한 기준 사용
        self.target_frame = 'hello_odom'

        self.sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            qos_profile_sensor_data
        )

        self.marker_pub = self.create_publisher(
            MarkerArray,
            '/lidar_points',
            10
        )

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer, self
        )

        self.points = []

    def scan_callback(self, msg: LaserScan):
        source_frame = msg.header.frame_id

        if not source_frame:
            self.get_logger().warn(
                '수신한 데이터에 frame_id가 없습니다.',
                throttle_duration_sec=2.0
            )
            return

        try:
            # 센서 좌표계 → hello_odom
            # 스캔당 한 번 최신 TF 조회
            transform = self.tf_buffer.lookup_transform(
                self.target_frame,
                source_frame,
                Time()
            )

        except tf2_ros.TransformException as e:
            self.get_logger().warn(
                f'TF 변환 대기 중: {e}',
                throttle_duration_sec=2.0
            )
            return

        for i, distance in enumerate(msg.ranges):
            # 무한대, NaN, 측정 범위 밖의 값 제외
            if not math.isfinite(distance):
                continue

            if not msg.range_min <= distance <= msg.range_max:
                continue

            # 현재 측정값의 각도
            angle = msg.angle_min + i * msg.angle_increment

            # 거리와 각도 → 센서 기준 좌표
            point = PointStamped()
            point.header = msg.header
            point.point.x = distance * math.cos(angle)
            point.point.y = distance * math.sin(angle)
            point.point.z = 0.0

            # hello_odom 기준으로 변환
            transformed = do_transform_point(
                point, transform
            )

            # 출력 대신 좌표 저장
            self.points.append(transformed.point)

        # 최근 2000개만 유지
        self.points = self.points[-2000:]

        self.publish_markers()

    def publish_markers(self):
        marker_array = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        for i, p in enumerate(self.points):
            marker = Marker()

            # 저장한 좌표와 같은 기준 좌표계
            marker.header.frame_id = self.target_frame
            marker.header.stamp = stamp

            marker.ns = 'lidar_points'
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.pose.position.x = p.x
            marker.pose.position.y = p.y

            marker.pose.position.z = 0.0
            marker.pose.orientation.w = 1.0

            marker.scale.x = 0.05
            marker.scale.y = 0.05
            marker.scale.z = 0.05

            marker.color.a = 1.0
            marker.color.r = 1.0
            marker.color.g = 0.2
            marker.color.b = 0.2

            marker_array.markers.append(marker)

        self.marker_pub.publish(marker_array)


def main():
    rclpy.init()
    node = LidarMapper()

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
