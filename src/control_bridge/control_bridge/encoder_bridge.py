import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped

import urllib.request
import json

import math

WHEEL_RADIUS = 0.035
WHEEL_BASE = 0.186
COUNTS_PER_REVOLUTION = 1980

class EncoderBridge(Node):

    def __init__(self):
        super().__init__('encoder_bridge')

        self.tf_broadcaster = TransformBroadcaster(self)

        # Odometry position
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        # Previous encoder counts
        self.previous_left_count = None
        self.previous_right_count = None
        
        self.encoder_url = 'http://192.168.0.135/encoder'

        self.odom_publisher = self.create_publisher(
            Odometry,
            "/odom",
            10
        )

        # Create Timer
        self.timer = self.create_timer(
            0.1,
            self.timer_callback
        )

        

    def timer_callback(self):

        try:
            with urllib.request.urlopen(
                self.encoder_url,
                timeout=0.5
            ) as response:

                data = json.loads(response.read().decode('utf-8'))

            left_count = data["left"]
            right_count = data["right"]

        except (urllib.error.URLError, TimeoutError, ValueError, KeyError, TypeError) as e:

            self.get_logger().warning(
                f'Encoder HTTP error: {e}'
            )

            return

        # Calculate increment
        if self.previous_left_count is None:
            self.previous_left_count = left_count
            self.previous_right_count = right_count
            return
        left_delta_count = left_count - self.previous_left_count
        right_delta_count = right_count - self.previous_right_count
        self.previous_left_count = left_count
        self.previous_right_count = right_count

        left_distance = left_delta_count * 2 * math.pi * WHEEL_RADIUS / COUNTS_PER_REVOLUTION
        right_distance = right_delta_count * 2 * math.pi * WHEEL_RADIUS / COUNTS_PER_REVOLUTION
        delta_theta = (right_distance - left_distance) / WHEEL_BASE
        delta_s = (left_distance + right_distance) / 2

        theta_mid = self.theta + delta_theta / 2.0
        self.x += delta_s * math.cos(theta_mid)
        self.y += delta_s * math.sin(theta_mid)
        self.theta += delta_theta

        stamp = self.get_clock().now().to_msg()

        transform = TransformStamped()
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'
        transform.header.stamp = stamp

        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.translation.z = 0.0

        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0
        transform.transform.rotation.z = math.sin(self.theta / 2.0)
        transform.transform.rotation.w = math.cos(self.theta / 2.0)

        self.tf_broadcaster.sendTransform(transform)

        odom_msg = Odometry()
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'
        odom_msg.header.stamp = stamp

        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        odom_msg.pose.pose.position.z = 0.0

        odom_msg.pose.pose.orientation.x = 0.0
        odom_msg.pose.pose.orientation.y = 0.0
        odom_msg.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        odom_msg.pose.pose.orientation.w = math.cos(self.theta / 2.0)

        self.odom_publisher.publish(odom_msg)


def main(args=None):

    rclpy.init(args=args)

    node = EncoderBridge()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
