
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan

import math

import socket
import time


class LidarBridge(Node):

    def __init__(self):
        super().__init__('lidar_bridge')

        ESP32_IP = "192.168.0.135"
        ESP32_PORT = 9000

        # Create TCP Client
        self.client = socket.socket(
            socket.AF_INET,
            socket.SOCK_STREAM
        )

        # Connect to ESP32
        self.client.connect(
            (ESP32_IP, ESP32_PORT)
        )
        self.get_logger().info(
            "Connected to ESP32!"
        )

        # Create a text reader
        self.reader = self.client.makefile(
            "r",
            encoding="utf-8"
        )
        
        # Create LaserScan publisher
        self.publisher = self.create_publisher(
            LaserScan,
            '/scan',
            10
        )

        # LiDAR scan data
        self.ranges = []

        self.angles = []

        self.scan_start_stamp = None

        self.first_angle = None

        # Record start time of current scan circle
        self.scan_start_monotonic = None
        # Start time of previous round
        self.previous_scan_start_monotonic = None

    def read_one_line(self):

        line = self.reader.readline()

        if not line:
            print("ESP32 disconnected")
            return

        line = line.strip()

        values = line.split(",")

        if len(values) != 4:
            return

        angle = float(values[0])
        distance = float(values[1])
        quality = float(values[2])
        scan_completed = bool(int(values[3]))

        distance_m = distance / 1000
        angle_rad = math.radians(angle)

        # Record the first point timestamp
        if self.scan_start_stamp is None:
            self.scan_start_stamp = self.get_clock().now().to_msg()

            self.scan_start_monotonic = time.monotonic()

        # Store scan data
        self.ranges.append(distance_m)
        self.angles.append(angle_rad)

        if scan_completed:

            # Calculate angle differences
            angle_diffs = []

            for i in range(1, len(self.angles)):

                diff = self.angles[i] - self.angles[i - 1]

                if diff < 0:
                    diff += 2 * math.pi

                angle_diffs.append(diff)

            # Calculate average angle increment
            angle_increment = sum(angle_diffs) / len(angle_diffs)

            # Get minimum angle
            angle_min = self.angles[0]

            # Calculate maximum angle
            angle_max = angle_min + angle_increment * (len(self.angles) - 1)


            point_count = len(self.ranges)

            if self.previous_scan_start_monotonic is not None:

                scan_time = (
                    self.scan_start_monotonic -
                    self.previous_scan_start_monotonic
                )

                time_increment = scan_time / point_count

            else:

                scan_time = 0.0
                time_increment = 0.0

            # Create LaserScan message
            msg = LaserScan()

            # Header
            msg.header.stamp = self.scan_start_stamp
            msg.header.frame_id = 'base_link'

            # Angle parameters
            # Delta-2A is inherenly opposite in direction to ros2 
            # and requires mirror correction
            msg.ranges = self.ranges[::-1]

            # Because ranges were inverted
            # The -angle_max was originally 10, now it is -10
            # Which is equivalent to it becoming the minimum
            # Similar to negation
            msg.angle_min = -angle_max + math.pi / 2 - math.radians(2) #2 deviation compensation
            msg.angle_max = -angle_min + math.pi / 2 - math.radians(2)
            msg.angle_increment = angle_increment

            msg.time_increment = time_increment
            msg.scan_time = scan_time

            # Range parameters
            msg.range_min = 0.13
            msg.range_max = 8.0

            # Publish
            self.publisher.publish(msg)

            self.get_logger().info(
                f"Published LaserScan: {len(msg.ranges)} points"
            )

            self.previous_scan_start_monotonic = self.scan_start_monotonic

            # Clear scan data
            self.ranges.clear()
            self.angles.clear()
            # Reset scan timestamp
            self.scan_start_stamp = None

def main(args=None):

    rclpy.init(args=args)

    node = LidarBridge()

    while rclpy.ok():

        node.read_one_line()
        



    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
