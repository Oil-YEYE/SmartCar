import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

from urllib.request import urlopen
from urllib.parse import urlencode
from urllib.error import URLError

WHEEL_SEPARATION = 0.186
WHEEL_RADIUS = 0.035

class MotorBridge(Node):
    def __init__(self):
        super().__init__('motor_bridge')

        self.subscription = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            10
        )
        self.get_logger().info("Started motor_bridge node")

    def cmd_vel_callback(self,msg):
       linear = msg.linear.x
       angular = msg.angular.z

       left_speed,right_speed = self.differential_kinematics(
            linear,angular
        )
        
       left_angular,right_angular = self.linear_to_angular(
            left_speed,right_speed
        )

       self.send_wheel_speeds(left_angular,right_angular)


    def send_wheel_speeds(self,left,right):
        params = urlencode({
         "left":left,
         "right":right   
        })

        url = f"http://192.168.0.135/drive?{params}"

        try:
            with urlopen(url,timeout=2) as response:
                response.read()
        
        except URLError as e:

            self.get_logger().warning(
                f'Motor HTTP error: {e}'
            )

    def differential_kinematics(self,linear,angular):
        left_speed = linear - (angular * WHEEL_SEPARATION / 2 )
        right_speed = linear + (angular * WHEEL_SEPARATION / 2 )
        return left_speed, right_speed
    
    def linear_to_angular(self,left_speed, right_speed):
        left_angular = left_speed / WHEEL_RADIUS
        right_angular = right_speed / WHEEL_RADIUS
        return left_angular, right_angular


def main(args=None):
    rclpy.init(args=args)
    node = MotorBridge()
    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()