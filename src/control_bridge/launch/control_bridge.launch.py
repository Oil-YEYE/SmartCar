from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    motor_node = Node(
        package='control_bridge',
        executable='motor',
        name='motor_bridge',
        output='screen'
    )

    encoder_node = Node(
        package='control_bridge',
        executable='encoder',
        name='encoder_bridge',
        output='screen'
    )

    lidar_node = Node(
        package='control_bridge',
        executable='lidar',
        name='lidar_bridge',
        output='screen'
    )

    return LaunchDescription([
        motor_node,
        encoder_node,
        lidar_node
    ])
