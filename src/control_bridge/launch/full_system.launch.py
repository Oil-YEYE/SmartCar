
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # 1. Launch arguments
    map_arg = DeclareLaunchArgument(
        'map',
        default_value='/home/yeye/maps/myroom.yaml'
    )

    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value='/home/yeye/SmartCar/src/control_bridge/config/nav2_params.yaml'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false'
    )

    autostart_arg = DeclareLaunchArgument(
        'autostart',
        default_value='true'
    )

    use_composition_arg = DeclareLaunchArgument(
        'use_composition',
        default_value='False'
    )

    # 2. Robot hardware launch
    robot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('control_bridge'),
                'launch',
                'control_bridge.launch.py'
            ])
        )
    )

    # 3. Nav2 launch
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('nav2_bringup'),
                'launch',
                'bringup_launch.py'
            ])
        ),
        launch_arguments={
            'map': LaunchConfiguration('map'),
            'params_file': LaunchConfiguration('params_file'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'autostart': LaunchConfiguration('autostart'),
            'use_composition': LaunchConfiguration('use_composition')
        }.items()
    )

    # 4. RViz launch
    rviz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('nav2_bringup'),
                'launch',
                'rviz_launch.py'
            ])
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }.items()
    )

    return LaunchDescription([
        map_arg,
        params_arg,
        use_sim_time_arg,
        autostart_arg,
        use_composition_arg,

        robot_launch,
        nav2_launch,
        rviz_launch
    ])
