from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # Set TB3 model
    set_model = SetEnvironmentVariable(name='TURTLEBOT3_MODEL', value='burger')

    # Include TurtleBot3 Gazebo launch
    tb3_gz_share = get_package_share_directory('turtlebot3_gazebo')
    tb3_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_gz_share, 'launch', 'turtlebot3_world.launch.py')
        )
    )

    # SafetyGuard node
    safety = Node(
        package='autobot_guard',
        executable='safety_guard',
        name='safety_guard',
        output='screen',
        parameters=[
            {'stop_distance': 0.6},
            {'cmd_timeout': 0.25},
            {'front_angle_deg': 45.0},
        ]
    )
    mux = Node(
        package='autobot_guard',
        executable='mode_mux',
        name='mode_mux',
        output='screen',
        parameters=[{'mode': 'MANUAL', 'cmd_timeout': 0.5}],
    )

    auto = Node(
    package='autobot_guard',
    executable='wall_follower',
    name='wall_follower_right',
    output='screen',
    parameters=[{'target_right': 0.35, 'front_stop': 0.60, 'forward_speed': 0.08}],
    )


    wasd = Node(
        package='autobot_guard',
        executable='wasd_controller',
        name='wasd_controller',
        output='screen',
    )


    return LaunchDescription([set_model, tb3_launch, safety, mux, auto, wasd])
