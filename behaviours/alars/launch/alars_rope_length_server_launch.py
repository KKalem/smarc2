import os

from ament_index_python.packages import get_package_share_directory
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node


def generate_launch_description():
    robot_name_arg = DeclareLaunchArgument(
        'robot_name',
        default_value='M350',
        description='Namespace for the robot'
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='False',
        description='Use simulation clock instead of wall clock'
    )

    robot_name = LaunchConfiguration('robot_name')
    use_sim_time = LaunchConfiguration('use_sim_time')

    config_dir = os.path.join(get_package_share_directory('alars'), 'config')
    config_file = PathJoinSubstitution([config_dir, 'alars_rope_length_server_config_M350.yaml'])

    node = Node(
        package='alars',
        executable='alars_rope_length_action_server',
        name='alars_rope_length_server',
        namespace=robot_name,
        output='screen',
        parameters=[
            config_file,
            {
                'robot_name': robot_name,
                'use_sim_time': use_sim_time,
            },
        ]
    )

    return LaunchDescription([
        robot_name_arg,
        use_sim_time_arg,
        node
    ])
