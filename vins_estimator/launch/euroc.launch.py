from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    assets = Path(get_package_share_directory('config_pkg'))
    config = LaunchConfiguration('config_path')
    output = LaunchConfiguration('output_path')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_path', default_value=str(assets / 'config/euroc/euroc_config.yaml')
        ),
        DeclareLaunchArgument(
            'output_path', default_value=str(Path.home() / 'vins_output')
        ),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(
            package='feature_tracker',
            executable='feature_tracker',
            namespace='feature_tracker',
            output='screen',
            parameters=[{'config_file': config, 'vins_folder': str(assets) + '/'}],
        ),
        Node(
            package='vins_estimator',
            executable='vins_estimator',
            namespace='vins_estimator',
            output='screen',
            parameters=[{'config_file': config, 'output_path': output}],
        ),
        Node(
            package='pose_graph',
            executable='pose_graph',
            namespace='pose_graph',
            output='screen',
            parameters=[{
                'config_file': config,
                'support_file': str(assets / 'support_files'),
                'output_path': output,
                'pose_graph_save_path': PathJoinSubstitution([output, 'pose_graph']),
            }],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', str(assets / 'config/vins_euroc_rviz.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
