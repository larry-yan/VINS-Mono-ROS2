from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    assets = Path(get_package_share_directory('config_pkg'))
    estimator = Path(get_package_share_directory('vins_estimator'))
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(estimator / 'launch/euroc.launch.py')),
            launch_arguments={
                'config_path': str(assets / 'config/tum/tum_config.yaml'),
            }.items(),
        ),
    ])
