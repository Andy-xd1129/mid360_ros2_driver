from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    package_name = 'mid360_ros2_driver'
    package_dir = Path(get_package_share_directory(package_name))
    config_file = package_dir / 'config' / 'mid360.yaml'

    driver = Node(
        package=package_name,
        executable='mid360_node',
        name='mid360_node',
        parameters=[str(config_file)],
        output='screen',
    )

    return LaunchDescription([driver])