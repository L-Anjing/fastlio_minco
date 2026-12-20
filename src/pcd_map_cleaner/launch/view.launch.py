from pathlib import Path
import json

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    directory = Path(LaunchConfiguration('result').perform(context)).resolve()
    report = json.loads((directory / 'report.json').read_text())
    source = LaunchConfiguration('input').perform(context) or report['input_path']
    rviz = Path(get_package_share_directory('pcd_map_cleaner')) / 'config' / 'view.rviz'
    return [
        Node(package='pcd_map_cleaner', executable='view_maps', output='screen',
             parameters=[{'result': str(directory), 'input': source}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', str(rviz)]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('result'),
        DeclareLaunchArgument('input', default_value=''),
        OpaqueFunction(function=start),
    ])
