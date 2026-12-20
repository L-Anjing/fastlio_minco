"""Plan on a prior PCD using Nav2 and an RViz-controlled map -> base_link TF."""

from pathlib import Path
from tempfile import NamedTemporaryFile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def planner(context, nav):
    with (nav / 'params/nav2_params.yaml').open(encoding='utf-8') as f:
        params = yaml.safe_load(f)
    costmap = params['global_costmap']['global_costmap']['ros__parameters']
    plugin = params['planner_server']['ros__parameters']['TerrainMinco']
    plugin['aligned_landing_radius'] = float(
        LaunchConfiguration('aligned_landing_radius').perform(context))
    if IfCondition(LaunchConfiguration('use_nav2')).evaluate(context):
        # Let the static layer resize the costmap to exactly match the full PCD.
        costmap.update(rolling_window=False, plugins=['static_layer'])
        costmap['static_layer']['footprint_clearing_enabled'] = False
        with NamedTemporaryFile(mode='w', suffix='.yaml', delete=False) as config:
            yaml.safe_dump(params, config)

        def cleanup(context):
            Path(config.name).unlink(missing_ok=True)

        return [
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
            Node(package='navigation', executable='static_pose.py', output='screen'),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(nav / 'launch/bringup_navigation.py')),
                launch_arguments={'params_file': config.name, 'use_sim_time': 'false',
                                  'use_composition': 'False', 'use_respawn': 'False',
                                  'nav_rviz': LaunchConfiguration('use_rviz'),
                                  'nav_rviz_delay': '0.0'}.items()),
        ]
    plugin['footprint'] = costmap['footprint']
    return [
        Node(package='navigation', executable='static_terrain_planner', output='screen',
             parameters=[{'TerrainMinco': plugin, 'start_x': 1.0, 'start_y': -0.5}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', str(nav / 'rviz/static_terrain.rviz')], output='screen',
             condition=IfCondition(LaunchConfiguration('use_rviz'))),
    ]


def generate_launch_description():
    nav = Path(get_package_share_directory('navigation'))
    grid = Path(get_package_share_directory('pcd_to_occupancy_map'))
    return LaunchDescription([
        DeclareLaunchArgument('map_pcd', description='Absolute path of the prior PCD'),
        DeclareLaunchArgument('terrain_params',
                              default_value=str(grid / 'config/pcd_to_occupancy_map.yaml')),
        DeclareLaunchArgument('aligned_landing_radius', default_value='1.42'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_nav2', default_value='true'),
        Node(package='pcd_to_occupancy_map', executable='pcd_to_occupancy_map',
             parameters=[LaunchConfiguration('terrain_params'),
                         {'pcd_file': LaunchConfiguration('map_pcd')}], output='screen'),
        OpaqueFunction(function=planner, args=[nav]),
    ])
