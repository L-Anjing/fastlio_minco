import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, SetEnvironmentVariable, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.actions import PushRosNamespace
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory('navigation')
    launch_dir = os.path.join(bringup_dir, 'launch')

    # Create the launch configuration variables
    namespace = LaunchConfiguration('namespace')
    use_namespace = LaunchConfiguration('use_namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')
    use_nav_rviz = LaunchConfiguration('nav_rviz')

    remappings = [('/tf', 'tf'),
                  ('/tf_static', 'tf_static')]

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {
        'use_sim_time': use_sim_time}

    configured_params = RewrittenYaml(
        source_file=params_file,
        root_key=namespace,
        param_rewrites=param_substitutions,
        convert_types=True)

    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM', '1')

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Top-level namespace')

    declare_use_namespace_cmd = DeclareLaunchArgument(
        'use_namespace',
        default_value='false',
        description='Whether to apply a namespace to the navigation stack')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='True',
        description='Use simulation (Gazebo) clock if true')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(bringup_dir, 'params', 'nav2_params.yaml'),
        description='Full path to the ROS2 parameters file to use for all launched nodes')


    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart', default_value='True',
        description='Automatically startup the nav2 stack')

    declare_use_composition_cmd = DeclareLaunchArgument(
        'use_composition', default_value='True',
        description='Whether to use composed bringup')

    declare_use_respawn_cmd = DeclareLaunchArgument(
        'use_respawn', default_value='True',
        description='Whether to respawn if a node crashes. Applied when composition is disabled.')

    declare_log_level_cmd = DeclareLaunchArgument(
        'log_level', default_value='info',
        description='log level')
    
    declare_nav_rviz_cmd = DeclareLaunchArgument(
        'nav_rviz',
        default_value='True',
        description='Visualize navigation2 if true')

    # 唯一一处人为延迟：RViz 比 Nav2 晚启动。Nav2 本体（planner_server /
    # bt_navigator / costmap 插件）实测约 0.6 s 就完成了 configure，但
    # global_costmap 会阻塞等待 map->base_link 的 TF，这条 TF 要等 ICP 重定位成功
    # 才出现（startup_delay + accumulate_frames），通常 8~10 s。默认 12 s 是为了让
    # RViz 打开时 TF 已就绪、不闪 "Fixed Frame [map] does not exist"。
    # 想更早看到 RViz 就调小，例如 nav_rviz_delay:=2.0。
    declare_nav_rviz_delay_cmd = DeclareLaunchArgument(
        'nav_rviz_delay',
        default_value='12.0',
        description='Seconds to wait before starting RViz (Nav2 nodes are ready in <1 s; '
                    'the wait covers ICP relocalization publishing map->base_link)')

    # Keep the local Nav2 plugin loaded until RViz has destroyed its ROS callbacks.
    rviz_env = {}
    if os.environ.get('FASTLIO_NAV2_RVIZ_LIBRARY'):
        rviz_env['LD_PRELOAD'] = ' '.join(filter(None, [
            os.environ['FASTLIO_NAV2_RVIZ_LIBRARY'], os.environ.get('LD_PRELOAD')]))

    # Specify the actions
    bringup_cmd_group = GroupAction([
        PushRosNamespace(
            condition=IfCondition(use_namespace),
            namespace=namespace),

        Node(
            condition=IfCondition(use_composition),
            name='nav2_container',
            package='rclcpp_components',
            executable='component_container_mt',
            parameters=[configured_params, {'autostart': autostart}],
            arguments=['--ros-args', '--log-level', log_level],
            remappings=remappings,
            output='screen'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'navigation_launch.py')),
            launch_arguments={'namespace': namespace,
                              'use_sim_time': use_sim_time,
                              'autostart': autostart,
                              'params_file': params_file,
                              'use_composition': use_composition,
                              'use_respawn': use_respawn,
                              'container_name': 'nav2_container'}.items()),

        TimerAction(
            period=LaunchConfiguration('nav_rviz_delay'),
            actions=[
                Node(
                    package='navigation',
                    executable='footprint_marker.py',
                    parameters=[{'use_sim_time': use_sim_time}],
                    condition=IfCondition(use_nav_rviz)),
                Node(
                    package='rviz2',
                    executable='rviz2',
                    name='rviz2',
                    additional_env=rviz_env,
                    output='screen',
                    arguments=['-d', os.path.join(bringup_dir, 'rviz', 'nav2.rviz')],
                    parameters=[{'use_sim_time': use_sim_time}],
                    condition=IfCondition(use_nav_rviz))
            ]),
    ])

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_namespace_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_nav_rviz_cmd)
    ld.add_action(declare_nav_rviz_delay_cmd)

    # Add the actions to launch all of the navigation nodes
    ld.add_action(bringup_cmd_group)

    return ld
