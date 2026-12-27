#!/usr/bin/env python3

# グループ作成・保存・読み込みは RViz の WaypointEditorPanel から行える。
# CLIの場合:
#   ros2 service call /save_waypoints std_srvs/srv/Trigger
#   ros2 service call /create_group cub_mapping/srv/CreateGroup "{group_name: 'Test Path', require_input: false}"
#   追加は /add_waypoint (cub_mapping/srv/AddWaypoint、引数はsrv定義を参照)
#
# CUB_TARGET=mcub2 の場合は、実機のCPU負荷が高いため既定ではRViz2を起動しない(Foxgloveなどで確認する)。
# RViz2(WaypointEditorPanel)を使う場合は use_rviz:=true を指定する。
# 別のウェイポイントファイルを使う場合は waypoint_file:=<パス> を指定する(保存は読み込んだファイルに上書きされる)。

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_dir = get_package_share_directory('cub_mapping')
    is_mcub2 = os.getenv('CUB_TARGET', 'cub4') == 'mcub2'

    # Launch arguments
    waypoint_file_arg = DeclareLaunchArgument(
        'waypoint_file',
        default_value='/home/cub/colcon_ws/src/cub/cub_behavior_tree/routes/tc26_1017_all.yaml',
        description='Path to waypoint YAML file to load (empty = no auto-load)'
    )

    map_file_arg = DeclareLaunchArgument(
        'map_file',
        default_value='/home/cub/maps/1017_02/map.yaml',
        description='Path to 2D map YAML file for nav2 map_server (empty = no map)'
    )

    pcd_file_arg = DeclareLaunchArgument(
        'pcd_file',
        default_value='/home/cub/maps/1017_02/clean_map_0_1.pcd',
        description='Optional: Path to PCD file for 3D visualization'
    )

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(pkg_dir, 'params', 'waypoint_editor.yaml'),
        description='Path to parameters file'
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(pkg_dir, 'rviz', 'waypoint_editor.rviz'),
        description='Path to RViz config file'
    )

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='false' if is_mcub2 else 'true',
        description='Launch rviz2 if true'
    )

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    # Waypoint Manager Node (backend)
    waypoint_manager_node = Node(
        package='cub_mapping',
        executable='waypoint_manager_node',
        name='waypoint_manager_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'waypoint_file': LaunchConfiguration('waypoint_file'),
            }
        ],
        emulate_tty=True
    )

    # Map Server (for 2D map)
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[
            {'yaml_filename': LaunchConfiguration('map_file')},
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ]
    )

    # Lifecycle manager for map_server
    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map_server',
        output='screen',
        parameters=[
            {'autostart': True},
            {'node_names': ['map_server']},
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ]
    )

    # PCD publisher (for 3D point cloud)
    pcd_publisher_node = Node(
        package='pcl_ros',
        executable='pcd_to_pointcloud',
        name='pcd_publisher_waypoint',
        output='screen',
        parameters=[
            {'use_sim_time': LaunchConfiguration('use_sim_time')},
            {'file_name': LaunchConfiguration('pcd_file')},
            {'tf_frame': 'map'}
        ],
        remappings=[
            ('cloud_pcd', 'cloud_pcd_waypoint')
        ]
    )

    # RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        condition=IfCondition(LaunchConfiguration('use_rviz'))
    )

    return LaunchDescription([
        waypoint_file_arg,
        map_file_arg,
        pcd_file_arg,
        params_file_arg,
        rviz_config_arg,
        use_rviz_arg,
        use_sim_time_arg,
        waypoint_manager_node,
        map_server_node,
        lifecycle_manager_node,
        pcd_publisher_node,
        rviz_node,
    ])
