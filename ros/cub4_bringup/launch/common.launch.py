from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
from launch.actions import TimerAction, DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch_ros.actions import PushRosNamespace
from launch.substitutions import LaunchConfiguration, EqualsSubstitution
import ament_index_python.packages
from ament_index_python.packages import get_package_share_directory
from launch_ros.parameter_descriptions import ParameterValue
import launch_ros.actions
import yaml
import os

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    diag_config = PathJoinSubstitution([
        FindPackageShare('cub4_bringup'),
        'config',
        'diagnostics.yaml'
    ])

        # velodyneの起動
        # こちらは、minipc_launch_at_boot.launch.pyへ移動したため、コメントアウト
    # velodyne_driver_share_dir = ament_index_python.packages.get_package_share_directory('velodyne_driver')
    # _velodyne_driver_params_file = os.path.join(velodyne_driver_share_dir, 'config', 'VLP32C-velodyne_driver_node-params.yaml')
    # velodyne_driver_node = launch_ros.actions.Node(package='velodyne_driver',
    #                                                executable='velodyne_driver_node',
    #                                                output='both',
    #                                                parameters=[_velodyne_driver_params_file])
    # velodyne_convert_share_dir = ament_index_python.packages.get_package_share_directory('velodyne_pointcloud')
    # cub4_bringup_share_dir = ament_index_python.packages.get_package_share_directory('cub4_bringup')
    # velodyne_convert_params_file = os.path.join(cub4_bringup_share_dir, 'config', 'VLP32C-velodyne_transform_node-params.yaml')
    # with open(velodyne_convert_params_file, 'r') as f:
    #     velodyne_convert_params = yaml.safe_load(f)['velodyne_transform_node']['ros__parameters']
    # velodyne_convert_params['calibration'] = os.path.join(velodyne_convert_share_dir, 'params', 'VeloView-VLP-32C.yaml')
    # velodyne_transform_node = launch_ros.actions.Node(package='velodyne_pointcloud',
    #                                                   executable='velodyne_transform_node',
    #                                                   output='both',
    #                                                   parameters=[velodyne_convert_params])

    joy_dev = "/dev/input/js0"

    def select_diagnostics(context):
        simulation = LaunchConfiguration('simulation').perform(context)
        if simulation == 'godot':
            path = os.path.join(get_package_share_directory('cub_simulation'), 'config', 'godot_diagnostics.yaml')
        else:
            path = os.path.join(get_package_share_directory('cub4_bringup'), 'config', 'diagnostics.yaml')
        from launch.actions import SetLaunchConfiguration
        return [SetLaunchConfiguration('common_diagnostics', path)]

    # Launchファイルの返り値
    return LaunchDescription([
        DeclareLaunchArgument('simulation', default_value='none', choices=['none', 'godot']),
        OpaqueFunction(function=select_diagnostics),
        # diagを見る Web コンソール
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('cub_bringup'),
                    'launch',
                    'cub_console.launch.py',
                ])
            )
        ),
        # wheel_odometryノード
        Node(
            package='wheel_odometry',
            executable='wheel_odometry_node',
            name='wheel_odometry_node',
            condition=IfCondition(EqualsSubstitution(LaunchConfiguration('simulation'), 'none')),
            output='screen',
            # remappings=[('odom', 'wh_odom')]
        ),

        # トリップメーター
        Node(
            package='cub_bringup',
            executable='distance_logger.py',
            name='distance_logger',
            parameters=[{'odom_topic': '/odom'}],
            output='screen'
        ),

        # pointcloud to laser scan
        # こちらは、minipc_launch_at_boot.launch.pyへ移動したため、コメントアウト
        Node(
            package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
            remappings=[('cloud_in', '/velodyne_points'),
                        ('scan', '/scan')],
            parameters=[{
                'target_frame': 'base_link_tilted_rear',
                'transform_tolerance': 0.01,
                'min_height': 0.10,
                'max_height': 1.0,
                'angle_min': -2.094,  # -2*M_PI/3 (-120°: 正面±60°を除外)
                'angle_max': 2.094,  # +2*M_PI/3 (+120°: 正面±60°を除外)
                'angle_increment': 0.0087,  # M_PI/360.0
                'scan_time': 0.3333,
                'range_min': 0.1,
                'range_max': 30.0,
                'use_inf': True,
                'inf_epsilon': 1.0
            }],
            name='pointcloud_to_laserscan'
        ),

        # pointcloud to laser scan (Livox MID360)
        # MID360はpitch 45°で取り付けられているため、target_frameを7°傾けた仮想フレーム(base_link_tilted)にして高さを切り出す
        Node(
            package='pointcloud_to_laserscan', executable='pointcloud_to_laserscan_node',
            remappings=[('cloud_in', '/livox/livox/lidar'),
                        ('scan', '/scan_livox')],
            parameters=[{
                'target_frame': 'base_link_tilted',
                'transform_tolerance': 0.05,
                'min_height': 0.10,  # base_link基準 (velodyne側の-0.15 相当)
                'max_height': 1.00,  # base_link基準 (velodyne側の1.5 相当)
                'angle_min': -3.14,  # -M_PI
                'angle_max': 3.14,  # M_PI
                'angle_increment': 0.0087,  # M_PI/360.0
                'scan_time': 0.1,  # MID360 publish_freq 10Hz
                'range_min': 0.1,  # 車体の写り込みがあれば大きくする
                'range_max': 30.0,
                'use_inf': True,
                'inf_epsilon': 1.0
            }],
            name='pointcloud_to_laserscan_livox'
        ),

        # 2Dのマッピングやナビゲーションを実行する際はこれを有効化、3Dでは無効化
        # Node(
        #     package='cub_bringup',
        #     executable='odom_to_tf',
        # ),

        # RVizの起動
        # IncludeLaunchDescription(
        #     PythonLaunchDescriptionSource(
        #         PathJoinSubstitution(
        #             [FindPackageShare("cub_visualization"), "launch", "rviz.launch.py"]
        #         )
        #     )
        # ),

        # state_publisherの起動
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': ParameterValue(Command([
                FindExecutable(name='xacro'),
                ' ',
                PathJoinSubstitution([
                    FindPackageShare('cub_description'),
                    'urdf',
                    'cub4.urdf'
                ])
            ]), value_type=str)}]
        ),

        Node(
            package='cub_diagnostics',
            executable='topic_hz_node',
            name='topic_hz_checker',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}, LaunchConfiguration('common_diagnostics')],
        ),
        Node(
            package='cub_diagnostics',
            executable='linux_state_node',
            name='linux_state',
            output='both',
            parameters=[{'use_sim_time': use_sim_time}, diag_config],
        ),
        # Node(
        #     package='cub_diagnostics',
        #     executable='jetson_state_node',
        #     name='jetson_state',
        #     output='both',
        #     parameters=[{'use_sim_time': use_sim_time}, diag_config],
        # ),
        # Node(
        #     package='cub_diagnostics',
        #     executable='fix_status_node',
        #     name='fix_status',
        #     condition=IfCondition(EqualsSubstitution(LaunchConfiguration('simulation'), 'none')),
        #     output='both',
        #     parameters=[{'use_sim_time': use_sim_time}, diag_config],
        # ),
        Node(
            package='diagnostic_aggregator',
            executable='aggregator_node',
            name='diagnostic_aggregator',
            output='both',
            parameters=[{'use_sim_time': use_sim_time}, diag_config],
        ),
        Node(
            package='cub_diagnostics',
            executable='diag_rviz_converter_node',
            name='diag_rviz_converter',
            output='both',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='cub_commander',
            executable='start_button_dial',
            name='start_button_dial',
            output='both',
        ),

        # # 3D LiDAR -> minipc_launch_at_boot.launch.pyへ移動したため、こちらはコメントアウト
        # velodyne_driver_node,
        # velodyne_transform_node, 

        # # 3D LiDAR -> minipc_launch_at_boot.launch.pyへ移動したため、こちらはコメントアウト
        # Node(
        #     package='cub_commander',
        #     executable='cub_commander_node',
        #     output='screen',
        #     parameters=[{'dev': joy_dev}],
        # ),
        # # 3D LiDAR -> minipc_launch_at_boot.launch.pyへ移動したため、こちらはコメントアウト
        # Node(
        #     package='joy_linux',
        #     executable='joy_linux_node',
        #     parameters=[{'dev': joy_dev}],
        # ),
    ])
