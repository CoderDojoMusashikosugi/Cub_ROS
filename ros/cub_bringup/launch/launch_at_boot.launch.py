from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, EnvironmentVariable
import os

def generate_launch_description():
    cub_target = os.getenv('CUB_TARGET', 'cub4')
    print("launch target:", cub_target)

    return LaunchDescription([
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare("cub4_bringup"), "launch", "launch_at_boot.launch.py"]
            ),
            condition=IfCondition("true" if cub_target == 'cub4' else "false")
        ),
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare("mcub_bringup"), "launch", "launch_at_boot.launch.py"]
            ),
            condition=IfCondition("true" if (cub_target == 'mcub' or cub_target == 'mcub_direct' or cub_target == 'mcub2') else "false")
        ),
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare("spidar_bringup"), "launch", "launch_at_boot.launch.py"]
            ),
            condition=IfCondition("true" if cub_target == 'spidar' else "false")
        ),
        IncludeLaunchDescription(
            PathJoinSubstitution(
                [FindPackageShare("handy1_bringup"), "launch", "launch_at_boot.launch.py"]
            ),
            condition=IfCondition("true" if cub_target == 'handy1' else "false")
        ),
    ])