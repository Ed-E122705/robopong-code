import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("aruco_throw_alignment")
    realsense_launch = os.path.join(
        get_package_share_directory("realsense2_camera"),
        "launch",
        "rs_launch.py",
    )
    moveit_launch = os.path.join(
        get_package_share_directory("ur_moveit_config"),
        "launch",
        "ur_moveit.launch.py",
    )

    config = LaunchConfiguration("config")
    execute = LaunchConfiguration("execute")
    assume_yes = LaunchConfiguration("yes")
    handoff = LaunchConfiguration("handoff")
    launch_rviz = LaunchConfiguration("launch_rviz")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config",
                default_value=os.path.join(package_share, "config", "alignment.yaml"),
            ),
            DeclareLaunchArgument("execute", default_value="false"),
            DeclareLaunchArgument("yes", default_value="false"),
            # true: stop after publishing /throw_target/pose (no backswing) for lab20's aruco_throw.
            DeclareLaunchArgument("handoff", default_value="false"),
            DeclareLaunchArgument("launch_rviz", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(realsense_launch),
                # Lab 21 publishes Lab 7's wrist-to-optical transform directly.
                # Disable the camera driver's TF tree to avoid two parents for the
                # optical frame.
                launch_arguments={"publish_tf": "false"}.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(moveit_launch),
                launch_arguments={
                    "ur_type": "ur7e",
                    "launch_rviz": "false",
                }.items(),
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2_moveit",
                output="log",
                condition=IfCondition(launch_rviz),
                arguments=["-d", os.path.join(package_share, "config", "lab21.rviz")],
            ),
            Node(
                package="aruco_throw_alignment",
                executable="align",
                name="aruco_throw_alignment",
                output="screen",
                emulate_tty=True,
                arguments=[
                    "--config",
                    config,
                    "--execute",
                    execute,
                    "--yes",
                    assume_yes,
                    "--handoff",
                    handoff,
                ],
            ),
        ]
    )
