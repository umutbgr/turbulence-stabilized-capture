"""Starts the stabilization node that runs against PX4 SITL in a windy
Gazebo world.

Note: this launch file does not start PX4 SITL or Gazebo itself;
see ../../../../scripts/test_env.sh. This file only starts the ROS2-side
turbulence_stabilization_node with config/params.yaml.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    params_file = os.path.join(
        get_package_share_directory("turbulence_stabilization"), "config", "params.yaml"
    )

    def arg(name):
        return LaunchConfiguration(name).perform(context)

    return [
        Node(
            package="turbulence_stabilization",
            executable="turbulence_stabilization_node",
            name="turbulence_stabilization_node",
            output="screen",
            parameters=[
                params_file,
                {
                    "display": arg("display").lower() == "true",
                    "stabilization_mode": arg("stabilization_mode"),
                    "camera_mount_rpy": [0.0, float(arg("camera_mount_pitch")), 0.0],
                    "imu_roll_axis": arg("imu_roll_axis"),
                    "imu_roll_sign": float(arg("imu_roll_sign")),
                },
            ],
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "display", default_value="false",
            description="Show raw and stabilized images side by side"),
        DeclareLaunchArgument(
            "stabilization_mode", default_value="gyro_homography",
            description="gyro_homography (3-axis gyro) or roll_fusion (older roll-only method)"),
        # gyro_homography: pitch of the camera link on the body (rad).
        # x500_mono_cam: 0 (forward). x500_mono_cam_down: 1.5707 (down).
        DeclareLaunchArgument(
            "camera_mount_pitch", default_value="0.0",
            description="Camera mount pitch on the body (rad)"),
        # roll_fusion: forward camera: optical axis = body +x. Downward camera
        # (landing test): optical axis = body -z, so axis "z" with sign -1.
        DeclareLaunchArgument(
            "imu_roll_axis", default_value="x", description="Gyro axis of the camera optical axis"),
        DeclareLaunchArgument(
            "imu_roll_sign", default_value="1.0", description="Sign of that gyro axis"),
        OpaqueFunction(function=launch_setup),
    ])
