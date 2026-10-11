"""Starts the stabilization node that runs against PX4 SITL in a windy
Gazebo world.

Note: this launch file does not start PX4 SITL or Gazebo itself;
see ../../../../scripts/test_env.sh. This file only starts the ROS2-side
turbulence_stabilization_node with config/params.yaml.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory("turbulence_stabilization"), "config", "params.yaml"
    )

    stabilization_node = Node(
        package="turbulence_stabilization",
        executable="turbulence_stabilization_node",
        name="turbulence_stabilization_node",
        output="screen",
        parameters=[
            params_file,
            {"display": ParameterValue(LaunchConfiguration("display"), value_type=bool)},
        ],
    )

    display_arg = DeclareLaunchArgument(
        "display", default_value="false",
        description="Show raw and stabilized images side by side",
    )

    return LaunchDescription([display_arg, stabilization_node])
