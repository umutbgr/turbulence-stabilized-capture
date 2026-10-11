"""Starts the stabilization node that runs against PX4 SITL in a windy
Gazebo world.

Note: this launch file does not start PX4 SITL or Gazebo itself;
see ../../../../scripts/test_env.sh. This file only starts the ROS2-side
turbulence_stabilization_node with config/params.yaml.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory("turbulence_stabilization"), "config", "params.yaml"
    )

    stabilization_node = Node(
        package="turbulence_stabilization",
        executable="turbulence_stabilization_node",
        name="turbulence_stabilization_node",
        output="screen",
        parameters=[params_file],
    )

    return LaunchDescription([stabilization_node])
