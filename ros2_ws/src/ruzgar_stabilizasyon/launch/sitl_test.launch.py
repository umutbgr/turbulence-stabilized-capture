"""PX4 SITL + ruzgar plugin'li Gazebo dunyasinda calisan stabilizasyon
node'unu baslatir.

Not: PX4 SITL ve Gazebo'nun kendisi bu launch dosyasinda baslatilmiyor;
bkz. ../../../../scripts/run_sitl_gazebo.sh. Bu dosya sadece ROS2
tarafindaki ruzgar_stabilizasyon_node'u, config/params.yaml ile baslatir.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory("ruzgar_stabilizasyon"), "config", "params.yaml"
    )

    stabilizasyon_node = Node(
        package="ruzgar_stabilizasyon",
        executable="ruzgar_stabilizasyon_node",
        name="ruzgar_stabilizasyon_node",
        output="screen",
        parameters=[params_file],
    )

    return LaunchDescription([stabilizasyon_node])
