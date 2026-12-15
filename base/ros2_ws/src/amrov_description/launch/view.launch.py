"""Look at the model in RViz:  ros2 launch amrov_description view.launch.py variant:=standard|heavy"""
import os
import urllib.parse
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _nodes(context):
    pkg = get_package_share_directory("amrov_description")
    name = "amrov_heavy" if LaunchConfiguration("variant").perform(context) == "heavy" else "amrov"
    # percent-encoded file:// mesh URLs: RViz cannot load package:// when the folder path contains a space ("Marine Robotics")
    urdf = open(os.path.join(pkg, "urdf", name + ".urdf")).read().replace("package://amrov_description/", "file://" + urllib.parse.quote(pkg) + "/")
    return [Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": urdf}]),
            Node(package="joint_state_publisher", executable="joint_state_publisher"),
            Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(pkg, "rviz", "amrov.rviz")])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("variant", default_value="standard"), OpaqueFunction(function=_nodes)])
