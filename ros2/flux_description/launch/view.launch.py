"""Look at a rig in RViz and move its joints with sliders:  ros2 launch flux_description view.launch.py rig:=overhead"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def nodes(context):
    share = get_package_share_directory("flux_description")
    rig = LaunchConfiguration("rig").perform(context)
    urdf = open(os.path.join(share, "urdf", f"flux_{rig}.urdf")).read()
    return [Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": urdf}]),
            Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
            Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(share, "rviz", "flux.rviz")])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("rig", default_value="mobile", description="mobile (table rig) or overhead"), OpaqueFunction(function=nodes)])
