"""One Flux cell on mock hardware (no robot needed):
    ros2 launch flux_bringup cell.launch.py rig:=overhead            # controllers, robot model, RViz
    ros2 launch flux_bringup cell.launch.py rig:=overhead replay:=overhead_pipes assets:=<project>/web/assets   # plus a recorded simulation run, driven through the controllers
On the real cell only the ros2_control hardware plugin in the URDF changes."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def nodes(context):
    rig, replay, assets = (LaunchConfiguration(k).perform(context) for k in ("rig", "replay", "assets"))
    desc, bring = get_package_share_directory("flux_description"), get_package_share_directory("flux_bringup")
    urdf = {"robot_description": open(os.path.join(desc, "urdf", f"flux_{rig}.urdf")).read()}
    spawn = lambda c: Node(package="controller_manager", executable="spawner", arguments=[c])
    out = [Node(package="controller_manager", executable="ros2_control_node", parameters=[urdf, os.path.join(bring, "config", f"controllers_{rig}.yaml")]),
           Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[urdf]),
           spawn("joint_state_broadcaster"), spawn("arm_controller"), spawn("slide_controller"),
           Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(desc, "rviz", "flux.rviz")])]
    if replay:
        out.append(Node(package="flux_cell", executable="replay", parameters=[{"run": replay, **({"assets": assets} if assets else {})}]))
    return out


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("rig", default_value="mobile"), DeclareLaunchArgument("replay", default_value=""), DeclareLaunchArgument("assets", default_value="", description="the project's web/assets folder"), OpaqueFunction(function=nodes)])
