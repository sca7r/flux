"""One Flux cell on mock hardware (no robot needed):
    ros2 launch flux_bringup cell.launch.py rig:=overhead            # controllers, robot model, RViz
    ros2 launch flux_bringup cell.launch.py rig:=overhead replay:=overhead_pipes assets:=<project>/web/assets   # plus a recorded simulation run, driven through the controllers
Every run is recorded, compressed, in ~/flux_recordings (record:=<folder> for another place, record:="" for none): how the arm and
slides were told to move, how they moved, and the job step at that moment.
On the real cell only the ros2_control hardware plugin in the URDF changes."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os, time

RECORD = ["/joint_states", "/arm_controller/controller_state", "/slide_controller/controller_state", "/job/state"]      # add camera, laser and welder topics when the hardware has them


def nodes(context):
    rig, replay, assets, record = (LaunchConfiguration(k).perform(context) for k in ("rig", "replay", "assets", "record"))
    desc, bring = get_package_share_directory("flux_description"), get_package_share_directory("flux_bringup")
    urdf = {"robot_description": open(os.path.join(desc, "urdf", f"flux_{rig}.urdf")).read()}
    spawn = lambda c: Node(package="controller_manager", executable="spawner", arguments=[c])
    out = [Node(package="controller_manager", executable="ros2_control_node", parameters=[urdf, os.path.join(bring, "config", f"controllers_{rig}.yaml")]),
           Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[urdf]),
           spawn("joint_state_broadcaster"), spawn("arm_controller"), spawn("slide_controller"),
           Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(desc, "rviz", "flux.rviz")])]
    if replay:
        out.append(Node(package="flux_cell", executable="replay", parameters=[{"run": replay, **({"assets": assets} if assets else {})}]))
    if record:
        folder = os.path.expanduser(record); os.makedirs(folder, exist_ok=True)
        out.append(ExecuteProcess(cmd=["ros2", "bag", "record", "--storage", "mcap", "--storage-preset-profile", "zstd_small", "--output", os.path.join(folder, time.strftime("%Y-%m-%d_%H-%M-%S")), *RECORD], output="screen"))
    return out


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument("rig", default_value="mobile"), DeclareLaunchArgument("replay", default_value=""), DeclareLaunchArgument("assets", default_value="", description="the project's web/assets folder"), DeclareLaunchArgument("record", default_value="~/flux_recordings", description="folder for recordings, empty for none"), OpaqueFunction(function=nodes)])
