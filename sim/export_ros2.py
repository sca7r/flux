"""Simulation robot files -> ROS 2 packages: ros2/flux_description (URDF with a ros2_control block, meshes) and the
controller settings in ros2/flux_bringup/config. Run from sim/ after build_urdf.py. Checks its own output at the end.
The URDF asks for mock_components/GenericSystem, so everything runs without hardware; the real cell swaps in the motor driver."""
import os, re, shutil, xml.etree.ElementTree as ET
HERE = os.path.dirname(os.path.abspath(__file__)); ROS = os.path.join(HERE, "..", "ros2")
DESC, BRING = os.path.join(ROS, "flux_description"), os.path.join(ROS, "flux_bringup")
SLIDES = dict(mobile=["slide_x"], overhead=["slide_x", "slide_y"])
ARM = [f"J{i}" for i in range(1, 7)]


def control_block(kind, limits):
    j = ""
    for n in SLIDES[kind] + ARM:
        lo, hi = limits[n]
        j += (f'    <joint name="{n}">\n      <command_interface name="position"><param name="min">{lo}</param><param name="max">{hi}</param></command_interface>\n'
              f'      <state_interface name="position"/><state_interface name="velocity"/>\n    </joint>\n')
    return (f'  <ros2_control name="flux_{kind}" type="system">\n    <hardware><plugin>mock_components/GenericSystem</plugin></hardware>\n{j}  </ros2_control>\n')


def controllers(kind):
    joints = lambda js: "".join(f"\n      - {n}" for n in js)
    return f"""# ros2_control controllers for the {kind} rig. The slides and the arm are separate controllers: the slide moves only between
# welds (then its rail clamp locks), the arm follows the weld path.
controller_manager:
  ros__parameters:
    update_rate: 500
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    arm_controller:
      type: joint_trajectory_controller/JointTrajectoryController
    slide_controller:
      type: joint_trajectory_controller/JointTrajectoryController

arm_controller:
  ros__parameters:
    joints:{joints(ARM)}
    command_interfaces: [position]
    state_interfaces: [position, velocity]
    constraints:
      goal_time: 0.5
      stopped_velocity_tolerance: 0.01

slide_controller:
  ros__parameters:
    joints:{joints(SLIDES[kind])}
    command_interfaces: [position]
    state_interfaces: [position, velocity]
"""


def export(kind):
    src = open(os.path.join(HERE, "urdf", f"flux_{kind}.urdf")).read()
    src = re.sub(r"\s*<mujoco>.*?</mujoco>", "", src, flags=re.S)
    src = src.replace('filename="meshes/', 'filename="package://flux_description/meshes/')
    root = ET.fromstring(src)
    limits = {j.get("name"): (float(j.find("limit").get("lower")), float(j.find("limit").get("upper"))) for j in root.iter("joint") if j.find("limit") is not None}
    src = src.replace("</robot>", control_block(kind, limits) + "</robot>")
    open(os.path.join(DESC, "urdf", f"flux_{kind}.urdf"), "w").write(src)
    open(os.path.join(BRING, "config", f"controllers_{kind}.yaml"), "w").write(controllers(kind))
    os.makedirs(os.path.join(DESC, "meshes"), exist_ok=True)
    for f in re.findall(r'package://flux_description/meshes/([^"]+)', src):
        shutil.copy(os.path.join(HERE, "urdf", "meshes", f), os.path.join(DESC, "meshes", f))
    return src


def check(kind, src):
    """URDF parses, one ros2_control joint per moving joint, every mesh is there, the controllers name only real joints."""
    import yaml
    root = ET.fromstring(src)
    moving = {j.get("name") for j in root.iter("joint") if j.get("type") in ("revolute", "prismatic")}
    ctl = {j.get("name") for j in root.find("ros2_control").iter("joint")}
    assert moving == ctl == set(SLIDES[kind] + ARM), (moving, ctl)
    for m in root.iter("mesh"):
        assert os.path.exists(os.path.join(DESC, "meshes", m.get("filename").split("/")[-1])), m.get("filename")
    y = yaml.safe_load(open(os.path.join(BRING, "config", f"controllers_{kind}.yaml")))
    assert set(y["arm_controller"]["ros__parameters"]["joints"]) | set(y["slide_controller"]["ros__parameters"]["joints"]) == moving
    print(kind, "ok:", len(moving), "joints,", len(list(root.iter("mesh"))), "meshes")


if __name__ == "__main__":
    for k in ("mobile", "overhead"):
        check(k, export(k))
