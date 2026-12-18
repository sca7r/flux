"""ros2 run flux_cell replay --ros-args -p run:=overhead_pipes [-p assets:=<project>/web/assets]
Sends a recorded simulation run through the arm and slide controllers (ros2_control), two seconds at a time,
and publishes what the cell is doing on /job/state, as the real job manager will."""
import os, rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from flux_interfaces.msg import JobState
from flux_cell import run_file


class Replay(Node):
    def __init__(s):
        super().__init__("replay")
        here = os.path.dirname(os.path.abspath(__file__))
        s.declare_parameter("run", "mobile"); s.declare_parameter("assets", os.path.join(here, "..", "..", "..", "web", "assets"))
        s.meta, s.names, s.Q, s.tag = run_file.load(s.get_parameter("assets").value, s.get_parameter("run").value)
        s.dt = s.meta["dt"]; s.parts = run_file.chunks(len(s.Q), s.dt); s.k = 0
        s.slides = [n for n in s.names if n.startswith("slide")]
        s.arm = s.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 1)
        s.slide = s.create_publisher(JointTrajectory, "/slide_controller/joint_trajectory", 1)
        s.state = s.create_publisher(JobState, "/job/state", 10)
        s.create_timer(s.parts[0][1] * s.dt, s.send); s.create_timer(0.2, s.report); s.t0 = None      # set when the first piece of motion goes out

    def traj(s, a, b, joints):
        cols = [s.names.index(j) for j in joints]
        m = JointTrajectory(joint_names=joints)
        for i in range(a, b + 1):
            t = (i - a) * s.dt
            m.points.append(JointTrajectoryPoint(positions=[float(s.Q[i][c]) for c in cols], time_from_start=Duration(sec=int(t), nanosec=int(t % 1 * 1e9))))
        return m

    def send(s):
        if s.k >= len(s.parts):
            return
        s.t0 = s.t0 or s.get_clock().now()
        a, b = s.parts[s.k]; s.k += 1
        s.arm.publish(s.traj(a, b, s.names[len(s.slides):])); s.slide.publish(s.traj(a, b, s.slides))

    def report(s):
        i = min(int((s.get_clock().now() - s.t0).nanoseconds * 1e-9 / s.dt), len(s.Q) - 1) if s.t0 else 0
        what, seam = s.tag(i)
        s.state.publish(JobState(step=run_file.STEP.get(what, 3), seam=seam, seams_total=len(s.meta["seams"]), text=what))


def main():
    rclpy.init(); rclpy.spin(Replay())
