"""Watch a rig find the part, scan the seams and weld. Plays back the finished physics run. Space: pause. Drag with the mouse to look around."""
import os, sys, time
os.chdir(os.path.dirname(os.path.abspath(__file__)))
import mujoco as mj, mujoco.viewer
from show import Show
kind = sys.argv[1] if len(sys.argv) > 1 else "overhead"
if kind == "check":                                                     # used by the installer: load both rigs and take one step
    for k in ("mobile", "mobile_pipes", "overhead", "overhead_pipes"): s = Show(k); s.pose(0); print(k, "loads OK")
    sys.exit()
SPEED = float(sys.argv[2]) if len(sys.argv) > 2 else 4                  # 4 = four times faster than real
s = Show(kind); run = [True]
def key(c):
    if c == 32: run[0] = not run[0]
with mujoco.viewer.launch_passive(s.m, s.d, key_callback=key, show_left_ui=False, show_right_ui=False) as v:
    v.cam.lookat[:] = (0, 0, 1.1); v.cam.distance, v.cam.azimuth, v.cam.elevation = 2.6, 250, -14; v.opt.geomgroup[:] = 1
    k = 0
    while v.is_running():
        t = time.time()
        with v.lock():
            s.pose(k); v.user_scn.ngeom = 0; s.extras(v.user_scn, k); a, b = s.words(k)
        v.set_texts([(mj.mjtFontScale.mjFONTSCALE_200, mj.mjtGridPos.mjGRID_TOPLEFT, a, ""), (mj.mjtFontScale.mjFONTSCALE_150, mj.mjtGridPos.mjGRID_BOTTOMLEFT, f"{b}   |   {SPEED:g}x speed   |   Space = pause", "")])
        v.sync()
        if run[0]: k += max(1, round(SPEED / 2))                         # 25 pictures a second
        if k >= s.n: k = 0; s.bead.clear(); time.sleep(2)
        time.sleep(max(0, max(1, round(SPEED / 2)) * .02 / SPEED - (time.time() - t)))
