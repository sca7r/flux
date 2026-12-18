"""Film of a recorded job. python3 film.py <kind> still t1,t2 | film"""
import os; os.environ["MUJOCO_GL"] = "egl"
import sys, subprocess, numpy as np, mujoco as mj, cv2, imageio_ffmpeg
from show import Show
key, mode = sys.argv[1:3]; kind = key.split('_')[0]; W, H, SP = 1280, 720, 8; s = Show(key); r = mj.Renderer(s.m, H, W, max_geom=6000); opt = mj.MjvOption(); opt.geomgroup[:] = 1; P = s.D["p"]; every = SP / 30 / s.dt; N = int(s.n / every)
first = min(s.first.values()); CAM = dict(mobile=[((0, -.02, 1.05), 2.5, 242, -18), ((P[0], 0, 1.08), 1.45, 225, -22)], overhead=[((0, 0, 1.15), 3.1, 250, -10), ((P[0], P[1] * .5, 1.16), 1.8, 262, -10)])[kind]
def frame(k):
    s.pose(k); c = mj.MjvCamera(); a, b = CAM; u = np.clip((k - first * .12) / 200, 0, 1); u = u * u * (3 - 2 * u); c.lookat[:] = np.array(a[0]) * (1 - u) + np.array(b[0]) * u; c.distance = a[1] * (1 - u) + b[1] * u; c.azimuth = a[2] * (1 - u) + b[2] * u + 8 * np.sin(k * .0007); c.elevation = a[3] * (1 - u) + b[3] * u
    r.update_scene(s.d, c, opt); s.extras(r.scene, k); im = cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR); t, n = s.words(k); cv2.rectangle(im, (0, H - 54), (W, H), (34, 30, 28), -1)
    cv2.putText(im, ("Table rig" if kind == "mobile" else "Overhead rig") + "  |  " + t, (24, H - 19), cv2.FONT_HERSHEY_SIMPLEX, .8, (255, 255, 255), 2, cv2.LINE_AA); cv2.putText(im, f"{n}  |  simulation, {SP}x", (W - 440, H - 19), cv2.FONT_HERSHEY_SIMPLEX, .65, (190, 190, 190), 1, cv2.LINE_AA); return im
if mode == "still":
    ts = [int(float(x) / s.dt) for x in sys.argv[3].split(",")]; ims = []; j = 0
    for t in ts:
        for k in range(j, t, 2): s.pose(k)
        ims.append(cv2.resize(frame(t), (960, 540), interpolation=cv2.INTER_AREA)); j = t
    cv2.imwrite(f"st_{key}.png", np.vstack(ims))
else:
    p = subprocess.Popen([imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{W}x{H}", "-r", "30", "-i", "-", "-c:v", "libx264", "-crf", "20", "-preset", "veryfast", "-pix_fmt", "yuv420p", f"tmp_{key}.mp4"], stdin=subprocess.PIPE); j = 0
    for i in range(N):
        k = int(i * every)
        while j < k: s.pose(j); j += 2
        p.stdin.write(frame(k).tobytes())
    p.stdin.close(); assert p.wait() == 0; os.rename(f"tmp_{key}.mp4", f"clip_{key}.mp4"); print("done", key, N)
