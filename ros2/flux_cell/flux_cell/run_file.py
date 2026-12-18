"""A recorded run as the web demo stores it (web/assets/<run>.json + .bin), without ROS: joint names, angles, what the cell was doing."""
import json, os, struct

STEP = dict(look=1, scan=2, weld=4, turn=5)                               # JobState.step; everything else is MOVE (3)


def load(folder, run):
    meta = json.load(open(os.path.join(folder, run + ".json")))
    n, nq = meta["frames"], meta["nq"]
    raw = open(os.path.join(folder, run + ".bin"), "rb").read(4 * n * nq)  # joint angles come first in the file
    flat = struct.unpack("<%df" % (n * nq), raw)
    Q = [flat[i * nq:(i + 1) * nq] for i in range(n)]
    names = (["slide_x", "slide_y"] if nq == 8 else ["slide_x"]) + ["J%d" % i for i in range(1, 7)]
    weld = len(meta["tags"]) - 1
    def tag(i):
        c = meta["code"][i]
        return ("weld", meta["seams"][c - weld]) if c >= weld else (meta["tags"][c], "")
    return meta, names, Q, tag


def chunks(n, dt, seconds=2.0):
    """Frame ranges that each go to the controller as one trajectory; consecutive ranges share their end frame, so the motion is continuous."""
    k = max(int(round(seconds / dt)), 1)
    return [(a, min(a + k, n - 1)) for a in range(0, n - 1, k)]
