"""Draws a recorded job: arm, real hose shape, laser, weld beads, and says in words what the robot is doing."""
import os, pickle, numpy as np, mujoco as mj, weld as w, kin, hose, moving
from scipy.spatial.transform import Rotation as Rn
STEPS = dict(look="Taking pictures to find the part", scan="Scanning a seam with the laser", slide="Sliding along the rail", move="Moving", out="Backing off the seam", preflow="Gas on, arm settling")
STEPS["turn"] = "Operator turns the part by hand, robot waits"
STEPS["in"] = "Bringing the wire to the seam"
class Show:
    def __init__(s, key):
        kind = key.split("_")[0]; w.use(kind); D = pickle.load(open(f"assets/play_{key}.pkl", "rb")); s.D, s.kind, s.Q, s.tag, s.hose = D, kind, D["Q"].astype(float), D["tag"], D["hose"].astype(float); s.m = w.model(kind, D["R"], D["p"], D["shapes"], D["clamps"]); s.d = mj.MjData(s.m); s.tip = s.m.body("wire_tip").id; s.off = s.m.nq - 6; s.up = s.m.body("upper").id; s.bead = []; s.n = len(s.Q); s.dt = .02
        s.part = s.m.body("part").id; s.mv = moving.load(kind); s.tool = s.m.body("tool").id; s.first = {}; [s.first.setdefault(t.rstrip("ab"), i) for i, t in enumerate(s.tag) if t.startswith("weld")]
    def words(s, k):
        t = s.tag[k]; later = any(i > k for i in s.first.values()); done = sum(i < k for i in s.first.values())
        if t.startswith("weld"): return f"Welding: {t[5:].rstrip('ab')}", f"seam {done} of {len(s.first)}" if done else f"seam 1 of {len(s.first)}"
        return ("Moving to the next spot to scan" if t == "move" and "scan" in s.tag[k:] else "Moving to the next seam" if t == "move" and any(i > k for i in s.first.values()) else "Going back to the parked pose" if t == "move" else STEPS[t]), f"{done} of {len(s.first)} seams done"
    def pose(s, k):
        for at, R, p in s.D["setups"]:                                   # where the part lies now (the operator may have turned it)
            if k >= at: s.R, s.p = R, p
        s.m.body_pos[s.part] = s.p; s.m.body_quat[s.part] = np.roll(Rn.from_matrix(s.R).as_quat(), 1); s.d.qpos[:] = s.Q[k]; R, p = w.at_slide(s.kind, (s.Q[k][0], s.Q[k][1] if s.off == 2 else 0.)); s.H = np.r_[s.hose[k], [R @ hose.guide(kin.fk(s.Q[k][s.off:])) + p]]
        s.spin, s.lines = moving.frame(s.kind, s.mv, s.Q[k], moving.pulled(s.H))
        for n, x, qt in s.spin: b = s.m.body("mv_" + n).mocapid[0]; s.d.mocap_pos[b], s.d.mocap_quat[b] = x, qt
        mj.mj_forward(s.m, s.d); x = (s.d.xpos[s.tip] - s.p) @ s.R     # beads stay on the part
        if s.tag[k].startswith("weld") and (not s.bead or np.linalg.norm(x - s.bead[-1]) > .0022): s.bead.append(x)
    def extras(s, sc, k):
        def put(t, size, pos, col, em=0.):
            if sc.ngeom >= sc.maxgeom: return None
            g = sc.geoms[sc.ngeom]; mj.mjv_initGeom(g, t, np.array(size, float), np.array(pos, float), np.eye(3).ravel(), np.array(col, np.float32)); g.emission = em; sc.ngeom += 1; return g
        def rod(a, b, r, col, em=0.):
            g = put(mj.mjtGeom.mjGEOM_CAPSULE, [0] * 3, [0] * 3, col, em)
            if g is not None: mj.mjv_connector(g, mj.mjtGeom.mjGEOM_CAPSULE, r, a, b)
        C = mj.mjtGeom.mjGEOM_SPHERE; R, p = w.at_slide(s.kind, (s.Q[k][0], s.Q[k][1] if s.off == 2 else 0.)); H = s.H
        if hose.TURNS:                                                    # winds round the roller ring as J1 turns, then straight into the bent tube
            j = s.Q[k][s.off]; u = np.radians(149) + (j - np.radians(149)) * np.linspace(0, 1, 13); W = np.c_[.209 * np.cos(u), .209 * np.sin(u), 0 * u - .228]; W = np.r_[W, [W[-1] + .075 * np.array([np.sin(j), -np.cos(j), 0])]] @ R.T + p
            for a, b in zip(W, W[1:]): rod(a, b, hose.R_HOSE, (.06, .06, .07, 1))
        for a, b in zip(H, H[1:]): rod(a, b, hose.R_HOSE, (.06, .06, .07, 1))
        for P, r, col in s.lines:                                         # belts, cable chains, the overhead hose loop
            for a, b in zip(P, P[1:]): rod(a, b, r, col)
        t = s.tag[k]
        if t in ("scan", "look"):
            import see
            o, dd, ff, _ = see.laser_frame(s.Q[k][s.off:], R, p); ends = []
            for q in np.radians(np.linspace(-21, 21, 15) if t == "scan" else np.linspace(-38, 38, 9)):
                v = np.cos(q) * dd + np.sin(q) * ff; g = np.zeros(1, np.int32)
                h = mj.mj_ray(s.m, s.d, o, v, None, 1, s.tool, g) if t == "scan" else -1   # the laser stops where it hits steel
                ends.append(o + v * (h if 0 < h < .135 else .135 if t == "scan" else .38))
                rod(o, ends[-1], .0005 if t == "scan" else .0008, (1, .1, .1, .45) if t == "scan" else (.55, .75, 1, .3), 1)
            if t == "scan":                                                # the bright red line the camera reads
                for a, b in zip(ends, ends[1:]): rod(a, b, .0011, (1, .15, .1, 1), 1)
            elif k % 50 < 6:                                               # camera flash, once a second
                put(C, [.018] * 3, o, (1, 1, 1, 1), 1); put(C, [.06] * 3, o, (.85, .92, 1, .3), 1)
        for x in s.bead: put(C, [.0024] * 3, s.R @ x + s.p, (.8, .62, .3, 1), .15)
        if t.startswith("weld"): x = s.d.xpos[s.tip]; put(C, [.005] * 3, x, (1, .95, .8, 1), 1); put(C, [.012] * 3, x, (1, .75, .3, .35), 1)
def pack(key):
    """Job recording + hose physics -> one small file for the viewer (every 20 ms). A second setup follows after the operator's pause."""
    Q, T, H, S = [], [], [], []; kind = key
    for no in ("", "_2"):
        if not os.path.exists(f"assets/run_{kind}{no}.pkl") or (no and not kind.startswith("mobile")): continue
        D = pickle.load(open(f"assets/run_{kind}{no}.pkl", "rb")); h = np.load(f"assets/hose_{kind}{no}.npy"); n = min(len(h), len(D["Q"][::10])); tag = [str(x) for x in D["tag"][::10][:n]]
        if no: m = 250; Q.append(np.repeat(Q[-1][-1:], m, 0)); H.append(np.repeat(H[-1][-1:], m, 0)); T += ["turn"] * m; S.append((len(T) - m // 2, D["R"], D["p"]))
        else: S.append((0, D["R"], D["p"]))
        Q.append(D["Q"][::10][:n]); H.append(h[:n]); T += tag
    Q, H = np.concatenate(Q).astype(np.float32), np.concatenate(H).astype(np.float32); R, p = S[0][1:]
    pickle.dump(dict(Q=Q, tag=T, hose=H, setups=S, R=R, p=p, shapes=D["shapes"], clamps=D["clamps"]), open(f"assets/play_{kind}.pkl", "wb")); print(kind, len(Q) * .02, "s,", sum(t.startswith("weld") for t in T) * .02, "s of welding, setups", len(S))
if __name__ == "__main__":
    import sys
    for k in sys.argv[1:]: pack(k)
