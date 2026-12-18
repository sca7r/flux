"""Torch cable as a real hose: a chain of short rods with weight, bending stiffness and contact, dragged along by the recorded arm motion."""
import numpy as np, mujoco as mj, pickle, kin, weld as w, sys, part, hose
from scipy.spatial.transform import Rotation as Rn
EI, GJ, KGM, RAD, DS = .25, .2, .4, .009, .030                          # bending and twist stiffness (N.m2) are estimates for a MB15 air-cooled cable
NO = sys.argv[3] if len(sys.argv) > 3 and sys.argv[0].endswith("cable.py") else ""                                     # "_2": second setup of the same job
NOHIT = ("Seam_head", "Torch_clamp", "MIG_torch", "Cable", "Wire", "J6_Housing", "J6_B", "J6_Pulley", "flange", "Torch_")
def quat_z(d):
    """Rotation taking +Z onto d, as a MuJoCo quaternion."""
    d = d / np.linalg.norm(d); v = np.cross([0, 0, 1.], d); c = d[2]
    return np.roll((Rn.from_rotvec([np.pi, 0, 0]) if c < -.999999 else Rn.from_matrix(np.eye(3) + (K := np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])) + K @ K / (1 + c))).as_quat(), 1)
def base_spec(kind, D):
    """Robot cell with solid arm parts the cable can touch."""
    sp = w.model(kind, D["R"], D["p"], D["shapes"], D["clamps"], compiled=False); sp.option.timestep = .001; sp.option.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST; sp.option.cone = mj.mjtCone.mjCONE_ELLIPTIC
    hit = pickle.load(open("assets/hit.pkl", "rb")); names = dict(zip(kin.LINKS, ["arm_base"] + kin.LINKS[1:])); org = dict(zip(kin.LINKS, [np.zeros(3)] + [c for c, _ in kin.AX]))
    for l in kin.LINKS:
        b = sp.body(names[l])
        for n, (v, f) in hit[l].items():
            if any(k in n for k in NOHIT) or "Cable" in n or "Motor" in n and l == "base": continue
            if n == "Pedestal_tee":                                      # an L shape: two pipes, not one solid block
                for ft in ([0, 0, -.201, 0, 0, 0], [0, -.057, 0, 0, .060, 0]): b.add_geom(name=f"c_{l}_{n}{ft[1]}", type=mj.mjtGeom.mjGEOM_CYLINDER, fromto=ft, size=[.057, 0, 0], contype=1, conaffinity=2, group=3, density=0, friction=[.3, .005, .0001])
                continue
            m = sp.add_mesh(name=f"h_{l}_{n}"); m.uservert = (np.asarray(v) - org[l]).ravel(); m.userface = np.asarray(f).ravel()
            b.add_geom(name=f"c_{l}_{n}", type=mj.mjtGeom.mjGEOM_MESH, meshname=m.name, contype=1, conaffinity=2, group=3, density=0, friction=[.3, .005, .0001], solref=[.01, 1])
    sp.body("cell").add_geom(name="c_table", type=mj.mjtGeom.mjGEOM_BOX, pos=[0, .165 if kind == "mobile" else 0, .845], size=[.6, .21 if kind == "mobile" else .375, .005], contype=1, conaffinity=2, group=3)
    P = sp.body("part")
    for i, sh in enumerate(D["shapes"] + D["clamps"]): part.mj_geom(P, sh, name=f"c_part_{i}", contype=1, conaffinity=2, group=3)
    return sp, names, org
def chain(sp, tag, root, P, rgba=(.06, .06, .07, 1), cone=None):
    """Hose along points P (given in the root body's frame), starting at the root. Straight is its relaxed shape; the curve is its starting pose."""
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]; n = max(int(round(s[-1] / DS)), 4); u = np.linspace(0, s[-1], n + 1); X = np.array([np.interp(u, s, P[:, i]) for i in range(3)]).T; L = s[-1] / n
    out, pose, R0 = [], {}, np.eye(3); b = root
    for i in range(n):
        q = quat_z(R0.T @ (X[i + 1] - X[i])); q0 = np.array([1., 0, 0, 0])
        if i == 0: q0 = quat_z(cone[0]) if cone else q; q = quat_z(Rn.from_quat(np.roll(q0, -1)).as_matrix().T @ (X[1] - X[0]))    # the joint's own zero is the ring's axis
        c = b.add_body(name=f"{tag}{i}", pos=X[0] if i == 0 else [0, 0, L], quat=q0); R0 = R0 @ Rn.from_quat(np.roll(q0, -1)).as_matrix() @ Rn.from_quat(np.roll(q, -1)).as_matrix()
        j = c.add_joint(name=f"{tag}j{i}", type=mj.mjtJoint.mjJNT_BALL, stiffness=[0 if i == 0 else EI / L, 0, 0], damping=[.03, 0, 0], armature=.0004); pose[j.name] = q
        if i == 0 and cone: j.limited, j.range = True, [0, np.radians(cone[1])]
        c.add_geom(name=f"{tag}g{i}", type=mj.mjtGeom.mjGEOM_CAPSULE, fromto=[0, 0, 0, 0, 0, L], size=[RAD, 0, 0], mass=KGM * L, rgba=rgba, contype=2, conaffinity=1, group=0, friction=[.3, .005, .0001]); out.append(c); b = c
    return out, L, pose
def to_body(D, kind, names, org, q0, link, X):
    """Points in the drawing frame of the posed arm (arm frame) -> frame of the link's body at joint angles q0."""
    F = kin.fk(q0)[kin.LINKS.index(link)]; return (X - F[1]) @ F[0] - org[link]
def play(kind, build, every=1, speed=1., film=None, t_end=None):
    """Drag the hose through a recorded job. `build(spec, ...)` adds the hose. Returns peak loads."""
    D = pickle.load(open(f"assets/run_{kind}{NO}.pkl", "rb")); T, S, tag = D["Q"][:, -6:], np.c_[D["Q"][:, :-6], np.zeros(len(D["Q"]))][:, :2], np.array(D["tag"]); w.use(kind); sp, names, org = base_spec(kind, D); info = build(sp, names, org, T[0], kind); m = sp.compile(); d = mj.MjData(m)
    jn = ([m.joint("slide_x").id] + ([m.joint("slide_y").id] if kind == "overhead" else [])) + [m.joint(f"J{i}").id for i in range(1, 7)]; qa, va = m.jnt_qposadr[jn], m.jnt_dofadr[jn]; off = len(jn) - 6
    A = np.c_[S[:, :off], T]; V = np.gradient(A, .002, axis=0); d.qpos[qa] = A[0]
    for j, q in info["pose"].items(): d.qpos[m.joint(j).qposadr[0]:][:4] = q
    mj.mj_forward(m, d)
    arm = np.array([m.geom(i).name.startswith("c_") for i in range(m.ngeom)]); part = np.array([m.geom(i).name.startswith(("c_part", "c_table")) for i in range(m.ngeom)]); hs = np.array([m.body(i).name.startswith("h_") for i in range(m.nbody)])
    shapes, deep = [], []; IDS = [np.array([m.body(b).id for b in ch]) for ch in info["chains"]]; log = []; f = np.zeros(6); sub = int(round(.002 / m.opt.timestep)); bad = 0
    for k in range(-500, len(T) if t_end is None else int(t_end / .002)):                          # one second to settle first
        a, v = A[max(k, 0)], V[max(k, 0)] * (k >= 0)
        for s in range(sub): d.qpos[qa] = a + v * s * m.opt.timestep; d.qvel[va] = v; mj.mj_step(m, d)
        if not np.isfinite(d.qpos).all() or np.abs(d.qvel).max() > 500: return dict(error="unstable at %.1f s (%s)" % (k * .002, tag[max(k, 0)]))
        if k >= 0 and k % 10 == 0:
            mj.mj_rnePostConstraint(m, d); fa = fp = 0.
            for c in range(d.ncon):
                g = d.contact[c].geom; mj.mj_contactForce(m, d, c, f); n = abs(f[0])
                if part[g[0]] or part[g[1]]: fp = max(fp, n)
                else: fa = max(fa, n)
            pull = max(np.linalg.norm(d.cfrc_int[m.body(b).id][3:]) for b in info["torch"]); bend = []
            for ch, ds in zip(info["chains"], info["L"]):
                z = np.array([d.xmat[m.body(b).id].reshape(3, 3)[:, 2] for b in ch]); ang = np.arccos(np.clip((z[1:] * z[:-1]).sum(1), -1, 1)); bend.append(ds / max(ang.max(), 1e-6))
            X = np.concatenate([np.r_[d.xpos[ids], (d.xpos[ids[-1]] + d.xmat[ids[-1]].reshape(3, 3)[:, 2] * ds)[None]] for ids, ds in zip(IDS, info["L"])]); shapes.append(X.astype(np.float32)); worst = max(((d.contact[c_].dist, m.geom(d.contact[c_].geom[0]).name, m.geom(d.contact[c_].geom[1]).name) for c_ in range(d.ncon) if d.contact[c_].dist < -.002), default=None); deep.append(worst)
            log.append((k * .002, fa, fp, pull, min(bend), bend[0], *[d.qpos[m.joint(j).qposadr[0]] for j in info.get("slides", [])]))
        if film and k >= 0: film(k, m, d, tag)
    L = np.array(log); tg = tag[(L[:, 0] / .002).astype(int)]; wd = np.array([t.startswith("weld") for t in tg]); r = dict(arm_N=L[:, 1].max(), arm_time=100 * (L[:, 1] > .5).mean(), part_N=L[:, 2].max(), part_time=100 * (L[:, 2] > .5).mean(), pull_N=L[:, 3].max(), pull_weld=L[wd, 3].max(initial=0), bend_mm=1e3 * L[:, 4].min(), bend_weld=1e3 * L[wd, 4].min(initial=9))
    if L.shape[1] > 6: r["slide_mm"] = (1e3 * L[:, 6:].min(0)).round().tolist() + (1e3 * L[:, 6:].max(0)).round().tolist()
    from collections import Counter; r["touches"] = Counter(str(x[1:]) for x in deep if x).most_common(4)
    return {k: round(float(v), 1) if np.ndim(v) == 0 else v for k, v in r.items()}, L, tg, np.array(shapes)
def start(q):
    """The bending part of the hose, cut from the drawn curve: from the wrist to where it is pulled straight."""
    P, _, D = hose.curve(q); s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]; L = min(hose.FREE, s[-1] - .03); u = np.linspace(0, L, 30); X = np.array([np.interp(u, s, P[:, i]) for i in range(3)]).T
    return X[0] + (X - X[0]) * (hose.FREE / L)                           # shortcut: if the wrist is closer to the guide than FREE, the start shape is stretched a little and settles by itself; solve for the true curve if play() reports "unstable" at the start
def layout(sp, names, org, q0, kind):
    """Wrist -> bending hose -> spring balancer pulling towards the roller guide above."""
    ch, L, pose = chain(sp, "h_t", sp.body("tool"), to_body(None, kind, names, org, q0, "tool", start(q0)), cone=(-hose.TORCH[1], 22))
    ch[-1].add_site(name="end", pos=[0, 0, L]); g = "shoulder" if hose.TURNS else "base"; sp.body(names[g]).add_site(name="guide", pos=hose.GUIDE - org[g]); t = sp.add_tendon(name="balancer"); t.wrap_site("end"); t.wrap_site("guide"); t.stiffness, t.damping, t.springlength = [0, 0, 0], [3., 0, 0], [0, 0]
    a = sp.add_actuator(name="pull", target="balancer", trntype=mj.mjtTrn.mjTRN_TENDON); a.gainprm[0] = 0; a.biastype = mj.mjtBias.mjBIAS_AFFINE; a.biasprm[0] = -hose.PULL
    return dict(L=[L], torch=[ch[0].name], chains=[[x.name for x in ch]], pose=pose)
def joints(X0, n, L, first):
    """Joint turns that bend a straight chain along the points X0 (first: the first joint's own zero rotation)."""
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(X0, axis=0), axis=1))]; u = np.linspace(0, s[-1], n + 1); X = np.array([np.interp(u, s, X0[:, i]) for i in range(3)]).T; R0, out = first, []
    for i in range(n): q = quat_z(R0.T @ (X[i + 1] - X[i])); R0 = R0 @ Rn.from_quat(np.roll(q, -1)).as_matrix(); out.append(q)
    return np.concatenate(out)
class Rehearsal:
    """Lets the real hose hang at a planned arm pose and feels whether it lies on the part, the table or is squeezed."""
    def __init__(s, kind, R, p, shapes, clamps):
        s.kind = kind; sp, s.names, s.org = base_spec(kind, dict(R=R, p=p, shapes=shapes, clamps=clamps)); s.info = layout(sp, s.names, s.org, w.HOME, kind); s.m = m = sp.compile(); s.d = mj.MjData(m); s.off = 2 if kind == "overhead" else 1; s.memo = {}
        jn = [m.joint(n).id for n in ["slide_x", "slide_y"][:s.off] + [f"J{i}" for i in range(1, 7)]]; s.qa, s.va = m.jnt_qposadr[jn], m.jnt_dofadr[jn]; mj.mj_resetData(m, s.d); s.d.qpos[s.qa[s.off:]] = w.HOME
        for j, q in s.info["pose"].items(): s.d.qpos[m.joint(j).qposadr[0]:][:4] = q
        s.q0 = s.d.qpos.copy(); c = s.info["chains"][0]; s.ch = (m.joint("h_tj0").qposadr[0], len(c), m.body(c[0]).id)
        s.solid = np.array([m.geom(i).name.startswith(("c_part", "c_table")) for i in range(m.ngeom)])
    def force(s, q, slide, t=.5):
        """Hardest push of the settled hose on the part or table, and on anything, in newtons."""
        k = tuple(np.round([*q, *slide], 3))
        if k in s.memo: return s.memo[k]
        m, d = s.m, s.d; d.qpos[:] = s.q0; d.qvel[:] = 0; d.qacc_warmstart[:] = 0; d.qpos[s.qa] = np.r_[slide[:s.off], q]; mj.mj_kinematics(m, d); I = Rn.identity().as_matrix()
        adr, n, b = s.ch; d.qpos[adr:adr + 4 * n] = joints(to_body(None, s.kind, s.names, s.org, q, "tool", start(q)), n, 0, Rn.from_quat(np.roll(m.body_quat[b], -1)).as_matrix())
        A = np.r_[slide[:s.off], q]; N = int(t / m.opt.timestep); f = np.zeros(6); part_, all_ = [], []
        for i in range(N):
            d.qpos[s.qa] = A; d.qvel[s.va] = 0; mj.mj_step(m, d); d.qvel[:] *= .995
            if i > N - 60 and i % 10 == 0:
                a = b = 0.
                for c in range(d.ncon): mj.mj_contactForce(m, d, c, f); g = d.contact[c].geom; b = max(b, abs(f[0])); a = max(a, abs(f[0])) if s.solid[g[0]] or s.solid[g[1]] else a
                part_.append(a); all_.append(b)
        s.memo[k] = r = (float(np.mean(part_)), float(np.mean(all_))) if np.isfinite(d.qpos).all() else (1e3, 1e3); return r
if __name__ == "__main__":
    import time
    t = time.time(); kind = sys.argv[1]; r = play(kind, layout, t_end=float(sys.argv[2]) if len(sys.argv) > 2 and float(sys.argv[2]) else None)
    if isinstance(r, dict): print(kind, r); sys.exit(1)                       # unstable: nothing saved, so nothing may be packed
    else: print(kind, r[0], "%.0f s" % (time.time() - t)); len(sys.argv) == 3 or (np.save(f"assets/hose_{kind}{NO}.npy", r[3]), np.save(f"assets/log_{kind}{NO}.npy", r[1]), np.save(f"assets/tg_{kind}{NO}.npy", r[2]))
