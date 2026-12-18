"""Flux perception. Nothing here may read the part's true position except the simulated sensors themselves.
1. Depth camera on the arm, a few pictures along the slide -> part position.   2. Line laser on the arm -> where each seam really is."""
import os; os.environ.setdefault("MUJOCO_GL", "egl")
import numpy as np, mujoco as mj, weld as w, kin, ik, hose, fcl, part
from scipy.optimize import least_squares
from scipy.ndimage import gaussian_filter
from scipy.spatial.transform import Rotation as Rn
CW, CH, FOVY = 848, 480, 58.                                            # small depth camera in the seam head
VIEWS = dict(mobile=[((x, 0.), y) for y, o in ((.10, 1), (.26, -1)) for x in (-.36 * o, 0., .36 * o)], overhead=[((x, y), 0.) for y, o in ((-.2, 1), (.2, -1)) for x in (-.36 * o, 0., .36 * o)])   # slide position, spot on the table
def look(kind, yt):
    """An arm pose the arm can move to, with the seam head about 35 cm above the table, looking down (tipped a little if straight down is not possible). Nearest to the parked pose first."""
    pl = w.Planner(kind, np.eye(3), np.array([0, 0, 0.]), []); C = []
    for tilt in (0, 12, -12, 22, -22):
        l = np.radians(tilt)
        for h in (.30, .34, .26, .38, .42):
            for tx in (0, .1, -.1, .2, -.2): C += [q for q in ik.ik(pl.Rb.T @ (np.array([tx, yt + h * np.tan(l), .85 + h]) - pl.pb), pl.Rb.T @ np.array([0, -np.sin(l), -np.cos(l)]), 36)[:, :6] if pl.free(q)]
    for q in sorted(C, key=lambda q: np.abs(q - w.HOME)[1:5].max())[:12]:
        if pl.travel(w.HOME, q, tries=800): return q
def depth(kind,m,q,sl,robot,rng):
    d=mj.MjData(m); off=m.nq-6; d.qpos[:off]=sl[:off]; d.qpos[off:]=q+robot.err(q); R0,p0=w.at_slide(kind,sl); o,dd,f,s=laser_frame(d.qpos[off:].copy(),R0,p0); Rc=np.array([f,np.cross(-dd,f),-dd]).T; o=o+dd*.004
    i=m.camera("top").id; m.cam_pos[i]=o; m.cam_quat[i]=np.roll(Rn.from_matrix(Rc).as_quat(),1); mj.mj_forward(m,d); c=mj.MjvCamera(); c.type=mj.mjtCamera.mjCAMERA_FIXED; c.fixedcamid=i; op=mj.MjvOption(); op.geomgroup[:]=1
    r=mj.Renderer(m,CH,CW); r.enable_depth_rendering(); r.update_scene(d,c,op); z=r.render().copy().astype(float); r.disable_depth_rendering(); r.update_scene(d,c,op); rgb=r.render().copy(); r.close(); z0=z.copy()
    g=np.hypot(*np.gradient(z)); z=z*(1+rng.normal(0,.002))+gaussian_filter(rng.normal(0,1,z.shape),1.5)*5.3*.0012*(z/.4)**2; z[g>.02]=np.nan; z[rng.random(z.shape)<.03]=np.nan
    o2,dd2,f2,_=laser_frame(q,R0,p0); Rb=np.array([f2,np.cross(-dd2,f2),-dd2]).T; F=CH/2/np.tan(np.radians(FOVY/2)); v,u=np.mgrid[0:CH,0:CW]; X=np.stack([(u-CW/2+.5)/F*z,-(v-CH/2+.5)/F*z,-z],-1).reshape(-1,3); X=X[np.isfinite(X[:,2])&(X[:,2]>-1)]
    return X@Rb.T+o2+dd2*.004,rgb,(Rc,o,z0,F,z)
def look_around(kind, m, robot, rng, pics=None):
    """Slide along the table and take pictures. Returns all points where the software believes them, the arm poses used and one colour picture."""
    Q = {y: look(kind, y) for _, y in VIEWS[kind]}; X, rgb = [], None
    for sl, y in VIEWS[kind]: a, rgb, cam = depth(kind, m, Q[y], sl, robot, rng); X.append(a); pics is None or pics.append((sl, Q[y], rgb, cam[-1]))
    return np.concatenate(X)[::4], [(sl, Q[y]) for sl, y in VIEWS[kind]], rgb
def find_part(kind, X, boxes, zpart, rng):
    """Fit the part drawing to the camera points. Table height is measured first, so only x, y and turn are unknown."""
    ok = (np.abs(X[:, 0]) < .58) & (X[:, 1] > (-.02 if kind == "mobile" else -.36)) & (X[:, 1] < .36) & (np.abs(X[:, 2] - .85) < .25); X = X[ok]
    T = X[np.abs(X[:, 2] - .85) < .015]
    for _ in range(4): A = np.c_[T[:, :2], np.ones(len(T))]; k = np.linalg.lstsq(A, T[:, 2], rcond=None)[0]; e = T[:, 2] - A @ k; T = T[np.abs(e) < 2.5 * e.std() + 1e-4]
    h = X[:, 2] - np.c_[X[:, :2], np.ones(len(X))] @ k; X = np.c_[X[:, :2], h][(h > .011) & (h < .17)]
    if len(X) < 150: return None
    c = np.median(X[:, :2], 0)                                           # keep the main blob
    for _ in range(5): X_ = X[np.linalg.norm(X[:, :2] - c, axis=1) < .23]; c = X_[:, :2].mean(0)
    X = X_ if len(X_) < 2500 else X_[rng.choice(len(X_), 2500, replace=False)]; best = None
    def res(v):
        cs, sn = np.cos(v[2]), np.sin(v[2]); d = X[:, :2] - v[:2]; return part.sdf(np.c_[cs * d[:, 0] + sn * d[:, 1], -sn * d[:, 0] + cs * d[:, 1], X[:, 2] - zpart], boxes)
    for a in np.arange(0, 2 * np.pi, np.pi / 12):
        r = least_squares(res, [*c, a], loss="soft_l1", f_scale=.004, max_nfev=25, x_scale=[.01, .01, .05])
        if best is None or r.cost < best.cost: best = r
    r = least_squares(res, best.x, loss="soft_l1", f_scale=.0025, x_scale=[.01, .01, .05]); return r.x, np.median(np.abs(r.fun)), len(X)
# ---- wrist laser ------------------------------------------------------------------------------------------------------
SIDE, LENS, BACK = .037, .043, .012                                      # laser is 37 mm beside the wire, lens 43 mm from the neck bend; scan 12 mm further back than welding
class Robot:
    """The real machine: small joint errors nobody knows about, play in the direct-drive wrist gears, and a slightly misplaced laser."""
    def __init__(s, rng, joint=.02, play=.0, hand=(.0002, .05)):
        s.d = np.radians(rng.normal(0, joint, 6)); s.play = np.radians(play); s.hp = rng.normal(0, hand[0], 3); s.hR = Rn.from_rotvec(np.radians(rng.normal(0, hand[1], 3))).as_matrix(); s.up = 1.
    def err(s, q):
        e = s.d.copy()
        if s.play:                                                       # gravity pushes each wrist gear to one side of its play
            F = kin.fk(q); com = {l: np.array(kin.M[l]["com"]) for l in kin.LINKS}; ms = {l: kin.M[l]["mass"] for l in kin.LINKS}
            for j in (3, 4, 5):
                (c, a), (R, p) = kin.AX[j], F[j]; C, A = R @ c + p, R @ a; tq = sum(ms[l] * np.cross(F[i][0] @ com[l] + F[i][1] - C, [0, 0, -s.up]) @ A for i, l in enumerate(kin.LINKS) if i > j)
                e[j] += .5 * s.play * np.tanh(tq / .02)
        return e
def laser_frame(q, R, p):
    """Lens position and axes in the cell: along the wire, fan direction, sideways (towards the laser)."""
    A, b = kin.fk(q)[-1]; n = np.array([-kin.WIRE[2], 0, kin.WIRE[0]]); E = np.array([kin.AX[5][0][0], kin.TIP[1], kin.G["EZ"]])
    return R @ (A @ (E + LENS * kin.WIRE + np.array([0, SIDE, 0])) + b) + p, R @ A @ kin.WIRE, R @ A @ n, R @ A @ np.array([0, 1., 0])
def scan(q, kind, slide, robot, true_part, rng, reach=.135):
    """One laser line. Rays hit the TRUE part from the TRUE arm position; the answer is expressed where the software THINKS the arm is."""
    R, p = w.at_slide(kind, slide); o, d, f, s = laser_frame(q + robot.err(q), R, p); M = np.array([f, s, d]).T @ robot.hR; o = o + M @ robot.hp; Rt, pt, boxes = true_part
    t = np.radians(np.linspace(-21, 21, 121)); D = np.cos(t)[:, None] * M[:, 2] + np.sin(t)[:, None] * M[:, 0]; hit = part.ray((o - pt) @ Rt, D @ Rt, boxes)
    r = hit + rng.normal(0, .00008, len(t)); ok = r < reach; return np.c_[np.sin(t) * r, np.cos(t) * r][ok]      # flat profile: across, away from the lens
def corner(xy, q, kind, slide, sm, frac, steel, R, p):
    """Where the seam really is at one spot: each laser point is compared with the drawing of the piece it lies on, so it also works on pipes and slanted plates.
    The two pieces' shifts, each along its own surface normal, give the new corner. Returns the place in the cell, or None if one piece is not seen well."""
    if len(xy) < 30: return None
    P0, t, n1, n2 = spot(sm, frac); X = np.array([to_cell(c, q, kind, slide) for c in xy]); X = (X - p) @ R; r = np.linalg.norm(X - P0, axis=1); X = X[(r > .0035) & (r < .024)]; h = 1e-5; off = []; S = [steel[i] for i in sm["on"]]; D = np.abs([part.sdf(X, [g]) for g in S])
    for k, (g, n) in enumerate(zip(S, (n1, n2))):
        Y = X[(D[k] < D[1 - k]) & (D[k] < .0045)]
        if len(Y) < 10: return None
        N = np.array([(part.sdf(Y + h * e, [g]) - part.sdf(Y - h * e, [g])) / (2 * h) for e in np.eye(3)]).T; v = part.sdf(Y, [g]); w_ = N @ n > .5
        if w_.sum() < 10: return None
        d = np.linalg.lstsq(N[w_], v[w_], rcond=.25)[0]
        if np.abs(v[w_] - N[w_] @ d).max() > .0010: return None
        off.append(d @ n)
    K = np.array([n1, n2, t]); return R @ (P0 + np.linalg.solve(K, [*off, 0.])) + p
def to_cell(xy, q, kind, slide): R, p = w.at_slide(kind, slide); o, d, f, s = laser_frame(q, R, p); return o + xy[0] * f + xy[1] * d
def spot(sm, f): return [x[0] for x in part.at(sm, f)]                     # one place on a seam: position, direction, the two surface normals
def places(sm):
    """Where to scan: three spots on a curve, two on a straight seam, away from inside corners."""
    if sm["kind"] == "curve": return (.17, .5, .83)
    L = part.length(sm); e = [min(.030 / L, .42) if x is not None else .12 for x in sm["wall"]]; return (e[0], 1 - e[1])
def scan_poses(pl, sm, frac, R, p):
    """Arm poses that put the laser on one spot of a seam, line roughly square to it."""
    P, t, n1, n2 = spot(sm, frac); P, tw = R @ P + p, R @ t; out = []
    for lean in (45, 36, 54):
        l = np.radians(lean); W = pl.Rb.T @ R @ -part.unit(np.sin(l) * n1 + np.cos(l) * n2); T_ = pl.Rb.T @ tw; e1 = np.cross(W, [0.02, 0, 1.]); e1 /= np.linalg.norm(e1); e2 = np.cross(W, e1)
        ph0 = None
        for ph in np.arange(0, 2 * np.pi, np.pi / 18):
            K = np.cross(W, [0, 0, 1.]); E1 = np.array([1., 0, 0]) if np.linalg.norm(K) < 1e-6 else K / np.linalg.norm(K); E2 = np.cross(W, E1)             # same convention as ik.py
            ax = (W + np.cos(ph) * E1 + np.sin(ph) * E2) / np.sqrt(2); y = np.cross(W, ax); y /= np.linalg.norm(y)      # y: from the wire towards the laser
            if abs(y @ T_) < .80: continue
            Q = ik.ik(pl.Rb.T @ (P - pl.pb) - SIDE * y - BACK * W, W, phis=[ph]); out += [q[:6] for q in Q if pl.free(q[:6])]
        if len(out) > 10: break
    return out
def scan_job(kind, R, p, seams, steel, boxes, robot, true_part, rng, log=print, hang=None, tries=None):
    """Plan and run the scan. Returns {(seam, place): measured corner in the cell}, the stops used and the spots nobody could see."""
    left = {(i, f) for i, sm in enumerate(seams) for f in places(sm)}; got, stops = {}, []
    for sl in w.spots(kind, p):
        if not left: break
        pl = w.Planner(kind, R, p, boxes, sl); q, segs = w.HOME, []
        if not pl.free(q): continue
        C = {k: scan_poses(pl, seams[k[0]], k[1], R, p) for k in left}
        while True:
            done = None
            for _, k, i in sorted((np.abs((x - q) / w.VMAX).max(), k, i) for k in C for i, x in enumerate(C[k]))[:40]:
                x = C[k][i]; W = pl.travel(q, x, tries=80)
                if not W: C[k][i] = np.full(6, 99.); continue            # do not keep trying the same blocked pose
                if hang and hang.force(x, sl)[0] > .5: C[k][i] = np.full(6, 99.); continue      # the hose would lie on the part
                xy = scan(x, kind, sl, robot, true_part, rng); c = corner(xy, x, kind, sl, seams[k[0]], k[1], steel, R, p)
                if tries is not None: tries.append((seams[k[0]]["name"], k[1], sl, x.copy(), xy, c))
                if c is None: C[k][i] = np.full(6, 99.); continue
                got[k] = c; segs += [("scan-move", W), ("scan", x)]; q = x; done = k; break
            if done is None: break
            del C[done]; left.discard(done)
        if segs:
            h = pl.travel(q, w.HOME)
            if h is None: h = [w.HOME] + [x for s in segs if s[0] == "scan-move" for x in s[1][1:]]; h = h[::-1]
            stops.append((sl, segs + [("scan-move", h)]))
    return got, stops, left
def settle(seams, got, R, p, make):
    """Where each piece really sits (its tack offsets) and how far the whole part seems shifted, fitted to all laser points. Returns the redrawn seams and steel: a pipe tacked off-centre gets a different saddle curve, not just a shifted one."""
    M = {k: (np.array(x) - p) @ R for k, x in got.items()}
    def off(v):
        N = {s["name"]: s for s in make(v[:4])[2]}; r = [v[:4] / .005, v[4:] / .001]
        for (i, f), x in M.items(): P0, t, _, _ = spot(N[seams[i]["name"]], f); d = x - P0 - v[4:]; r.append((d - (d @ t) * t) / .00035)
        return np.concatenate(r)
    v = least_squares(off, np.zeros(7), bounds=(-.004, .004), x_scale=.001, loss="soft_l1").x; steel, _, S = make(v[:4]); N = {s["name"]: s for s in S}
    return [dict(N[s["name"]], **{k: N[s["name"]][k] + v[4:] for k in ("a", "b", "P") if k in N[s["name"]]}) for s in seams], [(np.array(sh[0]) + v[4:], *sh[1:]) for sh in steel]
def correct(seams, got, R, p):
    """Bend each drawn seam onto what the laser measured (all in the part's frame)."""
    out = []; M = {k: (np.array(x) - p) @ R for k, x in got.items()}
    shift = {}
    for body in {sm["body"] for sm in seams if sm["kind"] == "curve"}:     # all curved seams of one piece move together: its shape is known, only its place is not
        A, B = [], []
        for (i, f), x in M.items():
            if seams[i].get("body") == body: P0, t, _, _ = spot(seams[i], f); K = np.eye(3) - np.outer(t, t); A.append(K); B.append(K @ (x - P0))
        if len(A) >= 2 and np.linalg.matrix_rank(np.concatenate(A), tol=.3) == 3: shift[body] = np.linalg.lstsq(np.concatenate(A), np.concatenate(B), rcond=None)[0]
    for i, sm in enumerate(seams):
        if sm["kind"] == "curve":
            if sm["body"] in shift: out.append(dict(sm, P=sm["P"] + shift[sm["body"]]))
            continue
        f = [f for f in places(sm) if (i, f) in M]
        if not f: continue
        P0, t, _, _ = spot(sm, 0); L = np.linalg.norm(sm["b"] - sm["a"]); E = [(lambda d: d - (d @ t) * t)(M[i, g] - spot(sm, g)[0]) for g in f]; s = (E[1] - E[0]) / (f[1] - f[0]) if len(f) > 1 else np.zeros(3)
        d = L * (f[-1] - f[0]); s = s * (.005 * d)**2 / ((.005 * d)**2 + 2 * .00035**2); E0, f0 = np.mean(E, 0), np.mean(f)      # two close spots say little about tilt: trust it by distance (0.3 deg tack tilt, 0.35 mm laser error)
        out.append(dict(sm, a=sm["a"] + E0 - f0 * s, b=sm["b"] + E0 + (1 - f0) * s))
    have = {o["name"]: (o, next(s for s in seams if s["name"] == o["name"])) for o in out}
    for new, sm in [h for h in have.values() if h[1]["kind"] != "curve"]:     # the laser sees sideways shift only: how far a seam slid along itself comes from the seam it ends at
        t = (sm["b"] - sm["a"]) / np.linalg.norm(sm["b"] - sm["a"]); slid = {}
        for n2, o2 in have.values():
            if o2 is sm or o2["kind"] == "curve" or abs((o2["b"] - o2["a"]) @ t) > .1 * np.linalg.norm(o2["b"] - o2["a"]): continue
            for e in ("a", "b"):
                for e2 in ("a", "b"):
                    if np.linalg.norm(sm[e] - o2[e2]) < .012: slid.setdefault(e, []).append((n2[e2] - o2[e2]) @ t)
        new["slid"] = {e: np.mean(v) for e, v in slid.items()}
        if sm.get("rides") and slid: new["slid"] = dict.fromkeys("ab", np.mean(list(new["slid"].values())))      # the whole piece moved
    for new, sm in have.values():
        t = sm["kind"] != "curve" and (sm["b"] - sm["a"]) / np.linalg.norm(sm["b"] - sm["a"])
        for e, v in new.pop("slid", {}).items(): new[e] = new[e] + v * t
    for sm in seams:                                                     # a corner the laser could not see lies where two measured seams meet
        if sm["name"] in have or sm["kind"] == "curve": continue
        A, B = [], []
        for new, old in have.values():
            if old["kind"] == "curve": continue
            for e in ("a", "b"):
                if min(np.linalg.norm(old[e] - sm["a"]), np.linalg.norm(old[e] - sm["b"])) < .03: t = old["b"] - old["a"]; t = t / np.linalg.norm(t); K = np.eye(3) - np.outer(t, t); A.append(K); B.append(K @ (new[e] - old[e]))
        if len(A) > 1 and np.linalg.matrix_rank(np.concatenate(A), tol=.1) == 3: d = np.linalg.lstsq(np.concatenate(A), np.concatenate(B), rcond=None)[0]; out.append(dict(sm, a=sm["a"] + d, b=sm["b"] + d))
    return out
