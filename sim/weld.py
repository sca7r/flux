"""Flux weld software, step 1: seam list in -> collision-free arm motion out -> run in MuJoCo with real motor limits.
No arm pose is written by hand: every joint angle comes from the seam list and the part's measured position."""
from scipy.interpolate import CubicSpline
import part
import numpy as np, fcl, pickle, mujoco as mj, trimesh, kin, ik, hose, sys, json, moving
from scipy.spatial.transform import Rotation as Rn
CELLS = pickle.load(open("assets/cells.pkl", "rb")); MOV = ["upper", "fore", "wrist", "wrist2", "tool"]
BASE = dict(mobile=(Rn.from_euler("z", 90, degrees=True).as_matrix(), np.array([0, -.18, 1.17])),
            overhead=(Rn.from_euler("x", 180, degrees=True).as_matrix(), np.array([0, 0, 1.40])))
VMAX = np.array([1.5, 1.2, 1.5, 2.5, 2.5, 2.5]) * .6                     # travel moves at 60% speed
AMAX = np.array([2.5, 1.5, 3.0, 5., 6., 6.])                             # rad/s2, gentle enough for the motors and the swinging cable
ANGLES = [(45, 8, 25), (45, -8, 25), (45, 8, 35), (45, -8, 35), (52, 0, 25), (38, 0, 25)]      # torch lean, push/drag, and lean away from the end wall near an inside corner: 25 keeps the nozzle over 2 mm from all three plates
WELD_V, STEP = .006, .005                                                # 6 mm/s welding, a planned point every 5 mm
PREFLOW = .6                                                             # s, gas on and arm settling before the arc
HOVER = .05                                                              # back off along the wire before travelling

RISER = ((0, 0, -.0251), (.22, .12, .0498))                              # 50 mm blocks under the part on the table rig
def at_slide(kind, slide): return BASE[kind][0], BASE[kind][1] + np.array([slide[0], slide[1], 0])
LC = [(kin.M[l]["mass"] * 9.81, np.array(kin.M[l]["com"])) for l in kin.LINKS]
def holding(q, up, share=(.85, .85)):
    """Shoulder and elbow motors must hold the arm, torch and cable with 15 % to spare."""
    F = kin.fk(q); G = [(mg, F[i][0] @ c + F[i][1]) for i, (mg, c) in enumerate(LC)]; T = F[-1][0] @ hose.TORCH[0] + F[-1][1]; f = hose.guide(F) - T; f = f / np.linalg.norm(f) * hose.PULL      # the balancer pulls on the wrist
    for j, lim, sh in ((1, 40., share[0]), (2, 19., share[1])):
        c, a = kin.AX[j]; C, A = F[j][0] @ c + F[j][1], F[j][0] @ a
        if abs(sum(mg * np.cross(A, g - C)[2] for mg, g in G[j + 1:]) - up * np.cross(T - C, f) @ A) > lim * sh: return False
    return True
REACH = dict(mobile=.43, overhead=.42)                                   # slide travel along X; overhead also moves .20 in Y
class Planner:
    def __init__(s, kind, part_R, part_p, boxes, slide=(0., 0.), hang=None):
        s.hang, s.slide, s.touch = hang, slide, False                    # hang: rehearsal with the real hose; touch: only look for contact, ignore comfort limits
        s.kind, (s.Rb, s.pb) = kind, at_slide(kind, slide); s.A = kin.Arm(); s.ob = fcl.DynamicAABBTreeCollisionManager(); s.keep = []
        T = fcl.Transform(s.Rb.T, -s.Rb.T @ s.pb)                         # everything is checked in the arm's own frame
        for grp, g in CELLS[kind].items():
            if grp == "shoulder": continue                               # moves with the arm
            off = np.array([0 if grp == "cell" else slide[0], slide[1] if kind == "overhead" and grp == "carriage" else 0, 0])
            for n, (v, f) in g.items(): s.keep.append(fcl.CollisionObject(kin.bvh(v + off, f), T))
        for sh in boxes: s.keep.append(part.fcl_obj(sh, s.Rb.T @ part_R, s.Rb.T @ (part_p - s.pb)))
        s.wire = fcl.CollisionObject(fcl.Capsule(.0008, .013)); s.ob.registerObjects(s.keep); s.ob.setup()
        s.far = fcl.DynamicAABBTreeCollisionManager(); s.keep2 = [part.fcl_obj(sh, s.Rb.T @ part_R, s.Rb.T @ (part_p - s.pb)) for sh in part.grow(boxes, .001)]      # travel keeps 1 mm more away from the part than welding does
        if s.keep2: s.far.registerObjects(s.keep2); s.far.setup()
        s.n = 0; s.memo = {}
    def free(s, q, mode="travel"):
        """Arm, torch, wire and cable clear of the cell, the part and each other.
        travel: everything is checked. near: the wire may touch, it is on its way to the seam. weld: as near, and the cable must bend gently because wire is feeding."""
        k = tuple(np.round(q, 5)) + (mode,)
        if k not in s.memo:
            s.n += 1; ok = s.touch or (q >= ik.LIM[:, 0]).all() and (q <= ik.LIM[:, 1]).all(); F = kin.fk(q)
            if ok and not s.touch: ok = holding(q, -1. if s.kind == "overhead" else 1.)
            if ok: s.A.place(q); ok = s.A.pairs(1) is None
            hits = lambda m, o: (d := fcl.CollisionData(), m.collide(o, d, fcl.defaultCollisionCallback))[0].result.is_collision
            ok = ok and not any(hits(s.A.man[l], s.ob) for l in MOV) and (mode != "travel" or s.touch or not any(hits(s.A.man[l], s.far) for l in MOV))
            if ok and mode == "travel":
                R, p = F[-1]; w_ = R @ kin.WIRE; x = np.cross(w_, [.31, .52, .8]); x /= np.linalg.norm(x); s.wire.setTransform(fcl.Transform(np.array([x, np.cross(w_, x), w_]).T, R @ kin.TIP + p - .0065 * w_)); ok = not hits(s.ob, s.wire)
            if ok and not s.touch:                                       # the hose must run clear up to its guide, with a gentle bend
                P, r, D = hose.curve(q, F); ok = r > (hose.R_MIN if mode == "weld" else hose.R_MOVE) and D > .12 and hose.leaves(P, F) and not any(hits(m, o) for o in hose.capsules(P, .014) for m in [s.A.man[l] for l in kin.LINKS[:-1]] + [s.ob])
            s.memo[k] = ok
        return s.memo[k]
    def line(s, a, b, step=.012, mode="travel"):
        n = int(np.ceil(np.abs(b - a).max() / step)) + 1; return all(s.free(a + (b - a) * t, mode) for t in np.linspace(0, 1, n))
    def seam(s, P, W, hov):
        """Cheapest smooth chain of joint solutions along the seam (dynamic programming), with room to back off at both ends."""
        Q = [ik.ik(s.Rb.T @ (p - s.pb), s.Rb.T @ w, 24)[:, :6] for p, w in zip(P, W)]
        def ends(k):                                                     # solutions that can also back off safely
            out = []
            for q in Q[k]:
                H = ik.ik(s.Rb.T @ (hov[k] - s.pb), s.Rb.T @ W[k], 36)[:, :6]
                if len(H) and s.free(q, "weld"):
                    h = H[np.abs(H - q).max(1).argmin()]
                    if np.abs(h - q).max() < .6 and s.line(q, h, mode="near") and s.free(h): out.append((q, h))
            return out
        E0, E1 = ends(0), ends(-1)
        if not E0 or not E1: return []
        Q[0], Q[-1] = np.array([e[0] for e in E0]), np.array([e[0] for e in E1])
        cost = np.zeros(len(Q[0])); back = []
        for a, b in zip(Q, Q[1:]):
            D = np.abs(b[:, None] - a[None]).max(2); C = np.where(D < .45, (D / VMAX.max())**2, np.inf) + cost[None]; reach = C.min(1)   # only test what the last step can reach
            ok = np.array([np.isfinite(C_) and s.free(q, "weld") for q, C_ in zip(b, reach)]);
            j = C.argmin(1); cost = np.where(ok, C[np.arange(len(b)), j], np.inf); back.append(j)
            if not np.isfinite(cost).any(): return []
        out, seen = [], []
        for k in np.argsort(cost):                                       # cheapest first, keep only clearly different postures
            if not np.isfinite(cost[k]) or len(out) == 6: break
            if any(np.abs(Q[-1][k] - x).max() < .8 for x in seen): continue
            seen.append(Q[-1][k]); path = [int(k)]
            for j in back[::-1]: path.append(j[path[-1]])
            path = path[::-1]; qq = np.array([Q[i][p] for i, p in enumerate(path)]); u = np.arange(len(qq)); fine = CubicSpline(u, qq)(np.arange(0, u[-1] + .01, .25))
            if not all(s.free(x, "weld") for x in fine): continue                # also clear between the planned points
            tip = np.array([F[0] @ kin.TIP + F[1] for F in (kin.fk(x)[-1] for x in fine)]); true = CubicSpline(u, (P - s.pb) @ s.Rb)(np.arange(0, u[-1] + .01, .25))
            if np.linalg.norm(tip - true, axis=1).max() > .004: continue              # the wrist flicks through a dead spot between points
            if s.hang and any(a > .5 or b > 25 for a, b in (s.hang.force(x, s.slide) for x in (qq[0], qq[len(qq) // 2], qq[-1]))): continue   # the hose would lie on the part
            out.append((float(cost[k]), qq, E0[path[0]][1], E1[path[-1]][1]))
        return out
    def travel(s, a, b, seed=0, tries=2500):
        """Joint-space move: straight if clear, otherwise grow two search trees until they meet, then shorten."""
        if s.line(a, b): return [a, b]
        rng = np.random.default_rng(seed); T = [([a], [-1]), ([b], [-1])]; lo, hi = np.minimum(a, b) - 1.2, np.maximum(a, b) + 1.2
        for it in range(tries):
            (N, par), (N2, par2) = T; x = rng.uniform(np.maximum(ik.LIM[:, 0], lo), np.minimum(ik.LIM[:, 1], hi)) if it % 4 else N2[0]
            i = np.abs(np.array(N) - x).max(1).argmin(); grew = False
            for _ in range(8):                                           # keep going in a good direction
                d = x - N[i]; r = np.abs(d).max()
                if r < 1e-6: break
                y = N[i] + d * min(1, .2 / r)
                if not s.line(N[i], y, .05): break
                N.append(y); par.append(i); i = len(N) - 1; grew = True
            if grew:
                y = N[-1]; j = np.abs(np.array(N2) - y).max(1).argmin(); near = np.abs(N2[j] - y).max()
                if near < 1.5 and s.line(y, N2[j], .05):
                    def root(N, p, k):
                        o = []
                        while k >= 0: o.append(N[k]); k = p[k]
                        return o
                    r = root(N, par, len(N) - 1)[::-1] + root(N2, par2, j)
                    if not np.allclose(r[0], a): r = r[::-1]
                    if all(s.line(p, q) for p, q in zip(r, r[1:])): return s.shorten(r, rng)
            T.reverse()
        return None
    def shorten(s, r, rng=None):
        rng = rng or np.random.default_rng(0)
        for _ in range(80):
            if len(r) < 3: break
            u, v = sorted(rng.choice(len(r), 2, replace=False))
            if v > u + 1 and s.line(r[u], r[v]): r = r[:u+1] + r[v:]
        return r
HOVER_AT = lambda P, W: P - HOVER * W
def seam_points(sm, R, p, lean=45, push=8, flip=False, turn=0., tilt=25.):
    P, W = part.path(sm, STEP, lean, push, flip, turn, tilt)
    if "fix" in sm: P = P + (sm["fix"](P))                               # measured by the laser, in the part's frame
    P, W = P @ R.T + p, W @ R.T; return P, W, HOVER_AT(P, W)
def stop(kind, R, p, seams, boxes, slide, home, log=print, want=4, hang=None):
    """Weld as many of `seams` as possible from one slide position, starting and ending parked. Returns (segments, seams done, planner)."""
    pl = Planner(kind, R, p, boxes, slide, hang); opts = {}
    if not pl.free(home): return [], [], pl
    for i, sm in enumerate(seams):
        for lean, push, tilt in ANGLES if any(x is not None for x in sm["wall"]) else ANGLES[:2] + ANGLES[4:]:
            for f in (False, True):
                S = seam_points(sm, R, p, lean, push, f, tilt=tilt); opts.setdefault(i, []).extend((S, *r) for r in pl.seam(*S))
            if len(opts[i]) >= want: break
    link = {}                                                            # way from the parked pose to both ends of a seam, found when needed
    def hub(i, k):
        if (i, k) not in link:
            S, c, Q, h0, h1 = opts[i][k]; w0 = pl.travel(home, h0, tries=300); w1 = w0 and pl.travel(home, h1, tries=300); link[i, k] = (w0, w1) if w0 and w1 else None
        return link[i, k]
    q, at, todo, segs, done = home, None, {i for i in opts if opts[i]}, [], []
    while todo:                                                          # nearest seam next
        way = None
        for _, i, k in sorted((np.abs((o[3] - q) / VMAX).max(), i, k) for i in todo for k, o in enumerate(opts[i])):
            S, c, Q, h0, h1 = opts[i][k]
            if pl.line(q, h0): way = [q, h0]
            elif hub(i, k): way = pl.shorten((link[at][1][::-1] if at else [home]) + link[i, k][0][1:])
            if way and not hub(i, k): way = None                         # never go where there is no way back
            if way and hang and any(a > 20 or b > 100 for u, v in zip(way, way[1:]) for t in np.linspace(0, 1, max(int(np.abs(v - u).max() / .4), 1) + 1)[1:] for a, b in [hang.force(u + (v - u) * t, slide, .25)]): way = None      # the hose would be dragged over the part or squeezed
            if way: break
        if way is None: break
        segs += [("move", way), ("in", [h0, Q[0]]), ("weld:" + seams[i]["name"], Q, S[0], S[1]), ("out", [Q[-1], h1])]; q, at = h1, (i, k); todo.remove(i); done.append(i)
    if done: segs.append(("move", pl.shorten(link[at][1][::-1])))
    return segs, done, pl
# where the part's centre should sit relative to the arm's axis (world X, Y), best spot first
SPOTS = dict(mobile=[(x, None) for x in (.08, -.06, .20, -.18, .02, .14, -.12, .27, -.25, .34, -.32)], overhead=[(0., .05), (0., -.05), (.10, -.05), (-.12, .05), (.12, .10), (.05, .17), (-.10, -.10), (-.10, .27), (.10, .27), (.10, -.20), (-.10, -.20), (.20, -.12), (-.20, .12)])
def spots(kind, p):
    for x, y in SPOTS[kind]:
        s = np.array([p[0] - x, 0. if y is None else p[1] - y]); L = np.array([REACH[kind], .20 if y is not None else 0]); yield tuple(np.clip(s, -L, L))
def plan(kind, R, p, home, seams, boxes, log=print, hang=None):
    """Full job: park the slide at the best spot, weld what it can reach, move on for the rest. Returns [(slide, segments)] and the seams left over."""
    left = list(seams); out = []
    for n, (sl, want) in enumerate([(s, 4) for s in list(spots(kind, p))[:5]] + [(s, 99) for s in spots(kind, p)]):   # second round: every torch angle, and long arcs cut in two
        if n == 5: left = [y for x in left for y in (part.cut(x) if x["kind"] == "curve" else [x])]
        segs, done, pl = stop(kind, R, p, left, boxes, sl, home, log, want, hang)
        if done: out.append((sl, segs)); log("   slide", np.round(sl, 2).tolist(), "welds", [left[i]["name"] for i in done]); left = [x for i, x in enumerate(left) if i not in done]
        if not left: return out, left
    if kind == "overhead":                                               # last resort: sweep the carriage over its whole range, with arcs cut once more
        left = [y for x in left for y in (part.cut(x) if x["kind"] == "curve" else [x])]
        for sl in sorted(((a, b) for a in np.linspace(-.42, .42, 9) for b in (-.2, -.1, 0., .1, .2)), key=lambda s: np.hypot(s[0] - p[0], s[1] - p[1])):
            segs, done, pl = stop(kind, R, p, left, boxes, sl, home, log, 99, hang)
            if done: out.append((sl, segs)); log("   slide", np.round(sl, 2).tolist(), "welds", [left[i]["name"] for i in done]); left = [x for i, x in enumerate(left) if i not in done]
            if not left: break
    return out, left
def steps(kind, a, b, dt=.002):
    d = np.abs(b - a); return max(int(1.875 * (d / VMAX).max() * (3 if kind == "in" else 1) / dt), int(np.sqrt(5.8 * (d / AMAX).max()) / dt), 250)
EASE = 100                                                               # 0.2 s to get up to welding speed and to stop, so the motors never jerk on a curve
def weld_steps(P): return int(np.linalg.norm(np.diff(P, axis=0), axis=1).sum() / WELD_V / .002) + EASE
def progress(n):
    """How far along the seam at each step: speeds up, runs steadily, slows down."""
    v = np.clip(np.minimum(np.arange(n), np.arange(n)[::-1]) / EASE, 0, 1); u = np.cumsum(v); return u / u[-1]
def timeline(segs, dt=.002):
    """Smooth joint targets at the control rate. Along a seam, joint angles are re-solved at every step so the wire follows the true line."""
    T, tag = [], []
    for s in segs:
        if s[0] == "hold": n = int(s[2] / dt); T.append(np.repeat(np.array(s[1])[None], n, 0)); tag += [s[3]] * n
        elif s[0].startswith("weld"):
            n = weld_steps(s[2]); u = progress(n)
            T.append(CubicSpline(np.linspace(0, 1, len(s[1])), s[1])(u)); tag += [s[0]] * n
        else:
            for a, b in zip(s[1], s[1][1:]):
                n = steps(s[0], a, b); u = np.linspace(0, 1, n); u = 10*u**3 - 15*u**4 + 6*u**5
                T.append(a + u[:, None] * (b - a)); tag += [s[0]] * n
            if s[0] == "in": k = int(PREFLOW / dt); T.append(np.repeat(b[None], k, 0)); tag += ["preflow"] * k
    return np.concatenate(T), tag
def polish(kind, segs, T, tag):
    """Pull every weld sample exactly onto the seam line (Newton steps on position and wire direction)."""
    Rb, pb = BASE[kind]; i = 0; worst = 0
    for s in segs:
        if s[0] == "hold": i += int(s[2] / .002); continue
        if not s[0].startswith("weld"): i += sum(steps(s[0], a, b) for a, b in zip(s[1], s[1][1:])) + (int(PREFLOW / .002) if s[0] == "in" else 0); continue
        n = weld_steps(s[2]); g = np.linspace(0, 1, len(s[2])); PP, WW = CubicSpline(g, s[2]), CubicSpline(g, s[3]); run = progress(n)
        for k in range(n):
            p = Rb.T @ (PP(run[k]) - pb); w = Rb.T @ WW(run[k]); w /= np.linalg.norm(w); e1 = np.cross(w, [.3, .5, .8]); e1 /= np.linalg.norm(e1); e2 = np.cross(w, e1); q = T[i + k]
            for _ in range(2):
                F = kin.fk(q); R, t = F[-1]; tip, wi = R @ kin.TIP + t, R @ kin.WIRE; J = np.zeros((5, 6)); 
                for j, (c, a) in enumerate(kin.AX): A = F[j][0] @ a; C = F[j][0] @ c + F[j][1]; J[:3, j] = np.cross(A, tip - C); dw = np.cross(A, wi); J[3, j], J[4, j] = dw @ e1 * .2, dw @ e2 * .2
                q = q + np.linalg.pinv(J) @ np.r_[p - tip, (w - wi) @ e1 * .2, (w - wi) @ e2 * .2]
            worst = max(worst, np.abs(q - T[i + k]).max()); T[i + k] = q
        u = np.linspace(0, 1, 200); u = (10*u**3 - 15*u**4 + 6*u**5)[:, None]         # the moves before and after meet the corrected ends without a step
        T[i-200:i] += u * (T[i] - T[i-1]); T[i+n:i+n+200] += (1 - u) * (T[i+n-1] - T[i+n]); i += n
    return worst
def whole(kind, stops, start=(0., 0.)):
    """Joint and slide targets for a whole job. Returns T, slide S, tags, and per-weld (name, index range, line start, line end)."""
    T, S, tag, welds, at = [], [], [], [], np.array(start, float)
    for sl, segs in stops:
        t, g = timeline(segs); b0 = BASE[kind]; BASE[kind] = at_slide(kind, sl); polish(kind, segs, t, g); BASE[kind] = b0
        d = np.abs(np.array(sl) - at).max(); n = max(int(1.875 * d / .20 / .002), 2); u = np.linspace(0, 1, n); u = (10*u**3 - 15*u**4 + 6*u**5)[:, None]   # slide at 0.2 m/s, arm parked
        T += [np.repeat(t[:1], n, 0), t]; S += [at + u * (np.array(sl) - at), np.repeat(np.array(sl, float)[None], len(t), 0)]; o = len(tag) + n; tag += ["slide"] * n + g; at = np.array(sl, float)
        g = np.array(g)
        for s in segs:
            if s[0].startswith("weld"): k = np.where(g == s[0])[0] + o; welds.append((s[0][5:], k[0], k[-1] + 1, s[2]))
    return np.concatenate(T), np.concatenate(S), tag, welds
def model(kind, R, p, shapes, clamps, compiled=True):
    """MuJoCo scene: robot file + bracket + motors."""
    sp = mj.MjSpec.from_file(f"urdf/flux_{kind}.urdf"); sp.option.timestep = .002; sp.option.integrator = mj.mjtIntegrator.mjINT_IMPLICITFAST
    sp.visual.global_.offwidth, sp.visual.global_.offheight = 1920, 1080; sp.visual.quality.shadowsize = 4096
    qt = np.roll(Rn.from_matrix(R).as_quat(), 1); b = sp.worldbody.add_body(name="part", pos=p, quat=qt); clamps = clamps + ([RISER] if p[2] > .86 else [])
    for g, col in ((shapes, (.27, .30, .34, 1)), (clamps, (.75, .20, .10, 1))):   # part: mill-scale steel
        for sh in g: part.mj_geom(b, sh, rgba=col, contype=0, conaffinity=0)
    sp.worldbody.add_geom(type=mj.mjtGeom.mjGEOM_PLANE, size=[4, 4, .1], rgba=(.80, .82, .84, 1), contype=0, conaffinity=0)
    sp.add_texture(name="sky", type=mj.mjtTexture.mjTEXTURE_SKYBOX, builtin=mj.mjtBuiltin.mjBUILTIN_GRADIENT, rgb1=[.88, .91, .95], rgb2=[.62, .67, .74], width=256, height=1536)
    sp.visual.headlight.ambient[:] = [.38]*3; sp.visual.headlight.diffuse[:] = [.35]*3
    sp.worldbody.add_camera(name="top", pos=[0, 0, 2], fovy=58.)                    # moved to wherever the arm's camera is
    sp.worldbody.add_light(pos=[1.5, 2.5, 3.5], dir=[-.4, -.6, -.8], diffuse=[.45]*3); sp.worldbody.add_light(pos=[-2, 1, 3], dir=[.5, -.3, -.8], diffuse=[.2]*3, castshadow=False)
    for e in moving.load(kind):                                       # pulleys, idlers, hose wheel, dancer: posed every frame by moving.py
        if "file" in e:
            sp.add_mesh(name="mv_" + e["name"], file="meshes/" + e["file"])
            sp.worldbody.add_body(name="mv_" + e["name"], mocap=True, pos=e["centre"]).add_geom(type=mj.mjtGeom.mjGEOM_MESH, meshname="mv_" + e["name"], rgba=[*e["rgb"], 1], contype=0, conaffinity=0)
    for n in ("slide_x", "slide_y"):
        if any(j.name == n for j in sp.joints): sp.joint(n).frictionloss = 4 * Drive.FR / 4                   # four HGH20 blocks, seals included
    for j in range(1, 7):
        J = sp.joint(f"J{j}"); J.armature = [.05, .15, .05, .01, .01, .01][j-1]; J.damping = np.full_like(J.damping, .3) if np.ndim(J.damping) else .3; J.frictionloss = [.5, 1., .5, .15, .15, .15][j-1]
        sp.add_actuator(name=f"M{j}", target=f"J{j}", trntype=mj.mjtTrn.mjTRN_JOINT, ctrlrange=[-[13.1, 40, 19, 5, 5, 5][j-1], [13.1, 40, 19, 5, 5, 5][j-1]], ctrllimited=True)
    return sp.compile() if compiled else sp
KP, KD = np.array([900, 2500, 900, 250, 200, 80.]), np.array([40, 110, 35, 6, 5, 2.]); TMAX = [13.1, 40, 19, 5, 5, 5]
HOME = np.radians([kin.G["pose"][f"J{i}"] for i in range(1, 7)])
def use(kind):
    """Parked pose: wrist up, so the hose runs straight to its guide. Shoulder and elbow sit on their lock pins in both."""
    hose.use(kind); ik.LIM[0] = np.radians([-148, 148] if kind == "overhead" else [-170, 170]); kin.KIT = CELLS[kind].get("shoulder", {})    # overhead: the hose winds round the roller ring, less than one turn
    global HOME; HOME = np.radians([*np.degrees(HOME[:3]), *((30, 135, 45) if kind == "overhead" else (-60, -15, 90))])
class Drive:
    """Slide axis as built: RS00 motor, 20-tooth HTD 5M pulley in an omega loop on a belt fixed at both ends, HGH20 blocks, spring rail clamp.
    The motor controls its own angle (it has no idea where the carriage is); the belt stretches; the clamp locks the carriage wherever it
    really stopped, before any scan or weld. Estimates until measured: belt stiffness, rotor inertia, rail friction."""
    R, J, KB, ZB, TMAX, FR = .0159, 1.2e-4, 2.0e5, .05, 5., 25.        # pulley pitch radius m, rotor+pulley kg m², belt N/m, belt damping ratio, RS00 rated N m, rail drag N
    KP, KD, SUB, HOLD = 40., .25, 10, .3                                # angle loop N m/rad, N m s/rad, motor sub-steps per 2 ms, clamp closes after the axis has stood still this long (s)
    def __init__(s, n, S, VS, mass):
        mass = np.asarray(mass, float); s.n, s.S, s.VS, s.M = n, S, VS, mass; s.A = np.gradient(VS, .002, axis=0); s.th = S[0][:n] / s.R; s.om = np.zeros(n); s.lock = [None] * n
        still = np.abs(VS[:, :n]) < 1e-7; w = int(s.HOLD / .002); c = np.cumsum(np.r_[np.zeros((1, n)), ~still], 0)
        s.closed = np.array([(c[min(k + w, len(c) - 1)] - c[max(k - w, 0)]) == 0 for k in range(len(VS))])   # standing still from HOLD before to HOLD after
        s.CB = 2 * s.ZB * np.sqrt(s.KB * mass); s.tau = np.zeros(n); s.peak = np.zeros(n)
    def force(s, k, x, v):
        h, F = .002 / s.SUB, np.zeros(s.n)
        for j in range(s.n):
            th, om, ref, vref = s.th[j], s.om[j], s.S[k][j] / s.R, s.VS[k][j] / s.R
            ff = s.R * (s.M[j] * s.A[k][j] + s.FR * np.tanh(s.VS[k][j] / .005))
            for _ in range(s.SUB):
                fb = s.KB * (s.R * th - x[j]) + s.CB[j] * (s.R * om - v[j])
                tau = min(max(s.KP * (ref - th) + s.KD * (vref - om) + ff, -s.TMAX), s.TMAX)
                om += (tau - s.R * fb) / s.J * h; th += om * h; F[j] += fb / s.SUB
            s.th[j], s.om[j], s.peak[j] = th, om, max(s.peak[j], abs(tau))
            if s.closed[k][j]:
                if s.lock[j] is None: s.lock[j] = x[j]                        # locks where the carriage is, not where it was meant to be
                F[j] += 2e5 * (s.lock[j] - x[j]) - 4e3 * v[j]
            else: s.lock[j] = None
        return F
def run(kind, m, T, S, mass_error=.1, view=None):
    """Motor-torque control. The controller believes the arm is 10% lighter than it is, so gravity is never cancelled perfectly."""
    d = mj.MjData(m); off = m.nq - 6; d.qpos[off:] = T[0]; d.qpos[:off] = S[0][:off]; integ = np.zeros(6); out, tq = [], []; V, VS = np.gradient(T, .002, axis=0), np.gradient(S, .002, axis=0)
    tool, sh = m.body("tool").id, m.body("shoulder").id
    drive = Drive(off, S, VS, [m.body_subtreemass[m.jnt_bodyid[j]] for j in range(off)]); run.drive = drive
    for k in range(len(T)):
        mj.mj_step1(m, d); Rt = d.xmat[tool].reshape(3, 3); t6 = d.xpos[tool] + Rt @ (hose.TORCH[0] - kin.AX[5][0]); Rg, pg = at_slide(kind, S[k] if off == 2 else (S[k][0], 0)); g = Rg @ hose.guide(kin.fk(d.qpos[off:])) + pg; f = g - t6; f *= hose.PULL / np.linalg.norm(f); d.xfrc_applied[tool] = np.r_[f, np.cross(t6 - d.xipos[tool], f)]
        if hose.TURNS: d.xfrc_applied[sh] = np.r_[-f, np.cross(g - d.xipos[sh], -f)]                      # the guide sits on the turning shoulder and is pulled back
        e = T[k] - d.qpos[off:]; integ = np.clip(integ + e * .002 * KP * 4, -6, 6)
        d.ctrl[:] = (1 - mass_error) * d.qfrc_bias[off:] + KP * e + KD * (V[k] - d.qvel[off:]) + integ
        d.qfrc_applied[:off] = drive.force(k, d.qpos[:off], d.qvel[:off])                    # slide motors through their belts, rail clamps
        mj.mj_step2(m, d); out.append(d.qpos.copy()); tq.append(np.abs(d.actuator_force))
        if view: view(k, d)
    return np.array(out), np.array(tq)
def tips(kind, Q, err=lambda q: 0.):
    """Wire tip in the cell for recorded joint positions; err adds the robot's own hidden joint errors."""
    off = Q.shape[1] - 6; out = []
    for x in Q:
        sl = (x[0], x[1] if off == 2 else 0.); R, t = at_slide(kind, sl); q = x[off:]; A, b = kin.fk(q + err(q))[-1]; out.append(R @ (A @ kin.TIP + b) + t)
    return np.array(out)
def off_line(P, a, b): u = (b - a) / np.linalg.norm(b - a); x = P - a; return np.linalg.norm(x - np.outer(x @ u, u), axis=1)
