"""Parts to weld: shapes, seams and the torch direction along them.
Shape: (centre, (sx, sy, sz)) box or (centre, (radius, height)) cylinder standing on Z; an optional third entry is a rotation matrix.
Seam: dict with name, on = (shape that stands, shape it stands on). Lines have a, b, n1, n2. Curves have arrays P, n1, n2. n1, n2 point out of the two surfaces."""
import numpy as np, fcl, mujoco as mj
from scipy.spatial.transform import Rotation as Rn
X, Y, Z = np.eye(3)
def line(name, a, b, n1, n2, on, wa=None, wb=None, **k): return dict(name=name, kind="line", a=np.array(a, float), b=np.array(b, float), n1=np.array(n1, float), n2=np.array(n2, float), wall=(wa, wb), on=on, **k)
def curve(name, f, u0, u1, on, body): u = np.linspace(u0, u1, 160); P, n1, n2 = [np.array(x) for x in zip(*[f(x) for x in u])]; return dict(name=name, kind="curve", P=P, n1=n1, n2=n2, wall=(None, None), on=on, body=body)
def halves(name, f, start, on, body): return [curve(f"{name}, half {i + 1}", f, start + i * np.pi - .04, start + (i + 1) * np.pi + .04, on, body) for i in (0, 1)]     # closed seams in two halves, ends overlapping a little
def cut(sm):
    """A long arc in two shorter ones."""
    n = len(sm["P"]); return [dict(sm, name=sm["name"] + c, **{k: sm[k][s] for k in ("P", "n1", "n2")}) for c, s in (("a", slice(0, n // 2 + 6)), ("b", slice(n // 2 - 6, n)))]
CLAMPS = lambda x, y: [((i * x, j * y, .010), (.03, .024, .010)) for i in (-1, 1) for j in (-1, 1)]
def demo(tack=(0., 0., 0., 0.), turn=0.):
    """5 mm base, round tube welded all round, upright plate with a gusset welded right into the corners, and two upright seams.
    tack: how far each piece was tacked away from the drawing. turn: how the part lies, so that round seams are split at the same place in the room."""
    t, w2 = .005, .002; tx, ty = -.10 + tack[0], tack[1]; px, g = .07 + tack[2], tack[3]; H, G, c = .07, .065, .005                    # wire stops 5 mm from an inside corner, the melt fills the rest
    steel = [((0, 0, t/2), (.32, .20, t)), ((tx, ty, t + H/2), (.040, H)), ((px, 0, t + H/2), (2*w2, .16, H)), ((px + w2 + G/2, g, t + .03), (G, 2*w2, .06))]
    f = px + w2; ring = lambda a: (np.array([tx + .04 * np.cos(a), ty + .04 * np.sin(a), t]), [np.cos(a), np.sin(a), 0], Z)
    seams = halves("tube", ring, np.pi / 2 - turn, (1, 0), "tube")
    seams += [line("plate, back", (px - w2, -.078, t), (px - w2, .078, t), -X, Z, (2, 0)),
              line("plate, front left", (f, -.078, t), (f, g - w2 - c, t), X, Z, (2, 0), None, -Y), line("plate, front right", (f, .078, t), (f, g + w2 + c, t), X, Z, (2, 0), None, Y),
              line("gusset, left", (f + G - .002, g - w2, t), (f + c, g - w2, t), -Y, Z, (3, 0), None, X), line("gusset, right", (f + G - .002, g + w2, t), (f + c, g + w2, t), Y, Z, (3, 0), None, X),
              line("upright, left", (f, g - w2, t + c), (f, g - w2, t + .058), X, -Y, (2, 3), Z, None, ramp=1.), line("upright, right", (f, g + w2, t + c), (f, g + w2, t + .058), X, Y, (2, 3), Z, None, ramp=1.)]      # upright seams: torch comes down at 35 degrees all the way
    for x in seams: x["rides"] = x["name"].startswith("gusset")             # the gusset sits against the upright and moves with it
    return steel, CLAMPS(.142, .083), seams
def pipes(tack=(0., 0., 0., 0.), turn=0.):
    """Branch pipe on a pipe (a seam that rises and falls in 3D), pipe into a flange (an arc standing upright), a 45 degree brace and two cradles."""
    t, R, r, h = .005, .030, .020, .065; bx, by = -.045 + tack[0], tack[1]; fx, e = .060 + tack[2], tack[3]; s = np.sqrt(.5)
    L = .075; q = Rn.from_euler("y", 45, degrees=True).as_matrix(); foot = np.array([fx + .005 + L * s, e, t]); mid = foot + [-L * s / 2, 0, L * s / 2] - .002 * np.array([s, 0, s])
    steel = [((0, 0, t/2), (.32, .20, t)), ((-.0283, 0, h), (R, .1794), Rn.from_euler("y", 90, degrees=True).as_matrix()), ((bx, by, h + .040), (r, .080)),
             ((fx + .0025, 0, t + .0525), (.005, .11, .105)), (tuple(mid), (.004, .060, L), Rn.from_euler("y", -45, degrees=True).as_matrix()), ((-.1155, 0, t + .030), (.005, .10, .060))]
    def saddle(a): y = by + r * np.sin(a); z = np.sqrt(R * R - y * y); return np.array([bx + r * np.cos(a), y, h + z]), [np.cos(a), np.sin(a), 0], [0, y / R, z / R]
    rim = lambda a: (np.array([fx, -R * np.cos(a), h + R * np.sin(a)]), [0, -np.cos(a), np.sin(a)], -X)
    n = np.array([s, 0, s]); up = foot + [-L * s, 0, L * s]
    seams = halves("saddle", saddle, np.pi / 2 - turn, (2, 1), "branch") + [curve("flange, left", rim, np.radians(-5), np.radians(95), (1, 3), "rim"), curve("flange, right", rim, np.radians(185), np.radians(85), (1, 3), "rim"),
             line("brace, foot", foot + [0, -.028, 0], foot + [0, .028, 0], n, Z, (4, 0)), line("brace, top", up + [0, -.028, 0], up + [0, .028, 0], n, X, (4, 3)),
             line("cradle", (-.118, -.048, t), (-.118, .048, t), -X, Z, (5, 0))]
    return steel, CLAMPS(.142, .083), seams
PARTS = dict(demo=demo, pipes=pipes)
unit = lambda v: v / np.linalg.norm(v, axis=-1, keepdims=True)
def at(sm, u):
    """Positions, directions along the seam and both surface normals at u (0 to 1)."""
    u = np.atleast_1d(u)
    if sm["kind"] == "line": d = sm["b"] - sm["a"]; o = np.ones((len(u), 1)); return sm["a"] + u[:, None] * d, o * unit(d), o * sm["n1"], o * sm["n2"]
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(sm["P"], axis=0), axis=1))]; s /= s[-1]; g = lambda A, v: np.array([np.interp(v, s, A[:, i]) for i in range(3)]).T
    return g(sm["P"], u), unit(g(np.gradient(sm["P"], s, axis=0), u)), unit(g(sm["n1"], u)), unit(g(sm["n2"], u))
def length(sm): return np.linalg.norm(sm["b"] - sm["a"]) if sm["kind"] == "line" else np.linalg.norm(np.diff(sm["P"], axis=0), axis=1).sum()
def path(sm, step=.005, lean=45., push=8., flip=False, turn=0., tilt=35.):
    """Points along a seam and the wire direction at each, in the part's frame. Near an inside corner the torch tips away from the end wall."""
    L = length(sm); P, T, n1, n2 = at(sm, np.linspace(0, 1, max(int(np.ceil(L / step)) + 1, 4)))
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]; l, g = np.radians(lean), np.radians(push) * (-1 if flip else 1); back = np.cos(g) * unit(np.sin(l) * n1 + np.cos(l) * n2) - np.sin(g) * T     # from the seam back up the torch
    for wall, d in zip(sm["wall"], (s, s[-1] - s)):
        if wall is None: continue
        u = np.clip(1 - d / sm.get("ramp", .050), 0, 1); u = np.ones_like(u)[:, None] if sm.get("ramp") else (u * u * (3 - 2 * u))[:, None]; b = np.cos(np.radians(tilt)) * unit(n1 + n2) + np.sin(np.radians(tilt)) * np.array(wall); back = unit((1 - u) * back + u * b)
    return (P[::-1], -back[::-1]) if flip else (P, -back)
# ---- the same shapes for each tool: collisions, physics, camera fit, laser
turned = lambda sh: np.array(sh[2]) if len(sh) > 2 else np.eye(3)
def grow(S, f): return [(sh[0], tuple(v + 2 * f for v in sh[1]) if len(sh[1]) == 3 else (sh[1][0] + f, sh[1][1] + 2 * f), *sh[2:]) for sh in S]
def fcl_obj(sh, R, p): s = sh[1]; return fcl.CollisionObject(fcl.Box(*s) if len(s) == 3 else fcl.Cylinder(*s), fcl.Transform(R @ turned(sh), R @ np.array(sh[0]) + p))
def mj_geom(b, sh, **k): s = sh[1]; return b.add_geom(type=mj.mjtGeom.mjGEOM_BOX if len(s) == 3 else mj.mjtGeom.mjGEOM_CYLINDER, pos=sh[0], quat=np.roll(Rn.from_matrix(turned(sh)).as_quat(), 1), size=np.array(s) / 2 if len(s) == 3 else [s[0], s[1] / 2, 0], **k)
def sdf(Q, shapes):
    out = np.full(len(Q), 9.)
    for sh in shapes:
        s = sh[1]; d = (Q - np.array(sh[0])) @ turned(sh); q = np.abs(d) - np.array(s) / 2 if len(s) == 3 else np.c_[np.hypot(d[:, 0], d[:, 1]) - s[0], np.abs(d[:, 2]) - s[1] / 2]
        out = np.minimum(out, np.linalg.norm(np.maximum(q, 0), axis=1) + np.minimum(q.max(1), 0))
    return out
def ray(o0, D0, shapes):
    """Distance along each ray to the first surface."""
    hit = np.full(len(D0), np.inf)
    with np.errstate(all="ignore"):
        for sh in shapes:
            s, A = sh[1], turned(sh); o, D = (o0 - np.array(sh[0])) @ A, D0 @ A
            if len(s) == 3: a, b = (-np.array(s)/2 - o) / D, (np.array(s)/2 - o) / D; n, f = np.minimum(a, b).max(1), np.maximum(a, b).min(1)
            else:
                d = o[:2]; a, B, C = (D[:, :2]**2).sum(1), D[:, :2] @ d, d @ d - s[0]**2; q = np.sqrt(B*B - a*C); n, f = (-B - q) / a, (-B + q) / a
                z1, z2 = (-s[1]/2 - o[2]) / D[:, 2], (s[1]/2 - o[2]) / D[:, 2]; n, f = np.fmax(n, np.minimum(z1, z2)), np.fmin(f, np.maximum(z1, z2)); n = np.where(np.isnan(q), np.inf, n)
            hit = np.where((n < f) & (n > 0), np.minimum(hit, n), hit)
    return hit
def off_path(Q, P):
    """Distance from points Q to the polyline P."""
    a, b = P[:-1], P[1:]; d = b - a; t = np.clip(((Q[:, None] - a) * d).sum(2) / (d * d).sum(1), 0, 1); return np.linalg.norm(Q[:, None] - a - t[..., None] * d, axis=2).min(1)
if __name__ == "__main__":                                              # self-check: every seam point lies on both of its surfaces and nowhere inside steel
    for k, f in PARTS.items():
        S, C, W = f(tack=(.001, -.001, .0012, .0008))
        for m in W: P, T, a, b = at(m, np.linspace(0, 1, 9)); e = [abs(sdf(P, [S[i]])).max() * 1e3 for i in m["on"]]; air = sdf(P + .006 * unit(a + b), S).min() * 1e3; print(k, m["name"], "length %.0f mm, off surfaces %.2f %.2f mm, free air at 6 mm: %.1f" % (length(m) * 1e3, *e, air)); assert max(e) < .4 and air > 2
