"""Torch hose: comes from the wire feeder over a roller guide high above the arm, straight down into the hollow wrist. A spring balancer pulls the slack back."""
import numpy as np, kin, fcl
R_HOSE, KG_M = .009, .4                                                 # MB15-type torch hose: 18 mm, about 0.4 kg/m (estimates until we have one in hand)
R_MIN, R_MOVE = .100, .075                                              # smallest bend while wire is feeding, and while only moving
PULL = 10.                                                              # spring balancer, newtons
FREE = .42                                                              # the last part, near the wrist, is simulated as a bending hose; the pulled part above it hangs straight
TORCH = (np.array([kin.AX[5][0][0], kin.TIP[1], .030]), np.array([0., 0, -1]))        # the hose enters the hollow J6 shaft at its top
GUIDES = dict(mobile=np.array([.25, 0, .85]), overhead=np.array([.209, -.17, -.10])); GUIDE, TURNS = GUIDES["overhead"], True            # roller guide. Table rig: on the boom, in the arm base's frame. Overhead: on the turning shoulder, so the hose always stays on the same side of the arm
def use(kind):
    global GUIDE, TURNS; GUIDE, TURNS = GUIDES[kind], kind == "overhead"
def guide(F):
    """Where the guide is, for a set of link positions."""
    return F[1][0] @ GUIDE + F[1][1] if TURNS else GUIDE
BELL = np.cos(np.radians(70))                                             # the bell mouth of the turning guide is round (80 mm radius), it lets the hose leave up to 70 degrees sideways
def leaves(P, F):
    """The hose leaves the guide inside its bell mouth."""
    u = P[-2] - P[-1]; return not TURNS or u @ F[1][0][:, 2] > BELL * np.linalg.norm(u)
STIFF = np.sqrt(.25 / PULL)                                             # bending length of a pulled hose: sqrt(bending stiffness / pull), metres
LEAN = np.radians(22)                                                   # the flared mouth of the wrist shaft lets the hose lean this far before it has to bend
_s = np.r_[np.linspace(0, .42, 15), np.linspace(.5, 1, 6)]
def curve(q, F=None):
    """Hose from the wrist to the guide for an arm pose, in the arm's frame: points, smallest bend radius, distance.
    Exact shape of a springy hose under a steady pull: its angle to the pull dies away as tan(a/4) = tan(a0/4) exp(-s/STIFF)."""
    F = F or kin.fk(q); G = guide(F); R, p = F[-1]; T, d = R @ TORCH[0] + p, -(R @ TORCH[1]); D = np.linalg.norm(G - T); u = (G - T) / D; s = _s[:15] * min(1, .8 * D / .42); ds = s[1]
    for _ in range(3):                                                   # the far end must point at the guide
        c = float(np.clip(d @ u, -1, 1)); v = d - c * u; n = np.linalg.norm(v); v = v / n if n > 1e-6 else v; a0 = max(np.arccos(c) - LEAN, 0); a = 4 * np.arctan(np.tan(a0 / 4) * np.exp(-s / STIFF)); m = (a[1:] + a[:-1]) / 2
        P = T + np.r_[np.zeros((1, 3)), np.cumsum((np.cos(m)[:, None] * u + np.sin(m)[:, None] * v) * ds, 0)]; w = G - P[-1]; u = w / np.linalg.norm(w)
    return np.r_[P, P[-1] + w * np.linspace(0, 1, 9)[1:, None]], STIFF / max(2 * np.sin(a0 / 2), 1e-6), D
def rod(a, b, r):
    d = b - a; n = float(np.sqrt(d @ d)); x0, y0, z0 = d / n; k = (y0 * .8 - z0 * .52, z0 * .31 - x0 * .8, x0 * .52 - y0 * .31); m = (k[0]**2 + k[1]**2 + k[2]**2)**.5; x, y, z = k[0] / m, k[1] / m, k[2] / m
    return fcl.CollisionObject(fcl.Capsule(r, n), fcl.Transform(np.array([[x, y0 * z - z0 * y, x0], [y, z0 * x - x0 * z, y0], [z, x0 * y - y0 * x, z0]]), (a + b) / 2))
def capsules(P, r=R_HOSE):
    """Hose as short rods for contact checks. Leaves out the mouth of the shaft and the last bit at the guide; on the turning guide that is the bell mouth it rolls over."""
    G, gap, out = P[-1], .095 if TURNS else 0., []
    for i in range(1, 19, 2):
        a, b = P[i], P[i + 2]; da, db = np.linalg.norm(a - G), np.linalg.norm(b - G)
        if da < gap + .01: break
        out.append(rod(a, b if db > gap else a + (b - a) * (da - gap) / (da - db), r))
    return out
