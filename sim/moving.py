"""Parts that turn or bend as the axes move: slide pulleys and idlers, belts, cable chains, the overhead hose wheel and dancer.
Specs come from the CAD (build_urdf.py -> assets/moving_{kind}.json, metres). web/moving.mjs is the same code for the browser; keep them in step."""
import json, numpy as np

ENTRY, RING = np.radians(149), .209                                      # overhead: the hose enters the roller ring here, ring radius m


def load(kind):
    return json.load(open(f"assets/moving_{kind}.json"))


def drives(kind, q, pulled):
    """Axis values from one row of qpos: slides in m; hose = metres of hose drawn out of the take-up loop: the straight part
    between the hose guide and the bending part (pulled, from the hose physics), plus on the overhead rig what the ring has wound."""
    off = len(q) - 6
    d = dict(slide_x=q[0], slide_y=q[1] if off == 2 else 0., hose=pulled)
    if kind == "overhead":
        d["hose"] += RING * (ENTRY - q[off])
    return d


def pulled(H):
    """Hose points from the guide end: the last stretch, guide to the bending part, is pulled straight by the take-up weight."""
    return float(np.linalg.norm(np.asarray(H[-1]) - H[-2]))


def offset(kind, q, link):
    off = len(q) - 6
    return np.array([q[0] if link != "cell" else 0., q[1] if off == 2 and link == "carriage" else 0., 0.])


def quat(axis, a):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    return np.r_[np.cos(a / 2), np.sin(a / 2) * axis]


def chain(e, F, M):
    u, dn, r = np.array(e["u"]), np.array(e["down"]), e["r"]
    xm = (M - F) @ u
    b = (e["length"] - np.pi * r + xm) / 2
    top = M + u * (b - xm)
    t = np.linspace(0, np.pi, 11)[1:-1]
    return np.r_[[M, top], top + np.outer(r * np.sin(t), u) + np.outer(r - r * np.cos(t), dn), [F + u * b, F]]


def frame(kind, spec, q, pull=0.):
    """-> spinners [(name, pos, quat wxyz)], lines [(points Nx3, radius, rgba)] in world coordinates. pull: see pulled()."""
    d, spin, lines = drives(kind, q, pull), [], []
    for e in spec:
        o, v = offset(kind, q, e["link"]), d.get(e.get("drive"), 0.)
        if e["type"] == "spin":
            spin.append((e["name"], np.array(e["centre"]) + o, quat(e["axis"], v * e["ratio"])))
        elif e["type"] == "dancer":
            spin.append((e["name"], np.array(e["centre"]) + o + [0, 0, v * e["rise"]], quat(e["axis"], v * e["rise"] * e["ratio"])))
        elif e["type"] == "belt":
            O, u, x = np.array(e["origin"]) + o, np.array(e["u"]), v
            for a, b in ((e["ends"][0], x - e["gap"]), (x + e["gap"], e["ends"][1])):
                lines.append((np.array([O + u * a, O + u * b]), .003, (.06, .06, .07, 1)))
        elif e["type"] == "chain":
            F = np.array(e["fixed"]) + offset(kind, q, e["fixed_link"])
            M = np.array(e["moving"]) + offset(kind, q, e["moving_link"])
            lines.append((chain(e, F, M), .013, (.17, .17, .19, 1)))
        elif e["type"] == "hose_loop":                                   # down from a, round the dancer, up to b (in the plane of u and z)
            u, D = np.array(e["u"]), np.array(e["dancer"]) + o + [0, 0, v * e["rise"]]
            t = np.linspace(np.pi, 2 * np.pi, 13)
            P = np.r_[[np.array(e["a"]) + o], D + np.outer(e["rd"] * np.cos(t), u) + np.outer(e["rd"] * np.sin(t), [0, 0, 1]), [np.array(e["b"]) + o]]
            lines.append((P, .012, (.06, .06, .07, 1)))
    return spin, lines


if __name__ == "__main__":                                                 # self-check: the overhead dancer takes up half the hose the ring winds
    import os; os.chdir(os.path.dirname(os.path.abspath(__file__)))
    L = lambda P: np.linalg.norm(np.diff(P, axis=0), axis=1).sum()
    for kind, n in (("overhead", 8), ("mobile", 7)):
        sp, q0 = load(kind), np.zeros(n); q0[n - 6] = ENTRY
        loop = lambda q, p: [l for l in frame(kind, sp, q, p)[1] if l[1] == .012][0][0]
        give = L(loop(q0, 0.)) - L(loop(q0, .3))
        assert abs(give - .3) < 1e-9, give                                # the loop gives up exactly the hose pulled through the guide
        if kind == "overhead":
            q1 = q0.copy(); q1[2] -= 1.; assert abs(L(loop(q0, 0.)) - L(loop(q1, 0.)) - RING) < 1e-9   # and what the ring winds
    print("ok: take-up loops give exactly the hose pulled out")
