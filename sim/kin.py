"""Flux arm maths: positions, exact mesh collision checks, masses. Arm frame: shoulder axis at the origin."""
import json, pickle, numpy as np, fcl, os
HERE = os.path.dirname(os.path.abspath(__file__)); M = json.load(open(HERE + "/assets/arm.json")); G = M["geom"]
LINKS = ["base", "shoulder", "upper", "fore", "wrist", "wrist2", "tool"]
AX = [(np.array(G["axes"][f"J{i}"]["p"]), np.array(G["axes"][f"J{i}"]["a"])) for i in range(1, 7)]
TIP, WIRE = np.array(G["tip"]), np.array(G["wire"])
def rot(a, t):
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]]); return np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K
def fk(q):
    """Link transforms (R, p) for joint angles in radians, drawing frame = arm straight along +X."""
    R, p, out = np.eye(3), np.zeros(3), [(np.eye(3), np.zeros(3))]
    for (c, a), t in zip(AX, q):
        r = rot(a, t); p = R @ (c - r @ c) + p; R = R @ r; out.append((R, p))
    return out
def bvh(v, f):
    m = fcl.BVHModel(); m.beginModel(len(v), len(f)); m.addSubModel(np.asarray(v, float), np.asarray(f, int)); m.endModel(); return m
KIT = {}                                                                # extra parts a rig bolts to the turning shoulder: name -> (points, faces)
class Arm:
    def __init__(s):
        h = pickle.load(open(HERE + "/assets/hit.pkl", "rb")); s.o = {l: {n: fcl.CollisionObject(bvh(*g)) for n, g in h[l].items()} for l in LINKS}; s.o["shoulder"].update({n: fcl.CollisionObject(bvh(*g)) for n, g in KIT.items()})
        s.man = {}
        for l in LINKS:
            s.man[l] = fcl.DynamicAABBTreeCollisionManager(); s.man[l].registerObjects(list(s.o[l].values())); s.man[l].setup()
        s.name = {id(g.collision_geometry if hasattr(g, "collision_geometry") else g): n for l in LINKS for n, g in s.o[l].items()}
    def place(s, q, only=LINKS):
        for l, (R, p) in zip(LINKS, fk(q)):
            if l in only:
                t = fcl.Transform(R, p); [g.setTransform(t) for g in s.o[l].values()]; s.man[l].update()
    def pairs(s, skip=1):
        """First touching pair of parts on links that are not neighbours by `skip`."""
        for i, a in enumerate(LINKS):
            for b in LINKS[i + 1 + skip:]:
                d = fcl.CollisionData(); s.man[a].collide(s.man[b], d, fcl.defaultCollisionCallback)
                if d.result.is_collision:
                    for n, g in s.o[a].items():
                        for m, h in s.o[b].items():
                            if fcl.collide(g, h, fcl.CollisionRequest(), fcl.CollisionResult()): return n, m
        return None
