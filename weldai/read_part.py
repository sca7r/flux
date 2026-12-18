"""CAD file (STEP, one solid per piece, placed as it will be welded, Z up, mm) -> every place two pieces meet, as plain facts and as text a language model can read.
Nothing here knows the part in advance."""
import sys, json, itertools, numpy as np, cadquery as cq
GAP, EPS, STEP = .3, .6, 2.0                                             # pieces closer than 0.3 mm count as touching; probe 0.6 mm beside the edge, every 2 mm
A = lambda v: np.array(v.toTuple())
def load(path):
    """Named solids, in place."""
    asm = cq.Assembly.importStep(path); out = []
    for sh, name, loc, _ in asm: 
        for s in sh.moved(loc).Solids(): out.append([name.split("/")[-1], s])
    seen = {}
    for o in out: seen[o[0]] = seen.get(o[0], 0) + 1
    count = {}
    for o in out:
        if seen[o[0]] > 1: count[o[0]] = count.get(o[0], 0) + 1; o[0] += f" {count[o[0]]}"
    return dict(out)
def describe(s):
    """What kind of piece: plate, tube, bar; its sizes; its thickness (what the weld sees)."""
    bb = s.BoundingBox(); size = sorted([bb.xlen, bb.ylen, bb.zlen]); cyl = [f for f in s.Faces() if f.geomType() == "CYLINDER"]
    if cyl:
        r = sorted((f._geomAdaptor().Cylinder().Radius() for f in cyl), reverse=True)
        if abs(2 * r[0] - size[1]) < .5 or abs(2 * r[0] - size[2]) < .5: 
            h = max(f.Area() / (2 * np.pi * f._geomAdaptor().Cylinder().Radius()) for f in cyl); t = r[0] - r[-1] if r[-1] < r[0] - .2 else r[0]
            return dict(kind="tube" if r[-1] < r[0] - .2 else "round bar", outside_diameter=round(2 * r[0], 1), thickness=round(t, 1), length=round(h, 1))
    t = 2 * s.Volume() / s.Area() if size[0] > .25 * size[1] else size[0]
    return dict(kind="plate" if size[0] < .25 * size[1] else "block", thickness=round(size[0], 1) if size[0] < .25 * size[1] else round(t, 1), size=[round(x, 1) for x in size[::-1]])
def position(n1, n2, t):
    """Welding position from gravity: t along the seam, n1/n2 out of the two surfaces."""
    if abs(t[2]) > .7: return "vertical"
    up = (n1 + n2)[2] / np.linalg.norm(n1 + n2)
    return "flat" if up > .95 else "horizontal" if up > .2 else "overhead" if up < -.2 else "horizontal (on a wall)"
def joints(P):
    """Seams: list of dicts with pieces, type, points, directions."""
    inside = lambda n, p: P[n].isInside(cq.Vector(*p), 1e-4); runs = []
    bb = {n: s.BoundingBox() for n, s in P.items()}
    for a, b in itertools.combinations(P, 2):
        if any(getattr(bb[a], k + "min") > getattr(bb[b], k + "max") + GAP or getattr(bb[b], k + "min") > getattr(bb[a], k + "max") + GAP for k in "xyz"): continue
        for fa in P[a].Faces():
            if fa.geomType() != "PLANE": continue
            na = A(fa.normalAt())
            for fb in P[b].Faces():
                if fb.geomType() != "PLANE" or na @ A(fb.normalAt()) > -.9999: continue
                d = (A(fb.Center()) - A(fa.Center())) @ na
                if abs(d) > GAP: continue
                shared = fa.intersect(fb.translate(cq.Vector(*(-d * na))))
                for f in shared.Faces():
                    if f.Area() < 1: continue
                    for w in f.Wires():
                        for e in w.Edges():
                            n = max(int(e.Length() / STEP), 4); c = e.Center(); run = None
                            for u in (np.arange(n) + .5) / n:
                                p, t = A(e.positionAt(u)), A(e.tangentAt(u)); o = np.cross(t, na); o *= 1 if f.distance(cq.Vertex.makeVertex(*(p + .2 * o))) > .05 else -1
                                q = {(x, s): x_in for x, s in itertools.product((a, b), (1, -1)) for x_in in [inside(x, p + EPS * o + s * (EPS + abs(d)) * na)]}      # s=-1: on a's side
                                other = any(inside(x, p + EPS * (o + s * na)) for x in P if x not in (a, b) for s in (1, -1))
                                fil = q[a, -1] != q[b, 1] and not other
                                kind = None if other else "fillet" if fil else "edge to edge" if not q[a, -1] and not q[b, 1] else None
                                if kind is None: run = None; continue
                                n1, n2 = (o, na) if q[a, -1] else (o, -na) if fil else (o, o)
                                side = (a, b) if q[a, -1] else (b, a)        # first piece carries on under the weld, second stands on it
                                if run is None: run = dict(pieces=side, kind=kind, gap=round(abs(d), 2), pts=[], n1=[], n2=[], t=[], len=0.); runs.append(run)
                                run["pts"].append(p); run["n1"].append(n1); run["n2"].append(n2); run["t"].append(t); run["len"] += e.Length() / n
    runs = [r for r in runs if r["len"] > 6]
    merged = True                                                        # join runs that continue each other (round seams come in pieces)
    while merged:
        merged = False
        for r, s in itertools.permutations(runs, 2):
            if r["pieces"] == s["pieces"] and r["kind"] == s["kind"]:
                for flip in (False, True):
                    o = {k: (s[k][::-1] if flip else s[k]) for k in ("pts", "n1", "n2", "t")}; t = [(-x if flip else x) for x in o["t"]]
                    if np.linalg.norm(o["pts"][0] - r["pts"][-1]) < 2.2 * STEP and r["t"][-1] @ t[0] > .9 and r["n1"][-1] @ o["n1"][0] > .5:
                        for k in ("pts", "n1", "n2"): r[k] += o[k]
                        r["t"] += t; r["len"] += s["len"]; runs = [x for x in runs if x is not s]; merged = True; break
            if merged: break
    out = []
    for i, r in enumerate(sorted(runs, key=lambda r: (r["pieces"], -r["len"]))):
        p, t = np.array(r["pts"]), np.array(r["t"]); closed = np.linalg.norm(p[0] - p[-1]) < 2.2 * STEP and r["len"] > 30; round_ = (t @ t[0]).min() < .99; m = len(p) // 2
        out.append(dict(id=f"S{i + 1}", pieces=r["pieces"], joint=r["kind"], shape="full circle" if closed and round_ else "closed loop" if closed else "arc" if round_ else "straight", length_mm=round(r["len"], 1), gap_mm=r["gap"], position=position(r["n1"][m], r["n2"][m], t[m]),
                        points=p, n1=np.array(r["n1"]), n2=np.array(r["n2"]), tangent=t))
    for s in out:                                                        # facts an engineer would point at
        s["meets"] = [o["id"] for o in out if o is not s and min(np.linalg.norm(x - y) for x in (s["points"][0], s["points"][-1]) for y in (o["points"][0], o["points"][-1])) < 3.5 and s["shape"] == "straight"]
        s["faces"] = compass(s["n1"][len(s["n1"]) // 2]) if s["shape"] == "straight" else ("inside" if (s["n1"][0] @ (s["points"][0] - s["points"].mean(0))) < 0 else "outside"); s["centre"] = s["points"].mean(0).round().astype(int).tolist()
    return out
def compass(v):
    k = int(np.abs(v).argmax()); return [("right", "left"), ("back", "front"), ("top", "underside")][k][0 if v[k] > 0 else 1]
def text(P, S):
    """The part in words."""
    L = ["PIECES (x to the right, y to the back, z up, millimetres)"]
    for n, s in P.items():
        d = describe(s); c = s.Center(); size = f"outside diameter {d['outside_diameter']}, wall {d['thickness']}, length {d['length']}" if "outside_diameter" in d else " x ".join(map(str, d["size"]))
        L.append(f"- {n}: {d['kind']}, {size}, thickness {d['thickness']}, centre ({c.x:.0f}, {c.y:.0f}, {c.z:.0f})")
    L.append("PLACES WHERE TWO PIECES MEET AND CAN BE WELDED")
    for s in S:
        ta, tb = describe(P[s["pieces"][0]])["thickness"], describe(P[s["pieces"][1]])["thickness"]
        L.append(f"- {s['id']}: {s['pieces'][1]} on {s['pieces'][0]}, {s['joint']}, {s['shape']}, {s['length_mm']:.0f} mm, {s['faces']} side, position {s['position']}, thicknesses {tb} on {ta}, gap {s['gap_mm']}, centre {tuple(s['centre'])}" + (f", ends meet {', '.join(s['meets'])}" if s["meets"] else ""))
    return "\n".join(L)
if __name__ == "__main__":
    P = load(sys.argv[1]); print(text(P, joints(P)))
