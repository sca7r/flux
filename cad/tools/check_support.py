"""Every part must hold on to something: finds parts that touch nothing that leads down to the floor (floating or hanging).
python cad/tools/check_support.py [mobile|overhead]    (from the project folder)
Two parts count as joined when they are less than GAP mm apart. Parts this rig bolts to the arm count as joined to the arm."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, "..", "shim"), os.path.join(HERE, "..")]
import flux_rigs as r
GAP = 0.6


def check(kind):
    rig, _ = getattr(r, kind)()
    P = {n: p["shape"].w for n, p in rig.parts.items()}
    B = {n: s.BoundingBox() for n, s in P.items()}
    near = lambda a, b: all(getattr(a, f"{k}min") - GAP <= getattr(b, f"{k}max") and getattr(b, f"{k}min") - GAP <= getattr(a, f"{k}max") for k in "xyz")
    names, edges = list(P), {n: set() for n in P}
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if near(B[a], B[b]) and P[a].distance(P[b]) < GAP:
                edges[a].add(b); edges[b].add(a)
    held = {n for n in names if B[n].zmin < 1 or rig.parts[n]["group"] == "shoulder"}   # on the floor, or bolted to the arm
    todo = list(held)
    while todo:
        for m in edges[todo.pop()] - held:
            held.add(m); todo.append(m)
    loose = sorted(set(names) - held)
    print(kind, len(names), "parts;", "all held" if not loose else "NOT HELD: " + ", ".join(loose))
    return loose


if __name__ == "__main__":
    bad = [n for k in (sys.argv[1:] or ["mobile", "overhead"]) for n in check(k)]
    sys.exit(1 if bad else 0)
