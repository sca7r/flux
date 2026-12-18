"""Flux CAD -> meshes, masses and joint data for the simulator. Units: metres."""
import sys, json, numpy as np, trimesh, pickle
import os; _C = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cad"); sys.path[:0] = [os.path.join(_C, "shim"), _C]
import flux_arm as a
SKIP = ("Torch_cable", "Cable_wrist", "Cable_pedestal", "Encoder_magnet")               # cables that cross a joint
NOHIT = ("Screws", "Cable", "Nuts", "Bearing", "Belt", "magnet", "Magnet", "Welding_wire", "Torch_cable")  # hidden or touching parts, left out of collision checks
meta, hit = {}, {}
def mesh(p, tol):
    v, t = p["shape"].w.tessellate(tol, .45)
    m = trimesh.Trimesh([(q.x / 1000, q.y / 1000, q.z / 1000) for q in v], t, process=False); m.merge_vertices(); return m
for link in a.CHAIN:
    groups, pts = {}, []
    for n, p in a.parts.items():
        if p["link"] != link: continue
        m = mesh(p, .6 if n.startswith(("Screws", "Cable")) else .25)
        lo, hi = m.bounds; c = p["shape"].CenterOfGravity
        pts.append((p["mass"], np.array([c.x, c.y, c.z]) / 1000, hi - lo))
        if not any(k in n for k in NOHIT): hit.setdefault(link, {})[n] = (m.vertices, m.faces)
        if not n.startswith(SKIP): groups.setdefault(p["colour"], []).append(m)
    # torch hose, 0.4 kg/m: the wrist carries half of the part that hangs below the balancer
    if link == "tool": pts.append((.13, np.array([a.TX, a.TY, 20]) / 1000, np.full(3, .05)))
    M = sum(q[0] for q in pts); com = sum(q[0] * q[1] for q in pts) / M; I = np.zeros((3, 3))
    for q, c, e in pts:                                                    # each part as a solid box of its own size
        r = c - com; I += q * ((r @ r) * np.eye(3) - np.outer(r, r)) + q / 12 * np.diag([e[1]**2 + e[2]**2, e[0]**2 + e[2]**2, e[0]**2 + e[1]**2])
    meta[link] = dict(mass=M, com=com.tolist(), inertia=I.tolist(), meshes=[])
    for k, (col, ms) in enumerate(groups.items()):
        t = trimesh.util.concatenate(ms); f = len(t.faces)
        if f > 60000: t = t.simplify_quadric_decimation(face_count=60000)
        t.export(f"assets/{link}_{k}.stl"); meta[link]["meshes"].append(dict(file=f"{link}_{k}.stl", rgb=col))
ax = {j: dict(p=[v / 1000 for v in (p.x, p.y, p.z)], a=[s * v for v in (d.x, d.y, d.z)]) for j, (p, d, s) in a.AXES.items()}
meta["geom"] = dict(axes=ax, tip=[v / 1000 for v in a.TIP], wire=[a.W45.x, 0, a.W45.z], H=a.SHOULDER_H / 1000, EZ=a.EZ / 1000, pose=a.POSE)
json.dump(meta, open("assets/arm.json", "w"), indent=1)
pickle.dump(hit, open("assets/hit.pkl", "wb"))
print({k: round(v["mass"], 2) for k, v in meta.items() if k != "geom"}, meta["geom"]["tip"])
