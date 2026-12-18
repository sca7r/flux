"""Flux CAD -> urdf/flux_mobile.urdf and urdf/flux_overhead.urdf (metres, kg, rad)."""
import sys, json, pickle, numpy as np, trimesh, shutil, glob
import os; _C = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cad"); sys.path[:0] = [os.path.join(_C, "shim"), _C]
import flux_rigs as r, kin, ik
NOHIT = ("Screws",)
# joint torque limits: belt teeth set J1-J3, motor rating sets J4-J6 (N.m); speeds are software limits (rad/s)
EFF, VEL = [13.1, 40.0, 19.0, 5.0, 5.0, 5.0], [1.5, 1.2, 1.5, 2.5, 2.5, 2.5]
f3 = lambda v: " ".join("%.6f" % x for x in v)
def tess(p, tol):
    v, t = p["shape"].w.tessellate(tol, .5); m = trimesh.Trimesh([(q.x / 1000, q.y / 1000, q.z / 1000) for q in v], t, process=False); m.merge_vertices(); return m
def link(name, vis, mass, com, I, org=(0, 0, 0)):
    o = np.array(org); s = f'  <link name="{name}">\n    <inertial><origin xyz="{f3(np.array(com)-o)}"/><mass value="{mass:.5f}"/>' \
        f'<inertia ixx="{I[0][0]:.8f}" ixy="{I[0][1]:.8f}" ixz="{I[0][2]:.8f}" iyy="{I[1][1]:.8f}" iyz="{I[1][2]:.8f}" izz="{I[2][2]:.8f}"/></inertial>\n'
    for file, col in vis:
        s += f'    <visual><origin xyz="{f3(-o)}"/><geometry><mesh filename="meshes/{file}"/></geometry><material name="{file[:-4]}"><color rgba="{f3(col)} 1"/></material></visual>\n'
    return s + "  </link>\n"
def solid(ps):
    """mass, centre, inertia of a list of (mesh, mass), each taken as a box"""
    M = sum(m for _, m in ps); B = [(m, q.bounds.mean(0), np.ptp(q.bounds, axis=0)) for q, m in ps]; c = sum(m * x for m, x, _ in B) / M; I = np.zeros((3, 3))
    for m, x, e in B: d = x - c; I += m * ((d @ d) * np.eye(3) - np.outer(d, d)) + m / 12 * np.diag([e[1]**2 + e[2]**2, e[0]**2 + e[2]**2, e[0]**2 + e[1]**2])
    return M, c, I
MM = ("a", "b", "size", "centre", "at", "origin", "fixed", "moving", "wheel", "dancer", "saddle", "entry", "end", "ends", "gap", "r", "rd", "rs", "length", "width", "thick")   # mm in the CAD
MOVING = dict(mobile=["carriage"], overhead=["bridge", "carriage"])
def cell(kind):
    rig, _ = getattr(r, kind)(); out, hit = {}, {}; rig.parts.pop("Hose_wind", None)                    # that part of the hose moves with J1: the viewer draws it
    lk = lambda g: g if g in MOVING[kind] else "cell"
    mv = []                                                               # parts that turn or bend as the axes move: moving.py poses them every frame
    for n in [n for n, p in rig.parts.items() if "moving" in p]:
        p = rig.parts.pop(n); e = dict(name=n, link=lk(p["group"]), rgb=list(p["colour"]))
        e.update({k: (np.array(v, float) / 1000).tolist() if k in MM else (lk(v) if k.endswith("_link") else v) for k, v in p["moving"].items()})
        if e["type"] in ("spin", "dancer"):
            m = tess(p, .3); hit.setdefault(e["link"], {})[n] = (m.vertices, m.faces)   # collisions at rest: they only turn
            m.vertices = np.asarray(m.vertices) - e.get("at", e["centre"]); e["file"] = f"{kind}_mv_{n}.stl"; m.export("urdf/meshes/" + e["file"])
        mv.append(e)
    json.dump(mv, open(f"assets/moving_{kind}.json", "w"), indent=1)
    kit = [(n, tess(p, .5), p) for n, p in rig.parts.items() if p["group"] == "shoulder"]              # parts this rig adds to the arm's turning shoulder
    for n, m, p in kit: rig.parts.pop(n); m.vertices = np.asarray(m.vertices) * [1, -1, -1] + [0, 0, (r.TH + r.HANG) / 1000]; hit.setdefault("shoulder", {})[n] = (m.vertices, m.faces)
    for g in ["cell"] + MOVING[kind]:
        ps = [(n, p) for n, p in rig.parts.items() if (p["group"] if p["group"] in MOVING[kind] else "cell") == g]
        ms = [(n, tess(p, .5), p) for n, p in ps]; cols = {}
        for n, m, p in ms: cols.setdefault(p["colour"], []).append(m); hit.setdefault(g, {})[n] = (m.vertices, m.faces)
        vis = []
        for k, (c, l) in enumerate(cols.items()): fn = f"{kind}_{g}_{k}.stl"; trimesh.util.concatenate(l).export("urdf/meshes/" + fn); vis.append((fn, c))
        out[g] = (vis, *solid([(m, p["mass"]) for n, m, p in ms]))
    return out, hit, kit
def with_kit(m, kit, kind):
    """Shoulder link plus the parts this rig bolts to it."""
    M, c, I = solid([(q, p["mass"]) for _, q, p in kit]); c0 = np.array(m["com"]); T = M + m["mass"]; C = (M * c + m["mass"] * c0) / T; J = lambda k, d: k * ((d @ d) * np.eye(3) - np.outer(d, d))
    trimesh.util.concatenate([q for _, q, _ in kit]).export(f"urdf/meshes/{kind}_shoulder_kit.stl")
    return dict(mass=T, com=C, inertia=np.array(m["inertia"]) + J(m["mass"], c0 - C) + I + J(M, c - C), meshes=m["meshes"] + [dict(file=f"{kind}_shoulder_kit.stl", rgb=(.12, .13, .15))])
hits = {}
for f in glob.glob("assets/*.stl"): shutil.copy(f, "urdf/meshes/")
for kind in ("mobile", "overhead"):
    c, hits[kind], kit = cell(kind); s = f'<?xml version="1.0"?>\n<robot name="flux_{kind}">\n  <mujoco><compiler strippath="false" balanceinertia="true" discardvisual="false" fusestatic="false"/></mujoco>\n  <link name="world"/>\n'
    s += link("cell", *c["cell"]) + '  <joint name="cell_fixed" type="fixed"><parent link="world"/><child link="cell"/></joint>\n'
    par = "cell"
    for g, ax, lim in ([("carriage", "1 0 0", r.TABLE_TRAVEL)] if kind == "mobile" else [("bridge", "1 0 0", r.TRAVEL_X), ("carriage", "0 1 0", r.TRAVEL_Y)]):
        s += link(g, *c[g]) + f'  <joint name="slide_{"x" if ax[0] == "1" else "y"}" type="prismatic"><parent link="{par}"/><child link="{g}"/><axis xyz="{ax}"/><limit lower="{-lim/1000}" upper="{lim/1000}" effort="200" velocity="0.3"/></joint>\n'; par = g
    xyz, rpy = ((0, r.ARM_Y / 1000, r.TH / 1000 + kin.G["H"]), (0, 0, np.pi / 2)) if kind == "mobile" else ((0, 0, (r.TH + r.HANG) / 1000), (np.pi, 0, 0))
    B = [(m["file"], m["rgb"]) for m in kin.M["base"]["meshes"]]; s += link("arm_base", B, *[kin.M["base"][k] for k in ("mass", "com", "inertia")])
    s += f'  <joint name="arm_mount" type="fixed"><parent link="{par}"/><child link="arm_base"/><origin xyz="{f3(xyz)}" rpy="{f3(rpy)}"/></joint>\n'
    prev, po = "arm_base", np.zeros(3)
    for i, l in enumerate(kin.LINKS[1:]):
        p, a = kin.AX[i]; m = with_kit(kin.M[l], kit, kind) if l == "shoulder" and kit else kin.M[l]; s += link(l, [(q["file"], q["rgb"]) for q in m["meshes"]], m["mass"], m["com"], m["inertia"], p)
        s += f'  <joint name="J{i+1}" type="revolute"><parent link="{prev}"/><child link="{l}"/><origin xyz="{f3(p-po)}"/><axis xyz="{f3(a)}"/><limit lower="{ik.LIM[i,0]:.5f}" upper="{ik.LIM[i,1]:.5f}" effort="{EFF[i]}" velocity="{VEL[i]}"/></joint>\n'; prev, po = l, p
    ax = kin.WIRE; s += '  <link name="wire_tip"/>\n' + f'  <joint name="tip_fixed" type="fixed"><parent link="tool"/><child link="wire_tip"/><origin xyz="{f3(kin.TIP-po)}" rpy="0 {np.pi-np.pi/4:.8f} 0"/></joint>\n</robot>\n'
    open(f"urdf/flux_{kind}.urdf", "w").write(s)
pickle.dump(hits, open("assets/cells.pkl", "wb"))
