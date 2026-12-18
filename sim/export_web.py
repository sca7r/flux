"""Recorded runs -> files for the browser demo (web/). Per run: the MuJoCo scene (XML) and, 25 times a second,
the joint angles, the hose shape and the laser. The browser runs MuJoCo on the joint angles itself.
python export_web.py   (from sim/, after show.py has packed the runs)"""
import os, re, json, numpy as np, mujoco as mj, hose, kin, moving
from show import Show
import see
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "web", "assets")
RUNS = dict(overhead_pipes="Flux Gantry · pipes part", overhead="Flux Gantry · demo part", mobile_pipes="Flux Bench · pipes part", mobile="Flux Bench · demo part")
EVERY = 2                                                                 # recorded every 20 ms, shown every 40 ms
TAGS = ["move", "look", "scan", "slide", "out", "preflow", "turn", "in", "weld"]


def export(key):
    s = Show(key); spec = __import__("weld").model(s.kind, s.D["R"], s.D["p"], s.D["shapes"], s.D["clamps"], compiled=False)
    xml = spec.to_xml()
    xml = re.sub(r'meshdir="[^"]*"', 'meshdir="meshes"', xml)            # the browser keeps the meshes in meshes/
    open(f"{OUT}/{key}.xml", "w", encoding="utf-8").write(xml)
    K = range(0, s.n, EVERY); seams = [t[5:] for t in sorted(s.first, key=s.first.get)]         # in welding order
    code = [TAGS.index("weld") + seams.index(s.tag[k][5:].rstrip("ab")) if s.tag[k].startswith("weld") else TAGS.index(s.tag[k]) for k in K]
    hoses, rings, lasers = [], [], []
    for k in K:
        sc = mj.MjvScene(s.m, maxgeom=400); s.pose(k); s.extras(sc, k)   # same drawing as the desktop viewer: read its hose and laser rods back
        caps = [(sc.geoms[i].pos.copy(), sc.geoms[i].mat.reshape(3, 3)[:, 2].copy(), sc.geoms[i].size[2], sc.geoms[i].rgba.copy()) for i in range(sc.ngeom) if sc.geoms[i].type == mj.mjtGeom.mjGEOM_CAPSULE]
        hose_c = caps[:13 * bool(hose.TURNS) + len(s.hose[k])]; laser_c = [c for c in caps if c[3][0] > .1 and c[3][3] < .99]   # hose first; laser rays are see-through
        ends = lambda C: np.array([C[0][0] - C[0][1] * C[0][2]] + [c[0] + c[1] * c[2] for c in C]) if C else np.zeros((0, 3))
        nring = 14 if hose.TURNS else 0
        rings.append(ends(hose_c[:nring - 1]) if nring else np.zeros((0, 3))); hoses.append(ends(hose_c[nring - 1:] if nring else hose_c))
        l = np.zeros(48)                                                  # lens, then where each of up to 15 rays ends (on the steel while scanning)
        if laser_c: e = ends(laser_c)[1:]; l[:3] = ends(laser_c)[0]; l[3:] = np.r_[e, np.repeat(e[-1:], 15 - len(e), 0)].ravel()
        lasers.append(l)
    check = []
    for j in (0, len(K) // 3, 2 * len(K) // 3):                           # where the torch tip is: the browser test compares against this
        s.pose(K[j]); check.append([j, *map(float, s.d.xpos[s.tip])] + [[n, *map(float, x), *map(float, q)] for n, x, q in s.spin])   # + moving parts, for the JS port
    nh, nr = {len(h) for h in hoses}, {len(r) for r in rings}
    assert len(nh) == 1 and len(nr) == 1, (nh, nr)
    Q = s.Q[::EVERY].astype(np.float32)
    blob = b"".join(a.astype(np.float32).tobytes() for a in (Q, np.array(hoses), np.array(rings), np.array(lasers)))
    open(f"{OUT}/{key}.bin", "wb").write(blob)
    setups = [dict(frame=at // EVERY, R=np.asarray(R).tolist(), p=np.asarray(p).tolist()) for at, R, p in s.D["setups"]]
    meta = dict(moving=moving.load(s.kind), title=RUNS[key], frames=len(Q), dt=.02 * EVERY, nq=int(Q.shape[1]), hose=nh.pop(), ring=nr.pop(), code=code, tags=TAGS, seams=seams,
                setups=setups, tip=s.m.body("wire_tip").name, hose_r=hose.R_HOSE, bytes=len(blob), check=check)
    json.dump(meta, open(f"{OUT}/{key}.json", "w"), separators=(",", ":"))
    print(key, len(Q), "frames,", round(len(blob) / 1e6, 1), "MB,", len(seams), "seams")


if __name__ == "__main__":
    os.chdir(os.path.dirname(os.path.abspath(__file__))); os.makedirs(OUT, exist_ok=True)
    json.dump(RUNS, open(f"{OUT}/runs.json", "w", encoding="utf-8"), ensure_ascii=False, indent=1)
    for k in RUNS: export(k)
