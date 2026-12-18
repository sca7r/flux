"""Whole job: pictures -> part position -> laser scan -> weld plan -> physics run. The part is put down at random; the software is never told where."""
import os, sys, time, datetime, pickle, numpy as np, see, cable, weld as w, kin, hose, part
from scipy.spatial.transform import Rotation as Rn
FAT = .001                                                               # plan with every obstacle 1 mm bigger all round
def run_job(kind, yaw, x, y, seed, play=0., tack=.0015, keep=False, log=lambda *a: None, only=None, part_no="", name="demo", rec=None):
    only = only and [n.rstrip("ab") for n in only]; part_no = ("" if name == "demo" else "_" + name) + part_no; w.use(kind); rng = np.random.default_rng(seed); make = part.PARTS[name]; steel, clamps, seams = make(); z = .90 if kind == "mobile" else .85; Rt, pt = Rn.from_euler("z", yaw, degrees=True).as_matrix(), np.array([x, y, z]); extra = clamps + ([w.RISER] if z > .86 else []); boxes = steel + extra
    g = rng.uniform(-tack, tack, 4); steelT, _, seamsT = make(tack=g); true = steelT + extra; fat = part.grow(boxes, FAT)        # the real part: pieces tacked a little out of place
    robot = see.Robot(rng, play=play); robot.up = 1. if kind == "mobile" else -1.; m = w.model(kind, Rt, pt, steelT, clamps); t0 = time.time()
    rec = {} if rec is None else rec; pics, tries = rec["pics"], rec["tries"] = [], []; rec["part"] = (x, y, np.radians(yaw)); X, looks, rgb = see.look_around(kind, m, robot, rng, pics); f = see.find_part(kind, X, boxes, z - .85, rng)
    if f is None: return dict(ok=0, why="part not found")
    v = rec["found"] = f[0]; R, p = Rn.from_euler("z", v[2]).as_matrix(), np.array([v[0], v[1], z]); out = dict(ok=0, cam_mm=1e3 * np.hypot(v[0] - x, v[1] - y), cam_deg=abs((np.degrees(v[2]) - yaw + 180) % 360 - 180)); log("found the part, off by %.1f mm %.1f deg" % (out["cam_mm"], out["cam_deg"]))
    _, _, seams = make(turn=v[2]); _, _, seamsT = make(tack=g, turn=v[2])      # split round seams at the same place in the room, however the part lies
    hang = cable.Rehearsal(kind, R, p, boxes, []); want = [x["name"] for x in seams if not only or x["name"] in only]
    if only: seams = [x for x in seams if x["name"] in only or any(x.get("body", x["name"].split(", ")[-1]) == o.get("body", o["name"].split(", ")[-1]) for o in seams if o["name"] in only)]      # second setup: the left-over seams, and their neighbours for measuring
    got, scans, blind = see.scan_job(kind, R, p, seams, steel, fat, robot, (Rt, pt, true), rng, hang=hang, tries=tries); rec["true"] = {s["name"]: s for s in seamsT}, Rt, pt; seams, real_steel = see.settle(seams, got, R, p, lambda g: make(tack=g, turn=v[2])); fat = part.grow(real_steel + extra, FAT); fixed = see.correct(seams, got, R, p); fixed = [x for x in fixed if x["name"] in want]; log("scanned %d spots, missed %s, %.0f s" % (len(got), [(seams[i]["name"], f) for i, f in blind], time.time() - t0))
    stops, left = w.plan(kind, R, p, w.HOME, fixed, fat, log, hang); log("planned in %.0f s, left over: %s" % (time.time() - t0, [s["name"] for s in left])); out["left"] = [s["name"] for s in left] + [n for n in want if n not in [q["name"] for q in fixed]]
    if not stops: return dict(out, why="no weld plan")
    first, last = [], None                                               # looking and scanning are run too, not only the welding
    for i, (sl, q) in enumerate(looks):                                  # the arm keeps its looking pose while the slide moves
        segs = []
        if last is None or not np.allclose(q, last):
            pl = w.Planner(kind, R, p, fat, sl); g = pl.travel(w.HOME if last is None else last, q)
            if g is None: return dict(out, why="look pose blocked")
            segs = [("move", g)]
        segs.append(("hold", q, .4, "look")); last = q
        if i == len(looks) - 1:
            g = w.Planner(kind, R, p, fat, sl).travel(q, w.HOME)
            if g is None: return dict(out, why="look pose blocked")
            segs.append(("move", g))
        first.append((sl, segs))
    for sl, segs in scans: first.append((sl, [("move", s[1]) if s[0] == "scan-move" else ("hold", s[1], .3, "scan") for s in segs]))
    T, S, tag, welds = w.whole(kind, first + stops); Q, tq = w.run(kind, m, T, S); off = Q.shape[1] - 6; real = {s["name"]: s for s in seamsT}; dev = {}
    for n, i, j, P in welds: dev[n] = 1e3 * part.off_path(w.tips(kind, Q[i:j:10], robot.err), part.path(real[n.rstrip("ab")], .002)[0] @ Rt.T + pt).max()
    bad = {}                                                             # true arm against the true part, every 20 ms
    for sl in dict.fromkeys(x[0] for x in first + stops):
        pl = w.Planner(kind, Rt, pt, true, sl); pl.touch = True
        for i in range(0, len(Q), 10):
            if tag[i] != "slide" and np.allclose(S[i], sl) and not pl.free(Q[i][off:] + robot.err(Q[i][off:]), "near" if tag[i] in ("in", "out", "preflow") or tag[i].startswith("weld") else "travel"): bad[tag[i]] = bad.get(tag[i], 0) + 1
    out.update(ok=int(not out["left"] and not bad), stops=len(stops), plan_mm={n: round(float(1e3 * part.off_path(w.tips(kind, np.c_[S[i:j:10, :off], T[i:j:10]]), part.path(real[n.rstrip("ab")], .002)[0] @ Rt.T + pt).max()), 2) for n, i, j, _ in welds}, weld_mm=max(dev.values()), bad=bad, torque=(tq.max(0) / w.TMAX).round(2).tolist(), time_s=len(T) * .002, dev={k: round(float(v), 2) for k, v in dev.items()})
    rec.update(Q=Q[::10], tag=np.array(tag)[::10], dev=dev)
    if keep and not part_no.endswith("_2") and os.path.exists(old := f"assets/run_{kind}{part_no}_2.pkl"): os.remove(old)      # the second setup of an earlier job does not belong to this one
    if keep: pickle.dump(dict(Q=Q, T=T, S=S, tag=np.array(tag), R=Rt, p=pt, welds=welds, shapes=steelT, clamps=clamps, rgb=rgb), open(f"assets/run_{kind}{part_no}.pkl", "wb"))
    return out
def save(kind, name, seed, rec, o):
    """Everything an AI could learn looking, scanning and welding from, with the true answers only a simulator knows: one compressed file per job. Read it with numpy.load."""
    os.makedirs("recordings", exist_ok=True); f = f"recordings/{datetime.datetime.now():%Y-%m-%d_%H-%M-%S}_{kind}_{name}.npz"; P, S = rec["pics"], rec["tries"]; off = []
    for n, at, _, _, _, c in S: s, Rt, pt = rec["true"]; q, t, _, _ = see.spot(s[n], at); d = None if c is None else (np.asarray(c) - pt) @ Rt - q; off.append(np.nan if c is None else 1e3 * np.linalg.norm(d - (d @ t) * t))
    prof = np.full((len(S), 121, 2), np.nan, np.float32)
    for i, s in enumerate(S): prof[i, :len(s[4])] = s[4]
    np.savez_compressed(f, seed=seed, why=str(o.get("why", "")), time_s=o.get("time_s", np.nan), contacts=sum(o.get("bad", {}).values()), part_true=rec["part"], part_found=(lambda x, y, r: (x, y, r % (2 * np.pi)))(*rec.get("found", [np.nan] * 3)),
        pic_rgb=np.array([p[2] for p in P]), pic_depth=np.array([p[3] for p in P], np.float16), pic_slide=np.array([p[0] for p in P]), pic_joints=np.array([p[1] for p in P]),
        scan_seam=np.array([s[0] for s in S], str), scan_place=np.array([s[1] for s in S]), scan_slide=np.array([s[2] for s in S]), scan_joints=np.array([s[3] for s in S]), scan_profile=prof, scan_seen=np.array([s[5] is not None for s in S]), scan_error_mm=np.array(off),
        motion=np.asarray(rec.get("Q", []), np.float32), motion_step=np.asarray(rec.get("tag", []), str), weld_name=np.array(list(rec.get("dev", {})), str), weld_error_mm=np.array(list(rec.get("dev", {}).values()), float))
    print(f"   recorded {f}, {os.path.getsize(f) / 1e6:.1f} MB", flush=True)
if __name__ == "__main__":
    kind, n, seed = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]); name = sys.argv[4] if len(sys.argv) > 4 else "demo"; g = np.random.default_rng(seed); failed = False; show = lambda *a: print("  ", *a, flush=True)
    short = lambda o, t: print("  ", {k: (round(float(v), 2) if isinstance(v, (float, np.floating)) else v) for k, v in o.items()}, "[%.0f s]" % (time.time() - t), flush=True)
    for i in range(n):
        yaw, x = g.uniform(0, 360), g.uniform(-.25, .25); y = g.uniform(.13, .15) if kind == "mobile" else g.uniform(-.12, .12); t = time.time()
        print("%s: part put at (%+.0f, %+.0f) mm, turned %.0f deg" % (kind, x * 1e3, y * 1e3, yaw), flush=True); rec = {}; o = run_job(kind, yaw, x, y, seed * 100 + i, keep=i == 0, log=show, name=name, rec=rec); short(o, t); save(kind, name, seed * 100 + i, rec, o); failed |= bool(o.get("why") or o.get("bad"))
        if kind == "mobile" and o["left"]:                               # table rig: the operator turns the part by hand (never exactly), the robot finds it again
            print("   OPERATOR: turn the part half a turn, then press start. Still to weld:", o["left"], flush=True); t = time.time(); rec = {}
            o = run_job(kind, yaw + 180 + g.uniform(-6, 6), x + g.uniform(-.02, .02), y, seed * 100 + i, keep=i == 0, log=show, name=name, only=o["left"], part_no="_2", rec=rec); short(o, t); save(kind, name + "_2", seed * 100 + i, rec, o); failed |= bool(o.get("why") or o.get("bad"))
    sys.exit(failed)                                                     # no plan, or the arm touched something: run_job.sh stops here
