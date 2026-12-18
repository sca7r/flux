"""Runs the physics again on saved plans (after a change to the drives or the model), keeps the plan, then redoes hose physics and the viewer file.
python rerun_physics.py overhead_pipes mobile ...   Prints how far the weld tip moved compared with the previous run."""
import sys, pickle, subprocess, numpy as np, weld as w
for key in sys.argv[1:]:
    kind = key.split("_")[0]; w.use(kind); f = f"assets/run_{key}.pkl"; D = pickle.load(open(f, "rb"))
    Q, tq = w.run(kind, w.model(kind, D["R"], D["p"], D["shapes"], D["clamps"]), D["T"], D["S"]); dr = w.run.drive
    moved = max(1e3 * np.linalg.norm(w.tips(kind, Q[i:j:10]) - w.tips(kind, D["Q"][i:j:10]), axis=1).max() for _, i, j, _ in D["welds"])
    print(f"{key}: slide drive peak torque {dr.peak.round(2)} N m, weld tip moved at most {moved:.3f} mm vs the previous run", flush=True)
    D["Q"] = Q; pickle.dump(D, open(f, "wb"))
    no = key[len(kind):]
    subprocess.run([sys.executable, "cable.py", kind, "0", no], check=True, stdout=subprocess.DEVNULL)
    if kind == "mobile" and __import__("os").path.exists(f"assets/run_{key}_2.pkl"): subprocess.run([sys.executable, "cable.py", kind, "0", no + "_2"], check=True, stdout=subprocess.DEVNULL)
    subprocess.run([sys.executable, "show.py", key], check=True)
