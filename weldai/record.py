"""Records every weld AI job, so the model can be trained on them later. One small compressed file per job in weldai/recordings.
   python record.py            asks how the welds of finished jobs turned out
   python record.py export     writes train.jsonl: only jobs where every weld was good, and of the same job done twice only the one that used less wire and time"""
import sys, os, json, gzip, glob, datetime
DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "recordings")


def write(path, job):
    tmp = path + ".tmp"                                                  # whole file or no file, also when the power goes
    with gzip.open(tmp, "wt", encoding="utf-8") as f: json.dump(job, f, ensure_ascii=False)
    os.replace(tmp, path)


def read(path):
    with gzip.open(path, "rt", encoding="utf-8") as f: return json.load(f)


def jobs(): return [(p, read(p)) for p in sorted(glob.glob(os.path.join(DIR, "*.json.gz")))]


def save(part, words, model, system, turns, approved, why="", welds=()):
    """turns: one per question round, each with the prompt and every answer the model tried (weld_ai.plan fills this in)."""
    os.makedirs(DIR, exist_ok=True); now = datetime.datetime.now()
    path = os.path.join(DIR, now.strftime("%Y-%m-%d_%H-%M-%S-%f") + ".json.gz")
    write(path, dict(time=now.isoformat(), part=os.path.basename(part), words=words, model=model, system=system, turns=turns, approved=approved, why_not=why, uses={k: round(sum(w.get(k, 0) for w in welds), 1) for k in ("seconds", "wire_g", "gas_l", "energy_wh")}, result=None))
    return path


def add_result(path, welds):
    """welds: [{seam, good, size_mm, note}]. The robot's job manager can add what it measured, such as volts and amps, to each one."""
    write(path, dict(read(path), result=welds))


def examples(job):
    """Training chats from one job: what the model was asked, and the answer that turned out right."""
    if not job["approved"] or not job["result"] or not all(w["good"] for w in job["result"]): return []
    return [dict(messages=[dict(role="system", content=job["system"]), dict(role="user", content=t["prompt"]), dict(role="assistant", content=t["attempts"][-1]["answer"])]) for t in job["turns"]]


def ask_results():
    todo = [(p, j) for p, j in jobs() if j["approved"] and j["result"] is None]
    if not todo: print("No jobs are waiting for a result.")
    for path, job in todo:
        print(f"\n{job['time'][:16].replace('T', ' ')}  {job['part']}: {job['words']}")
        if not input("Has this job been welded? (yes/no) > ").strip().lower().startswith("y"): continue
        out = []
        for w in json.loads(job["turns"][-1]["attempts"][-1]["answer"])["welds"]:
            a = ""
            while a[:1] not in ("g", "b"): a = input(f"  {w['seam']}, leg {w['leg_mm']} mm: good or bad? > ").strip().lower()
            size = None
            while size is None:
                try: size = float(input("  Measured weld size in mm (Enter if not measured) > ").strip().replace(",", ".") or 0)
                except ValueError: pass
            out.append(dict(seam=w["seam"], good=a[0] == "g", size_mm=size or None, note="" if a[0] == "g" else input("  What went wrong? > ").strip()))
        add_result(path, out); print("  saved")


def export(path="train.jsonl"):
    all_ = jobs(); good = {}
    for _, j in all_:                                                    # the same job done well twice: learn from the cheaper one
        k = j["part"], j["words"].strip().lower(); c = j["uses"]["wire_g"], j["uses"]["seconds"]
        if (e := examples(j)) and (k not in good or c < good[k][0]): good[k] = c, e
    with open(path, "w", encoding="utf-8") as f:
        for _, es in good.values():
            for e in es: f.write(json.dumps(e, ensure_ascii=False) + "\n")
    print(f"{len(all_)} jobs recorded, {len(good)} different ones with only good welds -> {sum(len(e) for _, e in good.values())} training examples in {path}")


if __name__ == "__main__": export() if sys.argv[1:] == ["export"] else ask_results()
