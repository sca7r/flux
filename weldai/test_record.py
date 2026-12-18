"""A recorded job must come back unchanged, be small, and reach the training file only when every weld was good."""
import json, os, tempfile, builtins, record, weld_ai as w
good = json.load(open("examples/ex1.json", encoding="utf-8")); bad = json.loads(json.dumps(good)); bad["welds"][0]["volts"] = 40
ask = dict(understood="", questions=["Which material?"], welds=[])
with tempfile.TemporaryDirectory() as d:
    record.DIR = os.path.join(d, "recordings"); answers = [json.dumps(x) for x in (ask, bad, good)]; w.call = lambda M: answers.pop(0)
    log = []; w.plan("demo_part.step", "Weld the tube", log=log); a, why, _, _ = w.plan("demo_part.step", "Weld the tube", [("Which material?", "Mild steel, für Wasser")], log=log)
    assert not why and "amps" in a["welds"][0]
    save = lambda ok: record.save("demo_part.step", "Weld the tube", "m", w.SYSTEM, log, ok, "", a["welds"])
    p = save(True); job = record.read(p); assert job["turns"] == log and not record.examples(job)                 # no result yet
    assert [len(t["attempts"]) for t in log] == [1, 2] and "volts" in log[1]["attempts"][0]["refused"][0]
    raw, size = len(json.dumps(job).encode()), os.path.getsize(p); assert size < raw / 2, (size, raw)
    no, failed = save(False), save(True); typed = iter(["yes", "what?", "good", "3 mm", "3,1", "yes", "bad", "", "a hole"]); real, builtins.input = builtins.input, lambda *_: next(typed)
    try: record.ask_results()
    finally: builtins.input = real
    assert record.read(p)["result"] == [dict(seam="S3", good=True, size_mm=3.1, note="")] and record.read(failed)["result"][0]["note"] == "a hole" and record.read(no)["result"] is None
    dear = record.read(p); dear["uses"]["wire_g"] *= 2; dear["system"] = "dear"; record.write(os.path.join(record.DIR, "0.json.gz"), dear)      # same job, more wire: must not be learned
    assert 10 < job["uses"]["wire_g"] < 11 and job["uses"]["energy_wh"] > 0, job["uses"]
    out = os.path.join(d, "train.jsonl"); record.export(out); L = [json.loads(x) for x in open(out, encoding="utf-8")]
    assert len(L) == 2 and L[0]["messages"][0]["content"] != "dear" and json.loads(L[0]["messages"][2]["content"])["questions"] and json.loads(L[1]["messages"][2]["content"]) == good and "für Wasser" in L[1]["messages"][1]["content"]
print(f"recorder ok, one job: {raw / 1000:.1f} kB -> {size / 1000:.1f} kB")
