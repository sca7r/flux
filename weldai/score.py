"""Scores the weld AI on tests.json: does it pick the right seams, ask when it must, refuse what it cannot do?
   python score.py              (all cases)      python score.py tube_water hindi_tube   (only these)
Writes score_<model>.json with every answer, to compare models or prompts later."""
import sys, json, time, weld_ai as w
T = json.load(open("tests.json", encoding="utf-8")); only = sys.argv[1:]
def judge(c, a, bad):
    """'pass' or what went wrong."""
    got, asked = sorted({x["seam"] for x in a["welds"]}), bool(a["questions"])
    if c["expect"] == "ask": return "pass" if asked else f"should have asked, welded {got}"
    if c["expect"] == "refuse": return "pass" if asked or not got or bad else f"should have refused or asked, welded {got}"
    if asked: return "asked instead of welding: " + " | ".join(a["questions"])
    if bad: return "checker refused 3 times: " + "; ".join(bad)
    return "pass" if got in [sorted(e) for e in c["expect"]] else f"wrong seams {got}, want {' or '.join(map(str, c['expect']))}"
out, ok = [], 0
for c in T["cases"]:
    if only and c["id"] not in only: continue
    t = time.time()
    try: a, bad, _, _ = w.plan(T["part"], c["words"]); r = judge(c, a, bad)
    except (ValueError, KeyError, TypeError) as e: a, r = None, f"broken answer: {e}"
    ok += r == "pass"; out.append(dict(id=c["id"], result=r, seconds=round(time.time() - t), answer=a))
    print(f"{'PASS' if r == 'pass' else 'FAIL'}  {c['id']:<20} {out[-1]['seconds']:>4} s  {'' if r == 'pass' else r}", flush=True)
print(f"\n{w.MODEL}: {ok} of {len(out)} right ({100 * ok / max(len(out), 1):.0f} %)")
json.dump(dict(model=w.MODEL, right=ok, of=len(out), cases=out), open(f"score_{w.MODEL.replace(':', '_').replace('/', '_')}.json", "w", encoding="utf-8"), indent=1, ensure_ascii=False)
