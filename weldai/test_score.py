"""Checks the scorer with stand-in models: one that always answers right must get 100 %, one that always welds S3 must not."""
import json, threading, http.server, subprocess, sys, os
T = json.load(open("tests.json", encoding="utf-8")); mode = {}
def answer(words):
    c = next(c for c in T["cases"] if c["words"] in words)
    if mode["m"] == "s3": seams = ["S3"]
    elif c["expect"] in ("ask", "refuse"): return dict(understood="", questions=["Which material, and which seams?"], welds=[])
    else: seams = c["expect"][0]
    return dict(understood="", questions=[], material="mild steel", welds=[dict(seam=s, leg_mm=3, wire_speed_m_min=6.2 if s not in ("S8", "S9") else 5.6, volts=18.2, reason="") for s in seams])
class H(http.server.BaseHTTPRequestHandler):
    def do_POST(s):
        m = json.loads(s.rfile.read(int(s.headers["content-length"])))["messages"]; b = json.dumps(dict(message=dict(content=json.dumps(answer(m[1]["content"]))))).encode(); s.send_response(200); s.end_headers(); s.wfile.write(b)
    def log_message(s, *a): pass
srv = http.server.HTTPServer(("127.0.0.1", 0), H); threading.Thread(target=srv.serve_forever, daemon=True).start()
for m, want in (("right", "40 of 40"), ("s3", None)):
    mode["m"] = m; r = subprocess.run([sys.executable, "score.py"], capture_output=True, text=True, env=dict(os.environ, OLLAMA_URL=f"http://127.0.0.1:{srv.server_port}", WELD_MODEL="fake"))
    last = r.stdout.strip().splitlines()[-1]; print(m, "->", last); assert (want in last) if want else ("40 of 40" not in last and " 0 of" not in last), r.stdout[-2000:] + r.stderr[-2000:]
print("scorer ok"); os.remove("score_fake.json")
