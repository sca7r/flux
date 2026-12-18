"""Talks to a stand-in for Ollama: the first plan breaks a rule, the second is good. Checks the request, the refusal and the retry. Says nothing about how clever the real model is."""
import json, threading, http.server, copy, weld_ai as w
good = json.load(open("ex1.json", encoding="utf-8")) if __import__("os").path.exists("ex1.json") else json.load(open("examples/ex1.json", encoding="utf-8")); bad = copy.deepcopy(good); bad["welds"][0]["volts"] = 40; seen = []
class H(http.server.BaseHTTPRequestHandler):
    def do_POST(s):
        seen.append(json.loads(s.rfile.read(int(s.headers["content-length"])))); b = json.dumps(dict(message=dict(role="assistant", content=json.dumps(bad if len(seen) == 1 else good)))).encode(); s.send_response(200); s.end_headers(); s.wfile.write(b)
    def log_message(s, *a): pass
srv = http.server.HTTPServer(("127.0.0.1", 0), H); threading.Thread(target=srv.serve_forever, daemon=True).start(); w.URL = f"http://127.0.0.1:{srv.server_port}"
a, why, P, S = w.plan("demo_part.step", "Weld the tube to the plate all round. It must hold water. Mild steel.")
assert not why and len(seen) == 2 and seen[0]["format"]["type"] == "object" and "refused" in seen[1]["messages"][-1]["content"] and "volts" in seen[1]["messages"][-1]["content"] and a["welds"][0]["travel_mm_s"] > 0
print("call, refusal and retry ok")
