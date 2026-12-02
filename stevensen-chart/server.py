#!/usr/bin/env python3
"""Stevensen Chart -- the fleet's waypoint and airways editor.   python3 server.py [config.json]

Serves the chart UI (static/), chart tiles rendered from the relief data, and a JSON API over the
nav database in config's data_dir -- normally #24's master copy, which #24 re-reads from disk
before every broadcast, so a save here reaches the fleet on #24's next send. See README.md.
"""
import json
import os
import subprocess
import sys
import threading
import traceback
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from urllib.parse import urlparse, parse_qs

import navdb
import procgen
import terrain

HERE = os.path.dirname(os.path.abspath(__file__))
CFG = json.load(open(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "config.json")))
for k in ("relief_dir", "cache_dir", "history_dir"):
    if not os.path.isabs(CFG[k]):
        CFG[k] = os.path.join(HERE, CFG[k])
os.makedirs(CFG["history_dir"], exist_ok=True)

DB = navdb.DB(CFG)
AGT = terrain.AGT(CFG["agt_dir"])
RELIEF = terrain.Relief(CFG["relief_dir"], AGT, CFG["cache_dir"])
SAVE_LOCK = threading.Lock()


def airframes():
    out = subprocess.check_output(["lua", os.path.join(HERE, "airframes.lua")] + CFG["fms_dirs"])
    return json.loads(out)


AIRFRAMES = airframes()
STATIC = os.path.join(HERE, "static")
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
         ".css": "text/css; charset=utf-8", ".png": "image/png", ".svg": "image/svg+xml"}


def payload():
    m = DB.load()
    m["facilities"] = navdb.facilities(m["landing"])
    m["airframes"] = AIRFRAMES
    return m


class H(BaseHTTPRequestHandler):
    def log_message(self, fmt, *a):
        if CFG.get("log"):
            sys.stderr.write("%s %s\n" % (self.address_string(), fmt % a))

    def send(self, code, body, ctype="application/json", cache=None):
        if not isinstance(body, (bytes, bytearray)):
            body = json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        if cache:
            self.send_header("Cache-Control", cache)
        self.end_headers()
        self.wfile.write(body)

    def body(self):
        n = int(self.headers.get("Content-Length") or 0)
        return json.loads(self.rfile.read(n) or b"{}")

    def do_GET(self):
        try:
            u = urlparse(self.path)
            q = parse_qs(u.query)
            p = u.path
            if p == "/" or p == "/index.html":
                p = "/static/index.html"
            if p.startswith("/static/"):
                f = os.path.normpath(os.path.join(STATIC, p[len("/static/"):]))
                if not f.startswith(STATIC) or not os.path.isfile(f):
                    return self.send(404, {"error": "not found"})
                return self.send(200, open(f, "rb").read(), TYPES.get(os.path.splitext(f)[1], "application/octet-stream"))
            if p.startswith("/tiles/"):
                z, x, y = (int(v) for v in p[len("/tiles/"):].replace(".png", "").split("/"))
                if not (0 <= z <= 7):
                    return self.send(404, {"error": "zoom"})
                return self.send(200, RELIEF.tile(z, x, y), "image/png", "max-age=3600")
            if p == "/api/db":
                return self.send(200, payload())
            if p == "/api/height":
                x, z = int(float(q["x"][0])), int(float(q["z"][0]))
                top, obst, nd = AGT.chunk(x // 16, z // 16)
                return self.send(200, {"ground": RELIEF.height_at(x, z), "charted": top,
                                       "obstacle": obst, "uncharted": nd})
            return self.send(404, {"error": "not found"})
        except Exception as e:
            traceback.print_exc()
            return self.send(500, {"error": str(e)})

    def do_POST(self):
        try:
            p = urlparse(self.path).path
            b = self.body()
            if p == "/api/validate":
                rep = procgen.Checker(b["model"], AGT, AIRFRAMES, CFG).all()
                return self.send(200, {"report": rep})
            if p == "/api/suggest":
                m = b["model"]
                return self.send(200, procgen.suggest(m, AGT, AIRFRAMES, CFG, b["fac"], b["kind"],
                                                      b.get("variant", "straight"), b.get("from")))
            if p == "/api/save":
                with SAVE_LOCK:
                    if b.get("stamp") != DB.stamp():
                        return self.send(409, {"error": "the files changed on disk since you loaded them "
                                                        "(#24, a hand edit, or another tab) -- reload first"})
                    m = b["model"]
                    ch = procgen.Checker(m, AGT, AIRFRAMES, CFG)
                    ch.structure()
                    errs = [r for r in ch.out if r["level"] == "error"]
                    if errs and not b.get("force"):
                        return self.send(422, {"error": "structural errors -- the FMS would skip or misread "
                                                        "these; fix them first", "report": errs})
                    hist = DB.save(m)
                    return self.send(200, {"ok": True, "stamp": DB.stamp(), "backup": hist})
            return self.send(404, {"error": "not found"})
        except Exception as e:
            traceback.print_exc()
            return self.send(500, {"error": str(e)})


if __name__ == "__main__":
    addr = (CFG.get("bind", "127.0.0.1"), int(CFG.get("port", 8765)))
    print(f"Stevensen Chart on http://{addr[0]}:{addr[1]}/  data: {CFG['data_dir']}")
    ThreadingHTTPServer(addr, H).serve_forever()
