"""The nav database (points/course/landing/sites.db), airways format of 2026-12-01.

Mirrors #24's nav_update_server.lua line for line: the same accept patterns as autopilot.lua's
loaders, and the same serialised layout and headers, so a file written here and one written by
#24 look the same and the FMS reads exactly what this read. The spec is
world/computercraft/computer/_docs/09-navigation-database.md.
"""
import math
import os
import re
import shutil
import time

PROC_RE = re.compile(r"^([A-Z]{3}[DA][A-Z])(\d\d)(?:C(\d\d))?$")
RWY_KEY_RE = re.compile(r"^([A-Z]{3})(\d\d)([LRC]?)$")
PAD_KEY_RE = re.compile(r"^[A-Z]{3}H\d\d$")
HDR_RE = re.compile(r"^[A-Z]{3}[DA][A-Z]$")

POINTS_HEADER_POI = "; aerodromes and/or point-of-interests (always three letters)"
POINTS_HEADER_VOR = "; waypoints (VORs are always five letters long)"
POINTS_HEADER_PROC = "; procedure points: <AERO>D|A<type><nn>[C<nn>]=x,z[;iaf][;alt>=N][;alt<=N][;spd<=N]"
COURSE_HEADER = """; routes
; ROUTE-NAME=N1,N2,...,Nn  -- at least two, name charset A-Z 0-9 -
; a token may name another ROUTE instead of a point: its own waypoints are spliced in there
; a token may name an ARRIVAL (TMUAB) from landing.db: its fixes and its facility are spliced
;   in, and the route lands by it -- constraints and missed approach included
; a token may name a DEPARTURE (WAXDA): its fixes are spliced in, and that strip end is flown
; a token may name a FACILITY (TMU36, TMUH01) -- a route that lands on that one
; a goaround id is NOT a route and is skipped: it is how you leave, not how you arrive"""
_HERE = os.path.dirname(os.path.abspath(__file__))


def landing_header(cfg):
    p = cfg.get("landing_header")
    if p and os.path.exists(p):
        return open(p).read()
    return open(os.path.join(_HERE, "landing.header")).read()


def proc_of(name):
    m = PROC_RE.match(name)
    return (m.group(1), int(m.group(2)), int(m.group(3)) if m.group(3) else None) if m else None


def other_end(key):
    m = RWY_KEY_RE.match(key)
    if not m:
        return None
    r = (int(m.group(2)) + 17) % 36 + 1
    side = {"L": "R", "R": "L"}.get(m.group(3), m.group(3))
    return f"{m.group(1)}{r:02d}{side}"


def bearing(dx, dz):
    """Compass bearing in the world frame (north = Z-, east = X+)."""
    return math.degrees(math.atan2(dx, -dz)) % 360


def designator_for(b):
    n = round(b / 10) % 36
    return 36 if n == 0 else n


def point_kind(name):
    if proc_of(name):
        return "proc"
    return "vor" if len(name) == 5 else "poi"


# ------------------------------------------------------------------------------- parsing
def parse_tags(rest):
    tags, bad = {}, []
    for t in (rest or "").split(";")[1:]:
        t = t.strip().lower()
        if not t:
            continue
        m = re.match(r"^alt([<>])=(-?\d+)$", t)
        if t == "iaf":
            tags["iaf"] = True
        elif m:
            tags["lo" if m.group(1) == ">" else "hi"] = int(m.group(2))
        elif re.match(r"^spd<=\d+$", t):
            tags["spd"] = int(t[5:])
        else:
            bad.append(t)
    return tags, bad


def tag_str(t):
    s = ""
    if t.get("iaf"):
        s += ";iaf"
    if t.get("lo") is not None:
        s += f";alt>={int(t['lo'])}"
    if t.get("hi") is not None:
        s += f";alt<={int(t['hi'])}"
    if t.get("spd") is not None:
        s += f";spd<={int(t['spd'])}"
    return s


def parse_points(text):
    pts, problems = [], []
    seen = set()
    for line in text.splitlines():
        t = line.strip()
        if not t or t.startswith(";"):
            continue
        m = re.match(r"^(\w+)=(-?\d+),(-?\d+)(.*)$", t)
        if not m or not (re.match(r"^[A-Za-z]+$", m.group(1)) or proc_of(m.group(1))):
            problems.append(f"points.db: line skipped by the FMS: {t}")
            continue
        name = m.group(1)
        tags, bad = parse_tags(m.group(4)) if proc_of(name) else ({}, [])
        if bad:
            problems.append(f"points.db: {name}: unknown tag(s) {', '.join(bad)}")
        if name in seen:
            pts = [p for p in pts if p["name"] != name]
        seen.add(name)
        pts.append({"name": name, "x": int(m.group(2)), "z": int(m.group(3)), "tags": tags})
    return pts, problems


def parse_courses(text):
    crs, gap = [], False
    for line in text.splitlines():
        t = line.strip()
        if not t:
            gap = True
            continue
        if t.startswith(";"):
            continue
        m = re.match(r"^([\w-]+)=(.+)$", t)
        if m:
            crs = [c for c in crs if c["name"] != m.group(1)]
            crs.append({"name": m.group(1), "seq": [s.strip() for s in m.group(2).split(",")],
                        "gap": gap})
            gap = False
    return crs


def parse_landing(text):
    out, problems = [], []
    for line in text.splitlines():
        t = line.strip()
        if not t or t.startswith(";"):
            continue
        m = re.match(r"^([A-Z]{3}\d\d[LRC]?)=rwy,(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+),([A-Za-z]+)$", t)
        if m:
            out.append({"name": m.group(1), "type": "rwy", "x1": int(m.group(2)), "z1": int(m.group(3)),
                        "x2": int(m.group(4)), "z2": int(m.group(5)), "alt": int(m.group(6)),
                        "width": m.group(7).lower()})
            continue
        m = re.match(r"^([A-Z]{3}H\d\d)=heli,(-?\d+),(-?\d+),(-?\d+),([A-Za-z.\d]+)$", t)
        if m:
            out.append({"name": m.group(1), "type": "heli", "x": int(m.group(2)), "z": int(m.group(3)),
                        "alt": int(m.group(4)), "dir": m.group(5).lower()})
            continue
        m = re.match(r"^([A-Z]{3}[DA][A-Z])=([a-z]+),(\w+),?([\w]*)$", t)
        if m and m.group(2) in ("dep", "arr"):
            out.append({"name": m.group(1), "type": m.group(2), "fac": m.group(3),
                        "ga": m.group(4) or None})
            continue
        m = re.match(r"^([\w]+)=goaround-wp,(-?\d+),(.+)$", t)
        if m:
            out.append({"name": m.group(1), "type": "goaround-wp", "alt": int(m.group(2)),
                        "seq": [s.strip() for s in m.group(3).split(",")]})
            continue
        m = re.match(r"^([\w]+)=goaround,(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+)$", t)
        if m:
            out.append({"name": m.group(1), "type": "goaround", "x1": int(m.group(2)), "z1": int(m.group(3)),
                        "x2": int(m.group(4)), "z2": int(m.group(5)), "alt": int(m.group(6))})
            continue
        problems.append(f"landing.db: line skipped by the FMS: {t}")
    return out, problems


# ----------------------------------------------------------------------------- serialising
def body_points(points):
    pois = [p for p in points if point_kind(p["name"]) == "poi"]
    vors = [p for p in points if point_kind(p["name"]) == "vor"]
    procs = [p for p in points if point_kind(p["name"]) == "proc"]
    out = [POINTS_HEADER_POI]
    put = lambda p: out.append(f"{p['name']}={int(round(p['x']))},{int(round(p['z']))}{tag_str(p.get('tags', {}))}")
    for p in pois:
        put(p)
    out.append(POINTS_HEADER_VOR)
    for p in vors:
        put(p)
    out.append(POINTS_HEADER_PROC)
    for p in sorted(procs, key=lambda p: p["name"]):
        put(p)
    out.append("")
    return "\n".join(out) + "\n"


def body_courses(courses):
    out = [COURSE_HEADER]
    for c in courses:
        if c.get("gap"):
            out.append("")
        out.append(c["name"] + "=" + ",".join(c["seq"]))
    return "\n".join(out) + "\n"


def body_landing(landing, header):
    sec = {k: [] for k in ("heli", "rwy", "ga", "dep", "arr")}
    for l in landing:
        n, ty = l["name"], l["type"]
        if ty == "heli":
            sec["heli"].append(f"{n}=heli,{l['x']},{l['z']},{l['alt']},{l['dir']}")
        elif ty == "rwy":
            sec["rwy"].append(f"{n}=rwy,{l['x1']},{l['z1']},{l['x2']},{l['z2']},{l['alt']},{l['width']}")
        elif ty == "goaround":
            sec["ga"].append(f"{n}=goaround,{l['x1']},{l['z1']},{l['x2']},{l['z2']},{l['alt']}")
        elif ty == "goaround-wp":
            sec["ga"].append(f"{n}=goaround-wp,{l['alt']}," + ",".join(l["seq"]))
        elif ty in ("dep", "arr"):
            sec[ty].append(f"{n}={ty},{l['fac']}" + (f",{l['ga']}" if l.get("ga") else ""))
    out = []
    for k, title in (("heli", "; helipads"), ("rwy", "; runways"), ("ga", "; go-around circuits"),
                     ("dep", "; departures"), ("arr", "; arrivals")):
        out.append(title)
        out += sorted(sec[k]) if k in ("dep", "arr") else sec[k]
    return header + "\n".join(out) + "\n"


# ------------------------------------------------------------------------------- the model
class DB:
    FILES = ("points.db", "course.db", "landing.db", "sites.db")

    def __init__(self, cfg):
        self.cfg = cfg
        self.dir = cfg["data_dir"]

    def stamp(self):
        st = []
        for f in self.FILES:
            p = os.path.join(self.dir, f)
            st.append(f"{f}:{os.path.getmtime(p):.3f}:{os.path.getsize(p)}" if os.path.exists(p) else f + ":-")
        return "|".join(st)

    def read(self, f):
        p = os.path.join(self.dir, f)
        return open(p).read() if os.path.exists(p) else ""

    def load(self):
        points, p1 = parse_points(self.read("points.db"))
        landing, p2 = parse_landing(self.read("landing.db"))
        return {"points": points, "courses": parse_courses(self.read("course.db")),
                "landing": landing, "sites": self.read("sites.db"), "stamp": self.stamp(),
                "problems": p1 + p2, "data_dir": self.dir}

    def save(self, model):
        """Write all four files atomically, keeping the previous set in history/."""
        texts = {
            "points.db": body_points(model["points"]),
            "course.db": body_courses(model["courses"]),
            "landing.db": body_landing(model["landing"], landing_header(self.cfg)),
            "sites.db": model.get("sites", self.read("sites.db")),
        }
        hist = os.path.join(self.cfg["history_dir"], time.strftime("%Y%m%d-%H%M%S"))
        os.makedirs(hist, exist_ok=True)
        for f in self.FILES:
            p = os.path.join(self.dir, f)
            if os.path.exists(p):
                shutil.copy2(p, os.path.join(hist, f))
        for f, t in texts.items():
            p = os.path.join(self.dir, f)
            tmp = p + ".stevensen.tmp"
            with open(tmp, "w") as fh:
                fh.write(t)
            os.replace(tmp, p)
        return hist


# ------------------------------------------------------------------------------ resolving
def facilities(landing):
    """name -> {name, type, x, z, alt, dir (compass deg or n/e/s/w/x), len, width, aero, key}"""
    out = {}
    for l in landing:
        if l["type"] == "heli":
            out[l["name"]] = dict(name=l["name"], type="heli", x=l["x"], z=l["z"], alt=l["alt"],
                                  dir=l["dir"], len=0, width=None, aero=l["name"][:3], key=l["name"])
        elif l["type"] == "rwy":
            dx, dz = l["x2"] - l["x1"], l["z2"] - l["z1"]
            ln = math.hypot(dx, dz)
            b = bearing(dx, dz)
            o = other_end(l["name"])
            out[l["name"]] = dict(name=l["name"], type="rwy", x=l["x1"], z=l["z1"], alt=l["alt"], dir=b,
                                  len=ln, width=l["width"], aero=l["name"][:3], key=l["name"], other=o)
            if o:
                out[o] = dict(name=o, type="rwy", x=l["x2"], z=l["z2"], alt=l["alt"], dir=(b + 180) % 360,
                              len=ln, width=l["width"], aero=l["name"][:3], key=l["name"], other=l["name"])
    return out


def proc_fixes(points, pid):
    fx = sorted((p for p in points if (proc_of(p["name"]) or (None, None, 1))[0] == pid
                 and proc_of(p["name"])[2] is None), key=lambda p: proc_of(p["name"])[1])
    return fx


def circling(points, owner):
    return sorted((p for p in points if p["name"].startswith(owner + "C") and proc_of(p["name"])
                   and proc_of(p["name"])[2] is not None), key=lambda p: proc_of(p["name"])[2])
