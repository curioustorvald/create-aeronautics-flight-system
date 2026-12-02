"""Procedure validation and suggestion for the Stevensen Chart.

The geometry is the FMS's own, approximated: R = V^2/(g*tan(bank)) floored at DC.MIN_RADIUS,
a fly-by corner needs R*tan(turn/2) of each adjacent leg and the FMS allows LEG_FIT_FRACTION of
the shorter one, a turn over ~165 deg is a reversal that collapseReversals removes (02 §4a),
the descent is the glidepath extended back (02 §7 Arrivals), the climb is CFG.PROC.CLIMB_GRAD.
Per-airframe figures come from each FMS's apconf.lua (airframes.lua), never from here.
Terrain is the autopilot's own database (terrain.AGT), the answer the aircraft will get.
"""
import math
import re

import navdb

G = 9.81
REVERSAL_DEG = 165.0


def radius(v, af):
    return max(v * v / (G * math.tan(math.radians(af["bank"]))), af.get("min_radius") or 0)


def leg(a, b):
    return math.hypot(b["x"] - a["x"], b["z"] - a["z"])


def turn_deg(a, b, c):
    h1 = math.atan2(b["x"] - a["x"], b["z"] - a["z"])
    h2 = math.atan2(c["x"] - b["x"], c["z"] - b["z"])
    d = (h2 - h1 + math.pi) % (2 * math.pi) - math.pi
    return abs(math.degrees(d))


def dir_vec(fac):
    d = fac["dir"]
    if isinstance(d, (int, float)):
        r = math.radians(d)
        return math.sin(r), -math.cos(r)
    return {"n": (0, -1), "s": (0, 1), "e": (1, 0), "w": (-1, 0)}.get(d)


class Checker:
    def __init__(self, model, agt, airframes, cfg):
        self.m, self.agt, self.afs, self.cfg = model, agt, airframes, cfg
        self.pts = {p["name"]: p for p in model["points"]}
        self.land = {l["name"]: l for l in model["landing"]}
        self.fac = navdb.facilities(model["landing"])
        self.out = []

    def add(self, level, where, msg, at=None):
        self.out.append({"level": level, "where": where, "msg": msg, "at": at})

    # ----------------------------------------------------------------------- the whole db
    def all(self):
        self.structure()
        for l in self.m["landing"]:
            if l["type"] in ("dep", "arr"):
                self.procedure(l["name"])
        for l in self.m["landing"]:
            if l["type"] == "goaround-wp":
                self.circuit(l)
        return self.out

    def structure(self):
        m = self.m
        aeros = {p["name"] for p in m["points"] if len(p["name"]) == 3}
        for l in m["landing"]:
            n = l["name"]
            if l["type"] in ("rwy", "heli") and n[:3] not in aeros:
                self.add("error", n, f"aerodrome {n[:3]} is not a point in points.db")
            if l["type"] == "rwy":
                f = self.fac[n]
                want = navdb.designator_for(f["dir"])
                got = int(n[3:5])
                off = min(abs(want - got), 36 - abs(want - got))
                if f["len"] < 30:
                    self.add("error", n, f"strip is {f['len']:.0f} m long")
                if off > 1:
                    self.add("error", n, f"designator {got:02d} but the strip runs {f['dir']:.0f} deg "
                             f"(would be {want:02d})", (f["x"], f["z"]))
                elif off == 1:
                    self.add("info", n, f"designator {got:02d}; the strip runs {f['dir']:.0f} deg", (f["x"], f["z"]))
                if l["width"] not in ("narrow", "wide"):
                    self.add("error", n, f"width '{l['width']}' (narrow|wide)")
            if l["type"] in ("dep", "arr"):
                if not navdb.HDR_RE.match(n) or n[3] != ("D" if l["type"] == "dep" else "A"):
                    self.add("error", n, "name must be <AERO>D<letter> (dep) or <AERO>A<letter> (arr)")
                f = self.fac.get(l["fac"])
                if not f:
                    self.add("error", n, f"facility {l['fac']} does not exist")
                elif f["aero"] != n[:3]:
                    self.add("error", n, f"facility {l['fac']} is not at {n[:3]}")
                if not navdb.proc_fixes(m["points"], n):
                    self.add("error", n, f"no fixes ({n}01... in points.db)")
                if l.get("ga"):
                    g = self.land.get(l["ga"])
                    if not g or g["type"] not in ("goaround", "goaround-wp"):
                        self.add("error", n, f"missed approach {l['ga']} is not a go-around")
                    elif g["type"] == "goaround-wp" and l["fac"] not in (g["seq"][0], g["seq"][-1]):
                        self.add("error", n, f"missed approach {l['ga']} does not serve {l['fac']}")
            if l["type"] == "goaround-wp":
                for t in l["seq"]:
                    if t not in self.pts and t not in self.fac:
                        self.add("error", n, f"fix {t} does not exist")
        for p in m["points"]:
            pr = navdb.proc_of(p["name"])
            if not pr:
                continue
            hdr = self.land.get(pr[0])
            if not hdr:
                self.add("warn", p["name"], f"procedure {pr[0]} has no header in landing.db -- never flown",
                         (p["x"], p["z"]))
            if pr[2] is not None and p["name"][:7] not in self.pts:
                self.add("error", p["name"], f"circling point owned by {p['name'][:7]}, which does not exist")
            t = p["tags"]
            if t.get("lo") is not None and t.get("hi") is not None and t["lo"] > t["hi"]:
                self.add("error", p["name"], f"alt>= {t['lo']} above alt<= {t['hi']}", (p["x"], p["z"]))
            if t.get("iaf") and hdr and hdr["type"] == "dep":
                self.add("warn", p["name"], "iaf on a departure means nothing")
        for c in m["courses"]:
            for t in c["seq"]:
                if not (t in self.pts or t in self.fac or t in self.land or any(x["name"] == t for x in m["courses"])):
                    self.add("error", c["name"], f"course names {t}, which is nothing")

    # ------------------------------------------------------------------------- one procedure
    def path_of(self, pid):
        """The plan the FMS would fly, as points with roles, plus the facility."""
        l = self.land[pid]
        f = self.fac.get(l["fac"])
        fixes = [dict(p, role="fix") for p in navdb.proc_fixes(self.m["points"], pid)]
        if not f or not fixes:
            return None, None, None
        thr = {"name": f["name"], "x": f["x"], "z": f["z"], "tags": {}, "role": "fac"}
        if l["type"] == "arr":
            path = fixes + [thr]
        else:
            path = [thr]
            v = dir_vec(f)
            if f["type"] == "rwy" and v:
                path.append({"name": "(climb-out)", "x": f["x"] + v[0] * (f["len"] + 300),
                             "z": f["z"] + v[1] * (f["len"] + 300), "tags": {}, "role": "syn"})
            path += fixes
        return l, f, path

    def procedure(self, pid):
        l, f, path = self.path_of(pid)
        if not path:
            return
        arr = l["type"] == "arr"
        for i in range(1, len(path)):
            if leg(path[i - 1], path[i]) < 1:
                self.add("error", pid, f"zero-length leg {path[i-1]['name']} -> {path[i]['name']}")
        # corners, per airframe. The planner does not FAIL a tight fly-by corner, it slows down
        # for it (PLAN.solveCorner shrinks the corner to fit LEG_FIT_FRACTION of the shorter leg,
        # and the speed profile brakes to suit), so the real limit is the airframe's MIN_RADIUS;
        # above that a tight corner costs speed, which is worth knowing on an arrival.
        for i in range(1, len(path) - 1):
            a, b, c = path[i - 1], path[i], path[i + 1]
            if b.get("role") == "syn" or (not arr and i == 1 and path[0].get("role") == "fac"):
                continue            # the turn off the runway end is built by DEP, not fly-by
            d = turn_deg(a, b, c)
            if d >= REVERSAL_DEG:
                self.add("error", pid, f"{d:.0f} deg reversal at {b['name']}: the FMS removes it "
                         "(collapseReversals) -- draw a loop instead", (b["x"], b["z"]))
                continue
            if d < 1:
                continue
            Rfit = min(leg(a, b), leg(b, c)) / math.tan(math.radians(d) / 2)
            tight, slow = [], []
            for af in self.afs:
                R = Rfit * af["leg_fit"]
                if R < (af.get("min_radius") or 0):
                    tight.append(af["family"])
                else:
                    v = math.sqrt(G * math.tan(math.radians(af["bank"])) * R)
                    want = self.speed_at(path, i, af, arr)
                    if v < want * 0.6:
                        slow.append(f"{af['family']} {v:.0f}")
            if tight:
                self.add("warn", pid, f"{d:.0f} deg turn at {b['name']} is tighter than the minimum "
                         f"radius of {', '.join(tight)}: lengthen its legs", (b["x"], b["z"]))
            elif slow:
                self.add("info", pid, f"{d:.0f} deg turn at {b['name']} slows the aircraft to "
                         + ", ".join(slow) + " m/s", (b["x"], b["z"]))
        if arr:
            self.arrival(pid, l, f, path)
        else:
            self.departure(pid, l, f, path)
        self.terrain(pid, l, f, path)
        # circling loops owned by its fixes
        for p in path:
            loop = navdb.circling(self.m["points"], p["name"]) if p.get("role") == "fix" else []
            if loop:
                self.loop(pid, p, loop, f, arr)

    def speed_at(self, path, i, af, arr):
        cap = None
        for k in range(i, -1, -1):
            s = path[k].get("tags", {}).get("spd")
            if s is not None:
                cap = s
                break
        base = af["appr_speed"] if arr else af["speed_full"]
        v = min(base, cap) if cap else base
        return max(v, 1.0)

    def arrival(self, pid, l, f, path):
        last = path[-2]
        dist = leg(last, path[-1])
        if f["type"] == "rwy":
            v = dir_vec(f)
            h = (path[-1]["x"] - last["x"], path[-1]["z"] - last["z"])
            hl = math.hypot(*h) or 1
            ang = math.degrees(math.acos(max(-1, min(1, (h[0] * v[0] + h[1] * v[1]) / hl))))
            if ang > 90:
                self.add("error", pid, f"last fix {last['name']} is BEYOND the threshold of {f['name']} "
                         f"({ang:.0f} deg off the landing direction)", (last["x"], last["z"]))
            elif ang > 30:
                self.add("warn", pid, f"last leg meets {f['name']} {ang:.0f} deg off the centreline: the FMS "
                         "has to turn onto final itself", (last["x"], last["z"]))
            for af in self.afs:
                if dist < af["final_min"] * 1.2:
                    self.add("warn", pid, f"last fix only {dist:.0f} m out: too close for a straight-in "
                             f"FINAL fix ({af['family']} needs {af['final_min']*1.2:.0f} m); the landing's "
                             "own INTERCEPT has to line it up", (last["x"], last["z"]))
                    break
            has_ga = bool(l.get("ga")) or any(
                x["type"] == "goaround-wp" and f["name"] in (x["seq"][0], x["seq"][-1]) for x in self.m["landing"])
            if not has_ga:
                self.add("warn", pid, f"no missed approach for {f['name']}: a missed landing levels off and "
                         "holds runway heading (publish a goaround-wp, name it here)")
        # floors against the glidepath
        gs = math.tan(math.radians(min(af["gs_deg"] for af in self.afs)))
        togo = 0.0
        for i in range(len(path) - 2, -1, -1):
            togo += leg(path[i], path[i + 1])
            lo = path[i].get("tags", {}).get("lo")
            if lo is not None and lo > f["alt"] + togo * gs + 1:
                self.add("warn", pid, f"alt>={lo} at {path[i]['name']} is above the glidepath there "
                         f"({f['alt'] + togo * gs:.0f}): it arrives high and may go around",
                         (path[i]["x"], path[i]["z"]))
        if not any(p.get("tags", {}).get("iaf") for p in path):
            self.add("info", pid, "no iaf tag: the whole arrival is always flown")

    def departure(self, pid, l, f, path):
        grads = {af["family"]: af.get("climb_grad") or 0.075 for af in self.afs}
        Gmin = min(grads.values())
        s, alt = 0.0, f["alt"]
        for i in range(1, len(path)):
            s += leg(path[i - 1], path[i])
            lo = path[i].get("tags", {}).get("lo")
            loop = navdb.circling(self.m["points"], path[i]["name"])
            if lo is not None and lo > alt + Gmin * s + 1:
                owners = [p["name"] for p in path[1:i] if navdb.circling(self.m["points"], p["name"])]
                lvl = "info" if owners else "warn"
                self.add(lvl, pid, f"alt>={lo} at {path[i]['name']} needs {lo - alt:.0f} m in {s:.0f} m "
                         f"(gradient {(lo - alt) / max(s, 1):.3f} > {Gmin})"
                         + (f": circling at {', '.join(owners)} makes it up" if owners
                            else ": add a circling loop before it"), (path[i]["x"], path[i]["z"]))

    def terrain(self, pid, l, f, path):
        margin = self.cfg.get("terrain_margin", 30)
        arr = l["type"] == "arr"
        gs = math.tan(math.radians(min(af["gs_deg"] for af in self.afs)))
        Gmin = min(af.get("climb_grad") or 0.075 for af in self.afs)
        total = sum(leg(path[i], path[i + 1]) for i in range(len(path) - 1))
        s = 0.0
        worst = None
        for i in range(len(path) - 1):
            a, b = path[i], path[i + 1]
            L = leg(a, b)
            n = max(1, int(L / 64))
            lo_next = b.get("tags", {}).get("lo")
            for k in range(n):
                t0, t1 = k / n, (k + 1) / n
                x1, z1 = a["x"] + (b["x"] - a["x"]) * t0, a["z"] + (b["z"] - a["z"]) * t0
                x2, z2 = a["x"] + (b["x"] - a["x"]) * t1, a["z"] + (b["z"] - a["z"]) * t1
                sm = s + L * t1
                near = (total - sm) if arr else sm
                if near < 400:
                    continue        # the field itself: the landing / take-off law owns that
                if arr:
                    plan = max(lo_next or -999, f["alt"] + (total - sm) * gs)
                else:
                    plan = f["alt"] + Gmin * sm
                top, where, _ = self.agt.corridor_max(x1, z1, x2, z2, 48)
                if top is None:
                    continue
                clr = plan - top
                if worst is None or clr < worst[0]:
                    worst = (clr, where, plan, top, b["name"])
            s += L
        if worst and worst[0] < margin:
            lvl = "error" if worst[0] < 0 else "warn"
            self.add(lvl, pid, f"terrain {worst[3]} under the leg to {worst[4]}: planned {worst[2]:.0f}, "
                     f"clearance {worst[0]:.0f} m (margin {margin})", worst[1])

    def loop(self, pid, owner, loop, f, arr):
        pts = [owner] + loop + [owner, loop[0]]
        bad = []
        for i in range(1, len(pts) - 1):
            d = turn_deg(pts[i - 1], pts[i], pts[i + 1])
            for af in self.afs:
                R = af.get("min_radius") or 0
                if d >= REVERSAL_DEG or R * math.tan(math.radians(d) / 2) > af["leg_fit"] * min(
                        leg(pts[i - 1], pts[i]), leg(pts[i], pts[i + 1])):
                    bad.append(f"{pts[i]['name']} ({af['family']})")
                    break
        ln = sum(leg(pts[i], pts[i + 1]) for i in range(len(loop) + 1))
        per = ln * (math.tan(math.radians(4)) if arr else 0.075)
        self.add("info", pid, f"circling at {owner['name']}: {len(loop)} points, {ln:.0f} m a lap, "
                 f"~{per:.0f} m of {'descent' if arr else 'climb'} per lap", (owner["x"], owner["z"]))
        if bad:
            self.add("warn", pid, "circling loop turns too tight at " + ", ".join(bad), (owner["x"], owner["z"]))

    def circuit(self, g):
        seq = [self.pts.get(t) or self.fac.get(t) for t in g["seq"]]
        if any(s is None for s in seq):
            return
        for i in range(1, len(seq) - 1):
            d = turn_deg(seq[i - 1], seq[i], seq[i + 1])
            if d >= REVERSAL_DEG:
                self.add("warn", g["name"], f"{d:.0f} deg reversal at {g['seq'][i]}", (seq[i]["x"], seq[i]["z"]))


# ------------------------------------------------------------------------------ suggestions
def next_id(model, aero, kind):
    used = {l["name"] for l in model["landing"]}
    used |= {navdb.proc_of(p["name"])[0] for p in model["points"] if navdb.proc_of(p["name"])}
    for c in "ABCDEFGHIJKLMNOPQRSTUVWXYZ":
        pid = f"{aero}{kind}{c}"
        if pid not in used:
            return pid
    return None


def _alt_floor(agt, x, z, base, margin):
    top = agt.max_in(x, z, 64)
    return int(math.ceil(max(base, (top or -999) + margin) / 10.0) * 10)


def suggest(model, agt, airframes, cfg, fac_name, kind, variant, from_pid=None):
    """A proposed procedure: {id, header, points[], note}. Nothing is written."""
    fac = navdb.facilities(model["landing"]).get(fac_name)
    if not fac:
        return {"error": f"no facility {fac_name}"}
    margin = cfg.get("terrain_margin", 30)
    aero = fac["aero"]
    pid = next_id(model, aero, "A" if kind == "arr" else "D")
    if not pid:
        return {"error": "all 26 letters used"}
    gs = math.tan(math.radians(max(af["gs_deg"] for af in airframes)))
    Gc = min(af.get("climb_grad") or 0.075 for af in airframes)
    final = max(af["final_min"] for af in airframes) * 1.25
    v = dir_vec(fac) or (0, -1)
    lx, lz = v[1], -v[0]        # left of the landing direction (world frame, north = Z-)
    pts = []

    def P(i, x, z, tags):
        pts.append({"name": f"{pid}{i:02d}", "x": int(round(x)), "z": int(round(z)), "tags": tags})

    if from_pid:                # the REVERSE of an existing procedure
        src = navdb.proc_fixes(model["points"], from_pid)
        if not src:
            return {"error": f"{from_pid} has no fixes"}
        rev = list(reversed(src))
        for i, p in enumerate(rev, 1):
            t = {k: v for k, v in p["tags"].items() if k in ("lo", "hi", "spd")}
            if kind == "dep" and "lo" in t:
                # an arrival's floor is where the descent was; departing, it is a climb target --
                # keep it only where the climb can reach it
                d = math.hypot(p["x"] - fac["x"], p["z"] - fac["z"])
                if t["lo"] > fac["alt"] + Gc * d:
                    t["lo"] = int(fac["alt"] + Gc * d) // 10 * 10
            if kind == "arr" and i == 1:
                t["iaf"] = True
            P(i, p["x"], p["z"], t)
        note = f"reverse of {from_pid}"
    elif kind == "arr":
        ox, oz = fac["x"] - v[0], fac["z"] - v[1]
        def on(d, side=0.0):
            return fac["x"] - v[0] * d + lx * side, fac["z"] - v[1] * d + lz * side
        if variant == "straight":
            plan = [(final * 3, 0), (final * 2, 0), (final * 1.2, 0)]
        else:
            sgn = 1 if variant == "left" else -1
            plan = [(final * 2.4, sgn * final * 1.6), (final * 2.4, 0), (final * 1.2, 0)]
        for i, (d, side) in enumerate(plan, 1):
            x, z = on(d, side)
            togo = d + (abs(side) if i == 1 else 0)
            tags = {"lo": _alt_floor(agt, x, z, fac["alt"] + togo * gs * 0.9, margin)}
            if i == 1:
                tags["iaf"] = True
            P(i, x, z, tags)
        note = f"{variant} arrival to {fac_name}"
    else:
        end = (fac["x"] + v[0] * fac["len"], fac["z"] + v[1] * fac["len"])
        sgn = {"left": 1, "right": -1}.get(variant, 0)
        legs = [(1500, 0), (3000, sgn * 1500)]
        for i, (d, side) in enumerate(legs, 1):
            x, z = end[0] + v[0] * d + lx * side, end[1] + v[1] * d + lz * side
            s = fac["len"] + d + abs(side)
            P(i, x, z, {"lo": int(fac["alt"] + Gc * s * 0.8) // 10 * 10})
        note = f"{variant} departure from {fac_name}"
    hdr = {"name": pid, "type": kind, "fac": fac_name, "ga": None}
    if kind == "arr":
        g = [l["name"] for l in model["landing"] if l["type"] == "goaround-wp" and fac_name in (l["seq"][0], l["seq"][-1])]
        hdr["ga"] = g[0] if g else None
    trial = {**model, "points": model["points"] + pts, "landing": model["landing"] + [hdr]}
    ch = Checker(trial, agt, airframes, cfg)
    ch.structure()
    ch.procedure(pid)
    rep = [r for r in ch.out if r["where"] == pid or r["where"].startswith(pid)]
    return {"id": pid, "header": hdr, "points": pts, "note": note, "report": rep}
