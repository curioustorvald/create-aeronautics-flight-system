#!/usr/bin/env python3
"""One-off converter: the pre-airways nav database (#24's points/course/landing/sites.db) into
the airways format of 2026-12-01 (TODO 11). See _docs/09-navigation-database.md for the target.

    python3 convert.py <source dir, e.g. ../24> <output dir>

What it does, and every judgement call it makes, is printed as it goes -- read that log, it is
the review.

  * every `rwy` record becomes ONE strip record keyed by the designator of the end it starts at
    (`TMU18=rwy,startX,startZ,endX,endZ,alt,width`); the two ends of one strip (TMV/TMA,
    NUS/NUN) merge into one record. The other end's designator is derived, not written.
  * every `heli` record becomes `<AERO>H01=heli,x,z,alt,dir`.
  * old facility points (TMV, TMA, ...) leave points.db -- a facility's position is in its
    landing.db record now. Aerodrome reference points (3 letters) stay.
  * every `appr` becomes an ARRIVAL `<AERO>A<letter>` with its own numbered points copied from
    the old fixes, each tagged `alt>=<old minimum>`, the first one `iaf`.
  * course tokens, course names, goaround-wp fixes and sites.db facilities are renamed through
    the same table. The `narrow` remark leaves sites.db: it is the strip's width in landing.db
    now, and #87 reads it from there.
"""
import math, os, re, sys

SRC, OUT = sys.argv[1], sys.argv[2]
os.makedirs(OUT, exist_ok=True)

# THE TWO TABLES BELOW DESCRIBE ONE DATABASE: the example nav data this package shipped up to the
# 2026-11-18 release. Converting that one, use them as they are. Converting your own, edit them
# first -- AERO_OF maps each old facility to its aerodrome, NARROW lists your narrow strips.
#
# Which aerodrome each old facility belongs to (an old 3-letter heli/rwy name that is NOT its
# own aerodrome). Anything not listed is its own aerodrome.
AERO_OF = {"TMV": "TMU", "TMA": "TMU", "TMN": "TMU", "AGC": "AGS", "NUS": "NUK", "NUN": "NUK"}
# Strips that are narrow (sites.db said so: TMA/TMV, AGC). Everything else stays wide, which is
# what it was: unrestricted.
NARROW = {"TMV", "TMA", "AGC"}

log = []
def note(s):
    log.append(s)
    print(s)

def lines(fn):
    with open(os.path.join(SRC, fn)) as f:
        return [l.rstrip("\n") for l in f]

# ---- points ------------------------------------------------------------------------------
POINTS, PORDER = {}, []
for l in lines("points.db"):
    m = re.match(r"^\s*([A-Za-z]+)=(-?\d+),(-?\d+)\s*$", l)
    if m:
        POINTS[m[1]] = (int(m[2]), int(m[3]))
        PORDER.append(m[1])

# ---- landing -----------------------------------------------------------------------------
SITES, PATTERNS, LORDER = {}, {}, []
for l in lines("landing.db"):
    t = l.strip()
    if not t or t.startswith(";"):
        continue
    m = re.match(r"^([A-Za-z]+)=([A-Za-z]+),([A-Za-z.\d]+),(-?\d+),(-?\d+)$", t)
    if m:
        SITES[m[1]] = dict(type=m[2].lower(), dir=m[3].lower(), alt=int(m[4]), len=int(m[5]))
        LORDER.append(m[1])
        continue
    m = re.match(r"^([\w]+)=(goaround-wp|appr),(-?\d+),(.+)$", t)
    if m:
        PATTERNS[m[1]] = dict(type=m[2], alt=int(m[3]), seq=[s.strip() for s in m[4].split(",")])
        LORDER.append(m[1])
        continue
    m = re.match(r"^([\w]+)=goaround,", t)
    if m:
        PATTERNS[m[1]] = dict(type="goaround", raw=t)
        LORDER.append(m[1])
        continue
    note(f"!! unparsed landing.db line kept out: {t}")

DIRV = {"n": (0, -1), "s": (0, 1), "e": (1, 0), "w": (-1, 0)}
def dirvec(d):
    if d in DIRV:
        return DIRV[d]
    try:
        h = float(d)
    except ValueError:
        return None
    # autopilot.lua resolveDirVec: a raw heading is compass degrees (north = Z-, east = X+)
    r = math.radians(h)
    return (math.sin(r), -math.cos(r))

def bearing(dx, dz):
    return math.degrees(math.atan2(dx, -dz)) % 360

def desig(b):
    n = round(b / 10) % 36
    return 36 if n == 0 else n

RENAME = {}          # old facility name -> new facility name
OUTLAND = []         # landing.db body lines
STRIP_DONE = set()

# helipads first, in file order
for name in LORDER:
    s = SITES.get(name)
    if not s or s["type"] != "heli":
        continue
    aero = AERO_OF.get(name, name)
    if name not in POINTS:
        note(f"!! heli {name} has no point; dropped")
        continue
    new = f"{aero}H01"
    k = 2
    while new in RENAME.values():
        new, k = f"{aero}H{k:02d}", k + 1
    x, z = POINTS[name]
    RENAME[name] = new
    OUTLAND.append(f"{new}=heli,{x},{z},{s['alt']},{s['dir']}")

# runways: pair opposite ends that share a line
rwys = [n for n in LORDER if n in SITES and SITES[n]["type"] == "rwy"]
def ends(name):
    s = SITES[name]
    v = dirvec(s["dir"])
    x, z = POINTS[name]
    return (x, z), (x + v[0] * s["len"], z + v[1] * s["len"]), v

for a in rwys:
    if a in STRIP_DONE:
        continue
    (ax, az), (aex, aez), av = ends(a)
    mate = None
    for b in rwys:
        if b == a or b in STRIP_DONE:
            continue
        (bx, bz), (bex, bez), bv = ends(b)
        if av[0] * bv[0] + av[1] * bv[1] < -0.99:
            # same line? b's threshold within 10 m of a's centreline
            xtk = abs(av[0] * (bz - az) - av[1] * (bx - ax))
            if xtk < 10 and SITES[a]["alt"] == SITES[b]["alt"]:
                mate = b
    aero = AERO_OF.get(a, a)
    b_ = bearing(*av)
    if mate:
        (bx, bz), (bex, bez), bv = ends(mate)
        # the strip is the UNION of what the two records claim: a's threshold..a's end, and
        # mate's threshold..mate's end, projected on a's centreline.
        sA0, sA1 = 0.0, SITES[a]["len"]
        sB0 = (bx - ax) * av[0] + (bz - az) * av[1]
        sB1 = (bex - ax) * av[0] + (bez - az) * av[1]
        lo, hi = min(sA0, sA1, sB0, sB1), max(sA0, sA1, sB0, sB1)
        sx, sz = ax + av[0] * lo, az + av[1] * lo
        ex, ez = ax + av[0] * hi, az + av[1] * hi
        if abs(lo) > 0.5 or abs(hi - SITES[a]["len"]) > 0.5 or abs(sB0 - hi) > 0.5:
            note(f"?? {a}/{mate}: the two records disagree about the strip; took their union "
                 f"({hi - lo:.0f} m, was {SITES[a]['len']}/{SITES[mate]['len']}). REVIEW.")
        STRIP_DONE.add(mate)
    else:
        sx, sz, ex, ez = ax, az, aex, aez
    STRIP_DONE.add(a)
    d1 = desig(b_)
    d2 = desig((b_ + 180) % 360)
    n1, n2 = f"{aero}{d1:02d}", f"{aero}{d2:02d}"
    width = "narrow" if (a in NARROW or mate in NARROW) else "wide"
    r = lambda v: int(round(v))
    OUTLAND.append(f"{n1}=rwy,{r(sx)},{r(sz)},{r(ex)},{r(ez)},{SITES[a]['alt']},{width}")
    RENAME[a] = n1
    if mate:
        RENAME[mate] = n2
    note(f"   strip {a}{'/' + mate if mate else ''} -> {n1}/{n2} ({b_:.1f} deg, {width})"
         + ("" if mate else f"  NEW: the {n2} end was never published"))

# ---- patterns ----------------------------------------------------------------------------
def rn(tok):
    return RENAME.get(tok, tok)

GA_RENAME = {}
for pid, p in PATTERNS.items():
    if p["type"] == "goaround-wp":
        rw = rn(p["seq"][-1])
        GA_RENAME[pid] = f"{rw}_GAWP" if f"{rw}_GAWP" not in GA_RENAME.values() else pid

def expand(pid, seen=()):
    """old APR.expand: fixes, missed approach id"""
    out, ga = [], None
    for tok in PATTERNS[pid]["seq"]:
        if tok in POINTS:
            out.append(tok)
        elif tok in PATTERNS and PATTERNS[tok]["type"] == "appr":
            if tok not in seen:
                sub, sga = expand(tok, seen + (pid,))
                out += sub
                ga = ga or sga
        elif tok in PATTERNS:
            ga = ga or tok
            rw = PATTERNS[tok].get("seq", [None])[-1]
            if rw in POINTS:
                out.append(rw)
        else:
            note(f"!! {pid}: unknown token {tok}")
    return out, ga

ARR_RENAME, NEWPTS, ARRLINES = {}, [], []
letters = {}
for pid in sorted(p for p in PATTERNS if PATTERNS[p]["type"] == "appr"):
    seq, ga = expand(pid)
    fac = seq[-1]
    if fac not in SITES:
        note(f"!! {pid} does not end at a landing site; dropped")
        continue
    aero = AERO_OF.get(fac, fac)
    L = letters.get(aero, 0)
    letters[aero] = L + 1
    aid = f"{aero}A{chr(65 + L)}"
    ARR_RENAME[pid] = aid
    fixes = seq[:-1]
    for i, f in enumerate(fixes, 1):
        x, z = POINTS[f]
        tags = [f"alt>={PATTERNS[pid]['alt']}"]
        if i == 1:
            tags.insert(0, "iaf")
        NEWPTS.append(f"{aid}{i:02d}={x},{z};" + ";".join(tags))
    hdr = f"{aid}=arr,{rn(fac)}" + (f",{GA_RENAME.get(ga, ga)}" if ga else "")
    ARRLINES.append(hdr)
    note(f"   {pid} -> {aid} ({' '.join(fixes)} -> {rn(fac)}){'  missed: ' + GA_RENAME.get(ga, ga) if ga else ''}")

GALINES = []
for pid, p in PATTERNS.items():
    if p["type"] == "goaround-wp":
        GALINES.append(f"{GA_RENAME[pid]}=goaround-wp,{p['alt']}," + ",".join(rn(t) for t in p["seq"]))
        note(f"   {pid} -> {GA_RENAME[pid]}")
    elif p["type"] == "goaround":
        GALINES.append(p["raw"])

# ---- write landing.db --------------------------------------------------------------------
HEADER = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "landing.header")).read()
with open(os.path.join(OUT, "landing.db"), "w") as f:
    f.write(HEADER)
    f.write("; helipads\n")
    f.writelines(l + "\n" for l in OUTLAND if "=heli," in l)
    f.write("; runways\n")
    f.writelines(l + "\n" for l in OUTLAND if "=rwy," in l)
    f.write("; go-around circuits\n")
    f.writelines(l + "\n" for l in GALINES)
    f.write("; departures\n")
    f.write("; arrivals\n")
    f.writelines(l + "\n" for l in ARRLINES)

# ---- write points.db ---------------------------------------------------------------------
gone = [n for n in PORDER if n in RENAME and RENAME[n] != n and n not in RENAME.values()
        and n in SITES and SITES[n]["type"] == "rwy" and AERO_OF.get(n, n) != n]
note(f"   facility points leaving points.db: {' '.join(gone)}")
with open(os.path.join(OUT, "points.db"), "w") as f:
    f.write("; aerodromes and/or point-of-interests (always three letters)\n")
    for n in PORDER:
        if len(n) != 5 and n not in gone:
            f.write(f"{n}={POINTS[n][0]},{POINTS[n][1]}\n")
    f.write("; waypoints (VORs are always five letters long)\n")
    for n in PORDER:
        if len(n) == 5:
            f.write(f"{n}={POINTS[n][0]},{POINTS[n][1]}\n")
    f.write("; procedure points: <AERO>D|A<type><nn>[C<nn>]=x,z[;iaf][;alt>=N][;alt<=N][;spd<=N]\n")
    f.writelines(l + "\n" for l in NEWPTS)
    f.write("\n")

# ---- write course.db ---------------------------------------------------------------------
# In a COURSE only a facility that was not its own aerodrome is renamed (TMA -> TMU36: that route
# was drawn to land on that strip end). A pad or a self-named strip (TMU, WAX) stays the
# AERODROME, and the FMS chooses the facility and the arrival there -- routes run aerodrome to
# aerodrome now.
def cn(t):
    return RENAME[t] if t in AERO_OF and t in RENAME else t

def rtok(t):
    return ARR_RENAME.get(t) or GA_RENAME.get(t) or cn(t)

CNAME = {}
for l in lines("course.db"):
    m = re.match(r"^\s*([\w-]+)=(.+)$", l)
    if m and not l.strip().startswith(";"):
        CNAME[m[1]] = "-".join(cn(p) for p in m[1].split("-"))

names = set()
with open(os.path.join(OUT, "course.db"), "w") as f:
    for l in lines("course.db"):
        m = re.match(r"^\s*([\w-]+)=(.+)$", l)
        if not m or l.strip().startswith(";"):
            f.write(l + "\n")
            continue
        nm = "-".join(cn(p) for p in m[1].split("-"))
        if nm in names:
            note(f"!! course name collision {m[1]} -> {nm}; kept {m[1]}")
            nm = m[1]
        names.add(nm)
        raw = [t.strip() for t in m[2].split(",")]
        # A course that ENDS ON an old approach's own fixes (WAX-TMU: ...,WAYCL,WAUZU,KOBUL,
        # WAUZA,WAX) used to be recognised by the FMS as "already flying it" (APR.established).
        # The arrival's fixes are its own points now, so the shared tail would be flown twice:
        # replace it with the arrival reference. The longest match among the approaches to the
        # facility the course actually landed on wins (RNF-TMA ends UHAKF,UKRAN = TMA_APPR2).
        last = raw[-1]
        best, brun = None, 0
        for pid in ARR_RENAME:
            seq, _ = expand(pid)
            if seq[-1] != last:
                continue
            fx, run = seq[:-1], 0
            while run < len(fx) and run < len(raw) - 1 and raw[-2 - run] == fx[-1 - run]:
                run += 1
            if run > brun:
                best, brun = pid, run
        if best:
            note(f"   course {m[1]}: tail {','.join(raw[-1 - brun:-1])} is {best} -> {ARR_RENAME[best]}")
            raw = raw[:-1 - brun] + [best]
        toks = [CNAME.get(t) or rtok(t) for t in raw]
        if nm != m[1]:
            note(f"   course {m[1]} -> {nm}")
        f.write(f"{nm}=" + ",".join(toks) + "\n")

# ---- write sites.db ----------------------------------------------------------------------
with open(os.path.join(OUT, "sites.db"), "w") as f:
    for l in lines("sites.db"):
        m = re.match(r"^\s*([\w-]+)=(.+)$", l)
        if not m or l.strip().startswith(";"):
            f.write(l + "\n")
            continue
        facs = []
        for tok in m[2].split(","):
            fm = re.match(r"^\s*([A-Za-z]+)\s*(\((.*)\))?\s*$", tok)
            name, rem = fm[1], (fm[3] or "").split()
            rem = [r for r in rem if r != "narrow"]   # the strip's width now
            new = rn(name)
            facs.append(new + (f"({' '.join(rem)})" if rem else ""))
            # the other end of a strip is one piece of ground with this one: list it too
            for o, n2 in RENAME.items():
                pass
        # add every facility of this aerodrome the old file left out (other strip ends, TMN)
        aero = m[1]
        for l2 in OUTLAND:
            fid = l2.split("=")[0]
            ids = [fid]
            if "=rwy," in l2:
                st = l2.split("=")[1].split(",")
                b = bearing(int(st[3]) - int(st[1]), int(st[4]) - int(st[2]))
                ids.append(fid[:3] + f"{desig((b + 180) % 360):02d}")
            for i in ids:
                if i.startswith(aero) and i not in [x.split("(")[0] for x in facs]:
                    facs.append(i)
                    note(f"   sites.db: {aero} gains {i}")
        f.write(f"{m[1]}=" + ",".join(facs) + "\n")

with open(os.path.join(OUT, "convert.log"), "w") as f:
    f.write("\n".join(log) + "\n")
