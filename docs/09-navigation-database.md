# 09 — The navigation database (`points.db`, `course.db`, `landing.db`, `sites.db`)

*Line-based text with `;` comments, hand-editable, shared in format between every aircraft, the
ATC scope, the GPWS, the ATC controller and the nav data server. The master copy lives on #24;
every other copy is a refresh of it. **This is the AIRWAYS format of 2026-12-01** (TODO 11): the
old `<AERO>_APPRn` approaches, landing records keyed by a point and "length is the type" are gone.
The converter that produced the first airways database is `_airways/convert.py` (in this package:
`tools/airways-convert/convert.py`).*

> **Both parsers must stay in agreement.** The server refuses to write anything the FMS would
> silently skip — a line the server accepts and the FMS drops is far worse than an error message
> at the keyboard. The facility patterns are copied character-for-character into `gpws.lua`,
> `atc.lua` and `atcctl.lua` (`parseFacility`).

---

## 0. The model in one paragraph

An **aerodrome** is a three-letter point (`TMU`). Its **facilities** — helipads (`TMUH01`) and the
ends of its strips (`TMU18`, `TMU36`) — are defined in `landing.db` with their own positions and
belong to it by their first three letters. It publishes **departures** (`TMUDA`, ≈ SID) and
**arrivals** (`TMUAB`, ≈ STAR), each a header in `landing.db` plus its own numbered points in
`points.db`. Routes run aerodrome to aerodrome; the FMS picks the departure and the arrival that
suit the plan, and **the arrival decides which end of a strip is landed on**.

---

## 1. `points.db`

```
; aerodromes and/or point-of-interests (always three letters)
TMU=666,588
; waypoints (VORs are always five letters long)
TAIMU=609,160
; procedure points: <AERO>D|A<type><nn>[C<nn>]=x,z[;iaf][;alt>=N][;alt<=N][;spd<=N]
TMUAB01=200,2201;iaf;alt>=150
TMUAB02=452,1297;alt>=150;spd<=60
WAXDA03C01=-1700,22000
```

`x,z` are world coordinates, integers. The **name is the type**, by pattern:

| pattern | example | is | kind (pass radii, HSI) |
|---|---|---|---|
| 3 letters | `TMU` | aerodrome / POI | `poi` |
| 5 letters | `TAIMU` | en-route waypoint | `vor` |
| `<AERO>D<A-Z><nn>` | `WAXDA03` | fix *nn* of departure `WAXDA` | `vor` |
| `<AERO>A<A-Z><nn>` | `TMUAB02` | fix *nn* of arrival `TMUAB` | `vor` |
| `<fix>C<nn>` | `WAXDA03C02` | point *nn* of the circling loop owned by `WAXDA03` | `vor` |

**The name is the membership**: nothing else ties a point to a procedure (`APR.procOf`). A
three-letter point is an *aerodrome* only if `landing.db` gives it a facility (`APR.isAerodrome`);
`RWY`, `MER` and the like stay plain POIs.

**Facilities are not in `points.db`.** Their position is in their `landing.db` record, and every
reader puts it into its own point table on load (`APR.index` in the FMS) — but never into the
point order, so it is never written back or listed in a point picker.

### Tags (procedure and circling points only)

| tag | meaning |
|---|---|
| `iaf` | the **latest** fix an arrival may be joined at. Untagged, the first fix is the IAF and the whole arrival is flown |
| `alt>=N` | floor at the fix (world Y, hull-bottom datum): the FMS never commands lower **until it is passed** |
| `alt<=N` | ceiling at the fix; an arrival's ceiling also binds *before* the fix, extended back on the glidepath slope |
| `spd<=N` | speed limit (m/s) from the fix on, for as long as the plan stays in that procedure — an arrival's carries on to the runway |

An unknown tag is ignored by the FMS and **refused** by #24.

### Coordinate convention

```
North: Z-      East: X+      South: Z+      West: X-      Altitude: Y
```

A runway designator's bearing is a **compass** bearing in that frame: `atan2(dx, -dz)`.

---

## 2. `course.db` — named routes

```
; routes
TMU-WAX=TMU,UKRAN,UHAKF,NOIDU,RNBUL,ZNTRA,DAOFU,DOUAN,DSRET,QATON,WAXAA
WAX-TMU=WAX,WAU-TMU
RNF-TMU36=RNF,RNBUL,NOIDU,TMUAB
```

`ROUTE-NAME=N1,…,Nn` (name charset `A-Z 0-9 -`, at least two tokens). A token is:

* **a point** — flown;
* **another course** — its expanded sequence spliced in (`WAU-TMU`);
* **an arrival** — its fixes **and its facility** spliced in, so the route lands there by that
  arrival (`APR.prep` case 1 records it, constraints and missed approach included);
* **a departure** — its fixes spliced in (not its facility); `DEP.plan` then flies the strip end
  that departure names instead of choosing one;
* **a facility** (`TMU36`, `TMUH01`) — a route that lands on that one.

A go-around id is not a route and is skipped. Unknown names are skipped (the route is silently
shortened — #24 refuses to save one). Cycles are bounded by `CFG.COURSE_MAX_REF`. Two identical
fixes in a row collapse (`pushFix`).

Courses are also the **auto-router's graph** (undirected; first and last points are hubs).
**Routes run aerodrome to aerodrome** — a route that ends at `TMU` leaves the facility and the
arrival to the FMS (§3.6).

---

## 3. `landing.db` — facilities and procedures

The header block at the top of the file **is the specification**; #24 reproduces it verbatim
(`LANDING_HEADER`, the same text as `_airways/landing.header` — in this package `tools/airways-convert/landing.header`). Sections are regenerated in the
order pads, runways, go-around circuits, departures, arrivals.

### 3.1 A HELIPAD

```
TMUH01=heli,x,z,altitude,direction            TMUH01=heli,666,588,64,n
```

`<AERO>H<nn>`. `altitude` is the **surveyed surface Y**; `direction` is `n/e/s/w`, `x` for don't
care, or a compass heading in degrees (the nose on the pad).

> **A `heli` record is only a 3D point.** Nothing promises there is anything solid under it (WCL
> sits at Y 226 with open air below). The pad machine probes rather than trusting the altitude
> (02 §7).

### 3.2 A RUNWAY — one record per strip

```
TMU18=rwy,startX,startZ,endX,endZ,altitude,width
TMU18=rwy,609,598,609,893,64,narrow
```

* The key is `<AERO><two-digit bearing>[L|R|C]` and names the end at **start**: TMU18 lands *from*
  (609,598) *towards* (609,893), compass 180. The **other end is derived** — reciprocal bearing,
  L↔R, C stays — so the same record also defines TMU36, landing the other way from (609,893).
* Both ends are full landing sites to every reader (type `rwy`, `dir` = compass bearing,
  `rwyLen` = the distance between the two points, `x,z` = that end's threshold). Everything in
  02 §7 (glidepath, rollout, go-around) and §7b (take-off roll) runs on them unchanged.
* `width` is `narrow` or `wide`. A **narrow** strip refuses an airframe whose `apconf.lua` says
  `CFG.ATC.WIDE = true`: the FMS never chooses it (`APR.eligible`), and #87 treats it as the
  `narrow` remark whatever `sites.db` says.
* **Both ends are usable both ways** unless a departure or arrival says otherwise: the procedures
  decide which end is used (§3.6, 02 §7b).

### 3.3 A go-around CIRCUIT (`goaround-wp`) and LEG (`goaround`)

Unchanged in shape; the runway they serve is now named by its designator
(`TMU36_GAWP=goaround-wp,150,TMU36,TAIMU,…,TMU36`).


### 3.4 A DEPARTURE

```
<AERO>D<A-Z>=dep,<facility>                 WAXDA=dep,WAX06
```

Fixes: `WAXDA01`, `WAXDA02`, … in `points.db`, flown in number order **from** the facility. A
departure from a strip end takes off in that end's landing direction (WAX06: from the 06
threshold towards the far end). Its last fix is where it meets the en-route network; the FMS
joins the route wherever that is cheapest (02 §7c).

### 3.5 An ARRIVAL

```
<AERO>A<A-Z>=arr,<facility>[,<missed approach id>]     TMUAB=arr,TMU36,TMU36_GAWP
```

Fixes `TMUAB01…`, flown in order **into** the facility. The optional third field names the
go-around circuit that is this arrival's missed approach (a published pairing beats matching by
name, 02 §7 Go-around). An arrival is **never reversed**.

### 3.6 How the FMS uses them

* **Destination an aerodrome** (`TMU`): `CFG.PROC.PREFER_PAD` airframes land on a pad (an arrival
  only if one ends at a pad); otherwise the cheapest eligible arrival among all its facilities;
  otherwise — nothing published — the facility that best suits the arrival direction, direct.
* **Destination a facility**: a route that names the arrival is recorded as is; a plan already
  lined up on the runway is left alone; else the cheapest arrival to that facility.
* **Departure**: at a plan commit standing on a strip (or parked on a pad that publishes one).
* Full detail: [02-fms-autopilot.md](02-fms-autopilot.md) §7 (Arrivals) and §7c (Departures).

### 3.7 CIRCLING

Points `<fix>C01…C<nn>` make a loop owned by `<fix>`: fix → C01 → … → Cnn → fix. When the plan is
built the FMS splices in as many laps as the altitude change needs (never more than
`CFG.PROC.MAX_LAPS`): for an arrival, enough that the glidepath extended back reaches ALT-AP's
selection at the owner; for a departure, enough that every `alt>=` after the owner can be met at
`CFG.PROC.CLIMB_GRAD`. A loop must be a loop — a reversal inside it is removed by
`collapseReversals` like any other.

### 3.8 Which shapes are PATTERNS

```lua
APR.PATTERNS = { goaround = true, ["goaround-wp"] = true, dep = true, arr = true }
```

`isLandingSite(name)` = a record that is not a pattern. Listed by name, so a hand-added *site*
type still lands and a new *pattern* shape must be named before anything treats it as one.
**The retired `appr` shape is skipped by every reader.**

---

## 4. Editing

| where | durability |
|---|---|
| **the Stevensen Chart** (TODO 10) | writes #24's files; broadcast on the next send |
| **#24's files by hand** | authoritative; the server re-reads its disk before every send |
| **#24's editor** | points and courses only (a procedure point keeps its tags across an edit). Landing records can be **browsed and deleted**, not edited |
| an aircraft's **EDIT DATA** screens | **transient** — the next sync from #24 overwrites them |

A refresh cannot move a plan being flown: `NAV.points` and `NAV.landSite` are snapshots
(invariant I6).

---

## 5. Where the copies live

| computer | why |
|---|---|
| #8, #16, #28, #39, #74, #46 | the FMS flies it |
| #44, #64 | the scope draws the map (facilities from `landing.db`; procedure points are not drawn) |
| #67, #70, #71 | the GPWS resolves the SITE datum from the facilities |
| #87 | the ATC controller: `points.db`, `landing.db` and **`sites.db`** |
| **#24** | the master |

---

## 6. Checklist for adding an aerodrome

1. `points.db` — a **3-letter** reference point.
2. `landing.db` — its pads (`<AERO>H01=heli,…`) and strips (`<AERO><bearing>=rwy,…`), surveyed
   surface Y (stand on it, read the block's Y, add 1), width.
3. An **arrival for each direction** the field is arrived from, ending at the strip end it lands
   on, with `alt>=` at each fix and `iaf` where the procedure may be joined; a `goaround-wp`
   circuit for each strip end, named as the arrival's missed approach.
4. A **departure** for each direction it is left in (the "reverse of an arrival" is a separate
   departure with its own points).
5. A **course** to and from it, starting/ending at the aerodrome — that makes it a hub.
6. `sites.db` — all of its facilities, **both ends of every strip**.
7. Check #68's terrain coverage, and confirm on #24's CLIENTS roster that the fleet acked.

---

## 7. `sites.db` — the ATC controller's sites

```
TMU=TMUH01,TMU36,TMU18,TMU27,TMU09
NUK=NUKH01,NUK18,NUK36
```

`SITE=FACILITY,FACILITY(remark …)`. Facility names are pads and strip ends (`%w+`). When the one
an aircraft asked for is taken, #87 offers the others **in the order written**. A facility belongs
to one site; an unknown remark closes it. **`narrow` comes from the strip's width now** and need
not be written here (it still may be). A facility in no site is uncontrolled — list both ends of
a strip. Only #87 reads it; it travels in the sync's `sites` field ([01](01-protocols.md) §7).
