# Stevensen Chart

The fleet's waypoint and airways editor: a chart of the world with the nav database on
it, an editor for aerodromes, runways, helipads, departures, arrivals, circling loops, en-route
points and courses, and a checker that says whether a procedure can be flown and whether it
clears the ground.

```
./run.sh                      # http://127.0.0.1:8765/
```

Python 3 stdlib + numpy + Pillow, and `lua` (for reading the airframes' `apconf.lua`). No internet,
no CDN.

## Setting it up

1. Build `terrainbuild.jar` (`../terrain-data-server/terrainbuild/build.sh`) and put it beside your
   server launcher, then write the relief once: `java -jar terrainbuild.jar relief` (it lands in
   `relief/` beside the jar; `terrain-update.sh` keeps it current afterwards).
2. `cp config.example.json config.json` and fill in the paths:
   * `data_dir` — the **nav data server's** computer folder in the world save
     (`world/computercraft/computer/<id>`), where its four `.db` files are;
   * `agt_dir` — the terrain database (`world/computercraft/disk/<id>/terrain`);
   * `relief_dir` — the `relief/` folder from step 1;
   * `fms_dirs` — one or more FMS computer folders: validation reads each one's `apconf.lua`.
3. `./run.sh` and open http://127.0.0.1:8765/. **`config.json` is read at start-up** — restart
   after changing it.

## What it edits

`config.json`'s `data_dir`: the nav data server's master `.db` files. The server watches them and
broadcasts a save here ~1–2 s after it lands; each FMS applies it the moment it is on its HOME or
STATUS screen (never under a picker or editor).

* Every save first copies the previous files to `history/<timestamp>/`.
* A save is refused (HTTP 409) if the files changed on disk since you loaded them — the nav data
  server's own editor, a hand edit or another tab. Reload and redo.
* A save is refused (422) on STRUCTURAL errors — anything the FMS would skip or misread.
  Flyability and terrain findings never block a save; they are for you to judge.
* The format is `../docs/09-navigation-database.md`. The writer produces the same layout and
  headers as #24's.

## The chart

* **Relief** is drawn from `relief/`, one 512×512 data PNG per region written by
  `terrainbuild.jar relief` from the world's heightmaps (ground height, water, canopy). Styled
  here: tan bands every few tens of metres above sea level, light hillshade, pale water.
  `terrain-update.sh` refreshes it with the terrain database every 5 minutes; stale tiles in
  `cache/` re-render themselves.
* **Hatched red** chunks are floating terrain (islands, overhangs) from the **autopilot's own
  terrain database** (disk #1's `.agt`, what #68 serves the GPWS).
* Symbols: aerodrome = blue ring, en-route fix = triangle, procedure fix = 4-point star,
  runway = black bar (dashed centre = narrow), helipad = H. Arrivals green, departures purple,
  missed-approach circuits grey dashed, circling dotted. A procedure's altitude window is drawn
  the Jeppesen way: a bar **under** the figure = at or above, **over** it = at or below.
* The footer reads world x, z, the relief ground and the database's charted top under the
  cursor.

## Editing

* Pick an aerodrome on the left. Select a facility to edit it (drag a runway's ends: its
  designator follows the bearing, and the procedures follow the rename), create procedures, or
  ask for a **suggestion** — straight-in / left base / right base arrivals, straight / left /
  right departures, and **Reverse → new departure** (or arrival) from an existing procedure.
  A suggestion is a dashed preview with its own validation; **Accept** or **Reject**.
* Select a procedure: its fixes as a table (x, z, `alt>=`, `alt<=`, `spd<=`, IAF), drag fixes on
  the chart, **Append fixes** / **Insert after** by clicking the chart (Esc to stop), delete a
  fix (the rest renumber, and their circling loops follow). Select a fix to draw its
  **circling loop**.
* **Line up with the runway.** A selected procedure's extended centreline is drawn dashed, with
  distance ticks out from the field and, for an arrival onto a strip, an amber bar at the
  checker's straight-in FINAL minimum. The fix table's **out** column is each fix's distance
  along that line, red italic when the fix is off it; type a distance to put the fix ON the line
  there. **Line up <fix>**, **Line up <fix>…threshold** (a departure: **strip…<fix>**) and
  **Line up all** move fixes square onto the line, keeping their distance out. Tick **snap to
  centreline** (or hold **Shift**) and dragged and click-placed fixes slide along it. An arrival's
  line runs back from the threshold it lands on, a departure's on from the far end it lifts off
  from; a helipad uses its heading (`dir x` has none).
* En-route points move or delete only with **edit en-route** ticked.
* Ctrl+Z undoes, up to 80 steps. Nothing touches disk before **Save**.

## Validation

Run on every change (and by **Validate**). Per procedure, against every FMS airframe's own
figures (read from each `apconf.lua` listed in `config.json`'s `fms_dirs`):

* **structure** — names, facility and aerodrome, fixes present, tags sane, the missed approach
  exists and serves this runway end, runway designator vs. its bearing, course references;
* **turns** — a reversal (≥165°) is removed by the FMS (`collapseReversals`): an error. A turn
  tighter than an airframe's minimum radius over the legs it has: a warning. One that only slows
  the aircraft down: info;
* **arrival** — lined up with the runway, far enough out for the straight-in FINAL fix, has a
  missed approach, and no `alt>=` floor above the glidepath (it would arrive high);
* **departure** — every `alt>=` reachable at `CFG.PROC.CLIMB_GRAD`, or a circling loop before it;
* **terrain** — the planned altitude along every leg against the highest charted top within
  48 m either side (the GPWS database: errs high by up to 7 m, includes floating terrain);
  under `terrain_margin` (30 m) a warning, below the ground an error. The last/first 400 m at the
  field are the landing and take-off laws' business and are not checked;
* **circling** — the loop's turns, and how much a lap climbs or descends.

## Files

| | |
|---|---|
| `server.py` | HTTP server and JSON API (`/api/db`, `/api/validate`, `/api/suggest`, `/api/save`, `/api/height`, `/tiles/z/x/y.png`) |
| `navdb.py` | parse / write the `.db` files — the same patterns as `autopilot.lua` and #24 |
| `procgen.py` | validation and suggestions |
| `terrain.py` | the `.agt` reader and the chart tile renderer |
| `airframes.lua` | dumps the figures validation needs from each `apconf.lua` |
| `landing.header` | `landing.db`'s spec header (same text #24 writes) |
| `relief/` `cache/` `history/` | data, rendered tiles, save backups (not in git) |
