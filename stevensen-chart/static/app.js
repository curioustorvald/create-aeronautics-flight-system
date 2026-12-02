// Stevensen Chart -- client. World frame: x east, z south (north = z-), so the chart is north-up
// with screen y = world z. Everything edits the in-memory MODEL; nothing reaches disk before Save.
"use strict";

const $ = (id) => document.getElementById(id);
const cv = $("map"), cx2 = cv.getContext("2d");
const PROC_RE = /^([A-Z]{3}[DA][A-Z])(\d\d)(?:C(\d\d))?$/;
const RWY_RE = /^([A-Z]{3})(\d\d)([LRC]?)$/;

let M = null;                 // the model: {points, courses, landing, sites, stamp, airframes}
let FAC = {};                 // derived facilities
let PT = {};                  // name -> point
let view = { x: 600, z: 600, s: 0.5 };   // centre and pixels per block
let sel = null;               // {kind, name, proc?}
let selAero = null;
let mode = null;              // {kind, ...} -- a click on the map completes it
let lineup = false;           // snap the selected procedure's fixes onto its centreline (Shift does it once)
let undo = [], dirty = false, report = [], suggestion = null;
const tiles = new Map();

// ------------------------------------------------------------------------------- model helpers
function procOf(n) { const m = PROC_RE.exec(n); return m ? { id: m[1], n: +m[2], c: m[3] ? +m[3] : null } : null; }
function otherEnd(k) {
  const m = RWY_RE.exec(k); if (!m) return null;
  const r = (+m[2] + 17) % 36 + 1, s = { L: "R", R: "L" }[m[3]] ?? m[3];
  return m[1] + String(r).padStart(2, "0") + s;
}
function bearing(dx, dz) { return ((Math.atan2(dx, -dz) * 180 / Math.PI) + 360) % 360; }
function desig(b) { let n = Math.round(b / 10) % 36; return n === 0 ? 36 : n; }
function dirVec(d) {
  if (typeof d === "number") { const r = d * Math.PI / 180; return [Math.sin(r), -Math.cos(r)]; }
  return { n: [0, -1], s: [0, 1], e: [1, 0], w: [-1, 0] }[d] || null;
}
function derive() {
  FAC = {}; PT = {};
  for (const p of M.points) PT[p.name] = p;
  for (const l of M.landing) {
    if (l.type === "heli") FAC[l.name] = { name: l.name, type: "heli", x: l.x, z: l.z, alt: l.alt, dir: l.dir, aero: l.name.slice(0, 3), rec: l };
    else if (l.type === "rwy") {
      const b = bearing(l.x2 - l.x1, l.z2 - l.z1), len = Math.hypot(l.x2 - l.x1, l.z2 - l.z1), o = otherEnd(l.name);
      FAC[l.name] = { name: l.name, type: "rwy", x: l.x1, z: l.z1, ex: l.x2, ez: l.z2, alt: l.alt, dir: b, len, width: l.width, aero: l.name.slice(0, 3), other: o, rec: l };
      if (o) FAC[o] = { name: o, type: "rwy", x: l.x2, z: l.z2, ex: l.x1, ez: l.z1, alt: l.alt, dir: (b + 180) % 360, len, width: l.width, aero: l.name.slice(0, 3), other: l.name, rec: l };
    }
  }
}
const rec = (n) => M.landing.find((l) => l.name === n);
function fixes(pid) {
  return M.points.filter((p) => { const q = procOf(p.name); return q && q.id === pid && q.c === null; })
    .sort((a, b) => procOf(a.name).n - procOf(b.name).n);
}
function circ(owner) {
  return M.points.filter((p) => p.name.startsWith(owner + "C") && procOf(p.name) && procOf(p.name).c !== null)
    .sort((a, b) => procOf(a.name).c - procOf(b.name).c);
}
// The extended centreline a procedure flies: from where it meets the facility (an arrival: the
// threshold it lands on; a departure: the far end it lifts off from), u pointing AWAY from the
// field. A pad uses its heading. null when there is no line: no header, no facility, a pad
// with dir x.
function centreline(pid) {
  const l = rec(pid), f = l && FAC[l.fac], d = f && dirVec(f.dir);
  if (!d) return null;
  if (l.type === "arr") return { ox: f.x, oz: f.z, ux: -d[0], uz: -d[1], f, arr: true };
  return { ox: f.type === "rwy" ? f.ex : f.x, oz: f.type === "rwy" ? f.ez : f.z, ux: d[0], uz: d[1], f, arr: false };
}
// along: metres out from the field along the line; off: metres either side of it.
function alongCL(cl, x, z) { const dx = x - cl.ox, dz = z - cl.oz; return { along: dx * cl.ux + dz * cl.uz, off: dx * cl.uz - dz * cl.ux }; }
function onCL(cl, along) { const t = Math.max(10, along); return [Math.round(cl.ox + cl.ux * t), Math.round(cl.oz + cl.uz * t)]; }
function snapCL(cl, x, z) { return onCL(cl, alongCL(cl, x, z).along); }
// The checker's straight-in FINAL minimum (procgen.arrival): the most demanding airframe's x1.2.
function finalMin() { return Math.max(0, ...(M.airframes || []).map((a) => a.final_min || 0)) * 1.2; }
function procs(aero) { return M.landing.filter((l) => (l.type === "dep" || l.type === "arr") && l.name.startsWith(aero)); }
function aeros() { return M.points.filter((p) => p.name.length === 3).map((p) => p.name).filter((a) => Object.values(FAC).some((f) => f.aero === a)); }
function posOf(name) { return PT[name] || FAC[name] || null; }
function nextFree(prefix, width) {
  for (let i = 1; i < 10 ** width; i++) { const n = prefix + String(i).padStart(width, "0"); if (!PT[n] && !FAC[n] && !rec(n)) return n; }
}
function nextProcId(aero, k) {
  for (const c of "ABCDEFGHIJKLMNOPQRSTUVWXYZ") { const id = aero + k + c; if (!rec(id) && fixes(id).length === 0) return id; }
}
function renameEverywhere(oldN, newN) {
  for (const c of M.courses) c.seq = c.seq.map((t) => (t === oldN ? newN : t));
  for (const l of M.landing) if (l.seq) l.seq = l.seq.map((t) => (t === oldN ? newN : t));
}
// Give a procedure's fixes their numbers again after an insert/delete/reorder; circling points
// follow their owner (they are named after it).
function renumber(pid, list) {
  const tmp = list.map((p, i) => {
    const kids = circ(p.name);
    const t = "~" + i; renameEverywhere(p.name, t); p.name = t;
    kids.forEach((k, j) => { k.name = t + "C" + String(j + 1).padStart(2, "0"); });
    return { p, kids };
  });
  tmp.forEach(({ p, kids }, i) => {
    const n = pid + String(i + 1).padStart(2, "0"), old = p.name;
    renameEverywhere(old, n); p.name = n;
    kids.forEach((k, j) => { k.name = n + "C" + String(j + 1).padStart(2, "0"); });
  });
}

// --------------------------------------------------------------------------------- mutations
function mut(fn, keepSel) {
  undo.push(JSON.stringify(M)); if (undo.length > 80) undo.shift();
  fn(); derive(); setDirty(true);
  if (!keepSel && sel && !exists(sel)) sel = null;
  refresh(); scheduleValidate();
}
function exists(s) {
  if (s.kind === "fix" || s.kind === "point") return !!PT[s.name];
  if (s.kind === "fac") return !!FAC[s.name];
  if (s.kind === "proc" || s.kind === "ga") return !!rec(s.name);
  if (s.kind === "course") return M.courses.some((c) => c.name === s.name);
  return true;
}
function setDirty(d) { dirty = d; $("dirty").textContent = d ? "● unsaved" : ""; }
function toast(t, cls) { const e = $("toast"); e.textContent = t; e.className = cls || ""; clearTimeout(toast.t); toast.t = setTimeout(() => (e.textContent = ""), 6000); }

// ----------------------------------------------------------------------------------- the map
function resize() { const r = cv.getBoundingClientRect(); cv.width = r.width * devicePixelRatio; cv.height = r.height * devicePixelRatio; draw(); }
const W = () => cv.width / devicePixelRatio, Hh = () => cv.height / devicePixelRatio;
function w2s(x, z) { return [(x - view.x) * view.s + W() / 2, (z - view.z) * view.s + Hh() / 2]; }
function s2w(sx, sy) { return [(sx - W() / 2) / view.s + view.x, (sy - Hh() / 2) / view.s + view.z]; }

function tileImg(z, tx, tz) {
  const k = `${z}/${tx}/${tz}`;
  let t = tiles.get(k);
  if (!t) {
    t = new Image(); t.onload = () => draw(); t.src = `/tiles/${k}.png`; tiles.set(k, t);
    if (tiles.size > 900) tiles.delete(tiles.keys().next().value);
  }
  return t.complete && t.naturalWidth ? t : null;
}

function draw() {
  if (!M) return;
  const c = cx2, dpr = devicePixelRatio;
  c.setTransform(dpr, 0, 0, dpr, 0, 0);
  c.fillStyle = "#f6f4ec"; c.fillRect(0, 0, W(), Hh());
  // relief tiles
  const z = Math.max(0, Math.min(7, Math.round(Math.log2(1 / view.s))));
  const span = 256 * 2 ** z;
  const [x0, z0] = s2w(0, 0), [x1, z1] = s2w(W(), Hh());
  c.imageSmoothingEnabled = view.s < 2 ** -z;
  for (let tx = Math.floor(x0 / span); tx <= Math.floor(x1 / span); tx++)
    for (let tz = Math.floor(z0 / span); tz <= Math.floor(z1 / span); tz++) {
      const im = tileImg(z, tx, tz);
      if (!im) continue;
      const [sx, sy] = w2s(tx * span, tz * span);
      c.drawImage(im, sx, sy, span * view.s + 0.5, span * view.s + 0.5);
    }
  c.fillStyle = "rgba(255,255,255,0.18)"; c.fillRect(0, 0, W(), Hh());   // chart paper wash
  drawAirways(c); drawCircuits(c); drawCentreline(c); drawProcedures(c); drawFacilities(c); drawPoints(c);
  if (suggestion) drawSuggestion(c);
  drawReportMarks(c);
  drawScale(c);
}

function line(c, pts, col, w, dash) {
  c.strokeStyle = col; c.lineWidth = w; c.setLineDash(dash || []);
  c.beginPath(); pts.forEach(([x, z], i) => { const [sx, sy] = w2s(x, z); i ? c.lineTo(sx, sy) : c.moveTo(sx, sy); }); c.stroke();
  c.setLineDash([]);
}
function arrow(c, a, b, col) {
  const [ax, ay] = w2s(a[0], a[1]), [bx, by] = w2s(b[0], b[1]);
  const len = Math.hypot(bx - ax, by - ay); if (len < 40) return;
  const mx = (ax + bx) / 2, my = (ay + by) / 2, ang = Math.atan2(by - ay, bx - ax);
  c.fillStyle = col; c.beginPath();
  c.moveTo(mx + 6 * Math.cos(ang), my + 6 * Math.sin(ang));
  c.lineTo(mx - 5 * Math.cos(ang) + 4 * Math.sin(ang), my - 5 * Math.sin(ang) - 4 * Math.cos(ang));
  c.lineTo(mx - 5 * Math.cos(ang) - 4 * Math.sin(ang), my - 5 * Math.sin(ang) + 4 * Math.cos(ang));
  c.fill();
}
function label(c, x, z, text, col, dx = 8, dy = -6, font = "11px system-ui") {
  const [sx, sy] = w2s(x, z); c.font = font; c.lineWidth = 3; c.strokeStyle = "rgba(255,255,255,.9)";
  if (dx < 0) dx = dx - c.measureText(text).width;      // negative dx: right-aligned, left of the point
  c.strokeText(text, sx + dx, sy + dy); c.fillStyle = col; c.fillText(text, sx + dx, sy + dy);
}
// Jeppesen-style altitude window: a bar UNDER the figure is "at or above", OVER is "at or below".
function constraints(c, p, col) {
  const t = p.tags || {}; const [sx, sy] = w2s(p.x, p.z); let y = sy + 8;
  c.font = "bold 11px system-ui"; c.fillStyle = col; c.strokeStyle = col; c.lineWidth = 1;
  const put = (txt, under, over) => {
    const w = c.measureText(txt).width; c.fillText(txt, sx + 8, y + 9);
    if (under) { c.beginPath(); c.moveTo(sx + 8, y + 11.5); c.lineTo(sx + 8 + w, y + 11.5); c.stroke(); }
    if (over) { c.beginPath(); c.moveTo(sx + 8, y - 0.5); c.lineTo(sx + 8 + w, y - 0.5); c.stroke(); }
    y += 13;
  };
  if (t.hi != null && t.lo != null && t.hi === t.lo) put(String(t.lo), true, true);
  else { if (t.hi != null) put(String(t.hi), false, true); if (t.lo != null) put(String(t.lo), true, false); }
  if (t.spd != null) put("MAX " + t.spd, false, false);
  if (t.iaf) put("IAF", false, false);
}

function drawAirways(c) {
  const seen = new Set();
  const selC = sel && sel.kind === "course" ? sel.name : null;
  for (const crs of M.courses) {
    const pts = expand(crs.seq).map(posOf).filter(Boolean);
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], b = pts[i], k = [a.x, a.z, b.x, b.z].join();
      if (crs.name === selC) { line(c, [[a.x, a.z], [b.x, b.z]], "#d1450b", 3); arrow(c, [a.x, a.z], [b.x, b.z], "#d1450b"); continue; }
      if (seen.has(k)) continue; seen.add(k);
      line(c, [[a.x, a.z], [b.x, b.z]], "rgba(70,90,120,.55)", 1);
    }
  }
}
function expand(seq, depth = 0) {
  const out = [];
  for (const t of seq) {
    const crs = M.courses.find((c) => c.name === t);
    const r = rec(t);
    if (PT[t] || FAC[t]) out.push(t);
    else if (crs && depth < 4) out.push(...expand(crs.seq, depth + 1));
    else if (r && (r.type === "arr" || r.type === "dep")) { out.push(...fixes(t).map((p) => p.name)); if (r.type === "arr") out.push(r.fac); }
  }
  return out;
}
function drawCircuits(c) {
  for (const l of M.landing) if (l.type === "goaround-wp") {
    const pts = l.seq.map(posOf).filter(Boolean).map((p) => [p.x, p.z]);
    const on = sel && (sel.name === l.name || (sel.kind === "proc" && rec(sel.name) && rec(sel.name).ga === l.name));
    line(c, pts, on ? "#374151" : "rgba(107,114,128,.6)", on ? 2 : 1, [6, 4]);
  }
}
function procPath(l) {
  const f = FAC[l.fac], fx = fixes(l.name);
  const pts = fx.map((p) => [p.x, p.z]);
  if (f) { if (l.type === "arr") pts.push([f.x, f.z]); else pts.unshift([f.type === "rwy" ? f.ex : f.x, f.type === "rwy" ? f.ez : f.z]); }
  return { pts, fx };
}
// The selected procedure's extended centreline, with distance ticks out from the field and (an
// arrival onto a strip) the bar the last fix has to be beyond for a straight-in FINAL.
function drawCentreline(c) {
  if (!sel || (sel.kind !== "proc" && sel.kind !== "fix")) return;
  const pid = sel.proc || sel.name, cl = centreline(pid);
  if (!cl) return;
  const fm = cl.arr && cl.f.type === "rwy" ? finalMin() : 0;
  const far = Math.max(fm * 2.5, 1500, ...fixes(pid).map((p) => alongCL(cl, p.x, p.z).along + 400));
  const at = (t) => [cl.ox + cl.ux * t, cl.oz + cl.uz * t];
  const col = lineup ? "rgba(209,69,11,.9)" : "rgba(29,35,48,.55)";
  line(c, [at(0), at(far)], col, lineup ? 1.5 : 1, [10, 5]);
  const step = [100, 250, 500, 1000, 2000, 5000].find((s) => s * view.s >= 45) || 10000;
  const nx = -cl.uz, nz = cl.ux;      // perpendicular, for the ticks
  c.strokeStyle = col; c.lineWidth = 1;
  for (let t = step; t <= far; t += step) {
    const [x, z] = at(t), [a, b] = w2s(x + nx * 5 / view.s, z + nz * 5 / view.s), [d, e] = w2s(x - nx * 5 / view.s, z - nz * 5 / view.s);
    c.beginPath(); c.moveTo(a, b); c.lineTo(d, e); c.stroke();
    label(c, x, z, t >= 1000 ? (t / 1000) + " km" : t + " m", col, 7, 12, "10px system-ui");
  }
  if (fm) {
    const [x, z] = at(fm), [a, b] = w2s(x + nx * 12 / view.s, z + nz * 12 / view.s), [d, e] = w2s(x - nx * 12 / view.s, z - nz * 12 / view.s);
    c.strokeStyle = "#b7791f"; c.lineWidth = 2.5; c.beginPath(); c.moveTo(a, b); c.lineTo(d, e); c.stroke();
    label(c, x, z, `FINAL ≥ ${Math.round(fm)} m`, "#b7791f", -14, -8, "bold 10px system-ui");
  }
}
function drawProcedures(c) {
  for (const l of M.landing) {
    if (l.type !== "arr" && l.type !== "dep") continue;
    const on = sel && ((sel.kind === "proc" && sel.name === l.name) || (sel.kind === "fix" && sel.proc === l.name));
    const atAero = selAero && l.name.startsWith(selAero);
    if (!on && !atAero && view.s < 0.12) continue;
    const col = l.type === "arr" ? "#0b6e4f" : "#8a2b70";
    const { pts, fx } = procPath(l);
    line(c, pts, on ? col : col + "99", on ? 3 : 1.5);
    for (let i = 1; i < pts.length; i++) arrow(c, pts[i - 1], pts[i], on ? col : col + "aa");
    for (const p of fx) {
      const loop = circ(p.name);
      if (loop.length) line(c, [[p.x, p.z], ...loop.map((q) => [q.x, q.z]), [p.x, p.z]], col, on ? 2 : 1, [2, 3]);
      if (on) for (const q of loop) { dot(c, q, col, 3); label(c, q.x, q.z, q.name.slice(7), col); }
    }
    for (const p of fx) {
      fixSym(c, p, on ? (sel.name === p.name ? "#d1450b" : col) : col + "aa", on);
      if (on || view.s > 0.25) { label(c, p.x, p.z, p.name, col, -9, -6, "bold 11px system-ui"); if (on) constraints(c, p, col); }
    }
  }
}
function dot(c, p, col, r) { const [sx, sy] = w2s(p.x, p.z); c.fillStyle = col; c.beginPath(); c.arc(sx, sy, r, 0, 7); c.fill(); }
function fixSym(c, p, col, big) {   // a procedure fix: the RNAV 4-point star
  const [sx, sy] = w2s(p.x, p.z), r = big ? 6 : 4;
  c.fillStyle = col; c.beginPath();
  for (let i = 0; i < 8; i++) { const a = i * Math.PI / 4, rr = i % 2 ? r * 0.35 : r; c.lineTo(sx + rr * Math.sin(a), sy - rr * Math.cos(a)); }
  c.fill();
}
function drawFacilities(c) {
  const done = new Set();
  for (const f of Object.values(FAC)) {
    const on = sel && sel.kind === "fac" && (sel.name === f.name || sel.name === f.other);
    if (f.type === "rwy") {
      if (done.has(f.rec.name)) continue; done.add(f.rec.name);
      const r = f.rec;
      const wpx = Math.max(3, (r.width === "wide" ? 30 : 18) * view.s);
      line(c, [[r.x1, r.z1], [r.x2, r.z2]], on ? "#d1450b" : "#111", wpx);
      if (r.width === "narrow") line(c, [[r.x1, r.z1], [r.x2, r.z2]], "#fff", 1, [4, 4]);
      for (const end of [FAC[r.name], FAC[otherEnd(r.name)]]) if (end) {
        const v = dirVec(end.dir); label(c, end.x - v[0] * 40 / Math.max(view.s, .05) * .3, end.z - v[1] * 40 / Math.max(view.s, .05) * .3,
          end.name.slice(3), "#111", -8, 4, "bold 11px system-ui");
      }
    } else {
      const [sx, sy] = w2s(f.x, f.z);
      c.strokeStyle = on ? "#d1450b" : "#111"; c.lineWidth = 1.5; c.strokeRect(sx - 6, sy - 6, 12, 12);
      c.font = "bold 9px system-ui"; c.fillStyle = c.strokeStyle; c.fillText("H", sx - 3, sy + 3);
      if (view.s > 0.3) label(c, f.x, f.z, f.name, "#111");
    }
  }
}
function drawPoints(c) {
  for (const p of M.points) {
    if (procOf(p.name)) continue;
    const on = sel && sel.kind === "point" && sel.name === p.name;
    const [sx, sy] = w2s(p.x, p.z);
    if (sx < -20 || sy < -20 || sx > W() + 20 || sy > Hh() + 20) continue;
    if (p.name.length === 3) {
      c.strokeStyle = on ? "#d1450b" : "#1d4e89"; c.lineWidth = 2; c.beginPath(); c.arc(sx, sy, 7, 0, 7); c.stroke();
      label(c, p.x, p.z, p.name, "#1d4e89", 10, -8, "bold 12px system-ui");
    } else {
      if (view.s < 0.05 && !on) continue;
      c.strokeStyle = on ? "#d1450b" : "#334155"; c.lineWidth = 1.2; c.beginPath();
      c.moveTo(sx, sy - 5); c.lineTo(sx + 4.5, sy + 3); c.lineTo(sx - 4.5, sy + 3); c.closePath(); c.stroke();
      if (view.s > 0.08 || on) label(c, p.x, p.z, p.name, "#334155");
    }
  }
}
function drawSuggestion(c) {
  const s = suggestion, f = FAC[s.header.fac], pts = s.points.map((p) => [p.x, p.z]);
  if (f) { if (s.header.type === "arr") pts.push([f.x, f.z]); else pts.unshift([f.type === "rwy" ? f.ex : f.x, f.type === "rwy" ? f.ez : f.z]); }
  line(c, pts, "#0891b2", 3, [8, 5]);
  for (const p of s.points) { fixSym(c, p, "#0891b2", true); label(c, p.x, p.z, p.name, "#0891b2", -9); constraints(c, p, "#0891b2"); }
}
function drawReportMarks(c) {
  for (const r of visibleReport()) if (r.at && r.level !== "info") {
    const [sx, sy] = w2s(r.at[0], r.at[1]);
    c.strokeStyle = r.level === "error" ? "#b42318" : "#b7791f"; c.lineWidth = 2;
    c.beginPath(); c.arc(sx, sy, 11, 0, 7); c.stroke();
  }
}
function drawScale(c) {
  const target = 120 / view.s, p = 10 ** Math.floor(Math.log10(target));
  const len = [1, 2, 5, 10].map((k) => k * p).filter((v) => v <= target).pop();
  const y = Hh() - 34, x = W() - 20 - len * view.s;
  c.strokeStyle = "#111"; c.lineWidth = 2; c.beginPath(); c.moveTo(x, y); c.lineTo(x + len * view.s, y); c.stroke();
  c.font = "11px system-ui"; c.fillStyle = "#111"; c.fillText(len >= 1000 ? len / 1000 + " km" : len + " m", x, y - 4);
  c.fillText("N ↑", W() - 30, 18);
}

// ------------------------------------------------------------------------------ interaction
let drag = null;
function hit(sx, sy) {
  const near = (p, r = 9) => { const [a, b] = w2s(p.x, p.z); return Math.hypot(a - sx, b - sy) <= r; };
  if (sel && (sel.kind === "proc" || sel.kind === "fix")) {
    const pid = sel.proc || sel.name;
    for (const p of fixes(pid)) { if (near(p)) return { kind: "fix", name: p.name, proc: pid }; for (const q of circ(p.name)) if (near(q)) return { kind: "fix", name: q.name, proc: pid }; }
  }
  if (sel && sel.kind === "fac" && FAC[sel.name] && FAC[sel.name].type === "rwy") {
    const r = FAC[sel.name].rec;
    if (near({ x: r.x1, z: r.z1 })) return { kind: "rwyend", end: 1, name: r.name };
    if (near({ x: r.x2, z: r.z2 })) return { kind: "rwyend", end: 2, name: r.name };
  }
  for (const p of M.points) {
    const q = procOf(p.name);
    if (q && q.c === null && near(p, 7)) return { kind: "fix", name: p.name, proc: q.id };
  }
  for (const f of Object.values(FAC)) if (near(f, 10)) return { kind: "fac", name: f.name };
  for (const p of M.points) if (!procOf(p.name) && near(p, 8)) return { kind: "point", name: p.name };
  return null;
}
cv.addEventListener("mousedown", (e) => {
  const r = cv.getBoundingClientRect(), sx = e.clientX - r.left, sy = e.clientY - r.top;
  const [wx, wz] = s2w(sx, sy);
  if (mode) { completeMode(Math.round(wx), Math.round(wz), e.shiftKey); return; }
  const h = hit(sx, sy);
  if (h) {
    select(h);
    const movable = h.kind === "fix" || h.kind === "rwyend" || (h.kind === "fac" && FAC[h.name].type === "heli")
      || (h.kind === "point" && $("editEnroute").checked);
    drag = { h, sx, sy, moved: false, movable, snap: movable ? JSON.stringify(M) : null };
  } else drag = { pan: true, sx, sy, vx: view.x, vz: view.z };
});
window.addEventListener("mousemove", (e) => {
  const r = cv.getBoundingClientRect(), sx = e.clientX - r.left, sy = e.clientY - r.top;
  const [wx, wz] = s2w(sx, sy);
  $("cursor").textContent = `x ${Math.round(wx)}  z ${Math.round(wz)}` + (cursorInfo ? "  " + cursorInfo : "");
  hoverHeight(Math.round(wx), Math.round(wz));
  if (!drag) return;
  if (drag.pan) { view.x = drag.vx - (sx - drag.sx) / view.s; view.z = drag.vz - (sy - drag.sy) / view.s; draw(); return; }
  if (!drag.movable || Math.hypot(sx - drag.sx, sy - drag.sy) < 3) return;
  drag.moved = true;
  const X = Math.round(wx), Z = Math.round(wz), h = drag.h;
  if (h.kind === "rwyend") { const r = rec(h.name); if (h.end === 1) { r.x1 = X; r.z1 = Z; } else { r.x2 = X; r.z2 = Z; } }
  else if (h.kind === "fac") { const r = rec(h.name); r.x = X; r.z = Z; }
  else {
    const p = PT[h.name], q = procOf(h.name), cl = q && q.c === null && (lineup || e.shiftKey) ? centreline(q.id) : null;
    [p.x, p.z] = cl ? snapCL(cl, X, Z) : [X, Z];
  }
  derive(); draw(); if (sel && sel.kind !== "point") renderEditor();
});
window.addEventListener("mouseup", () => {
  if (drag && drag.moved) {
    undo.push(drag.snap); setDirty(true);
    if (drag.h.kind === "rwyend") fixRunwayName(drag.h.name);
    refresh(); scheduleValidate();
  }
  drag = null;
});
cv.addEventListener("wheel", (e) => {
  e.preventDefault();
  const r = cv.getBoundingClientRect(), sx = e.clientX - r.left, sy = e.clientY - r.top;
  const [wx, wz] = s2w(sx, sy);
  view.s = Math.min(8, Math.max(1 / 160, view.s * (e.deltaY < 0 ? 1.25 : 0.8)));
  view.x = wx - (sx - W() / 2) / view.s; view.z = wz - (sy - Hh() / 2) / view.s; draw();
}, { passive: false });
window.addEventListener("keydown", (e) => {
  if ((e.ctrlKey || e.metaKey) && e.key === "z") { e.preventDefault(); doUndo(); }
  if (e.key === "Escape") { setMode(null); suggestion = null; draw(); }
});
let cursorInfo = "", hhTimer = null;
function hoverHeight(x, z) {
  clearTimeout(hhTimer);
  hhTimer = setTimeout(async () => {
    const r = await (await fetch(`/api/height?x=${x}&z=${z}`)).json();
    cursorInfo = (r.ground != null ? `ground ${r.ground}` : "") + (r.charted != null ? `  charted top ${r.charted}` : r.uncharted ? "  (uncharted)" : "")
      + (r.obstacle ? "  FLOATING" : "");
    $("cursor").textContent = `x ${x}  z ${z}  ${cursorInfo}`;
  }, 150);
}
function doUndo() { if (!undo.length) return; M = { ...M, ...JSON.parse(undo.pop()) }; derive(); setDirty(true); if (sel && !exists(sel)) sel = null; refresh(); scheduleValidate(); }

function setMode(m) { mode = m; const b = $("modeBanner"); b.classList.toggle("hidden", !m); if (m) b.textContent = m.text + "  (Esc to cancel)"; }
async function groundAt(x, z) { const r = await (await fetch(`/api/height?x=${x}&z=${z}`)).json(); return r.ground ?? 64; }
async function completeMode(x, z, shift) {
  const m = mode;
  if (m.kind === "addfix") {
    const cl = (lineup || shift) && centreline(m.pid);
    if (cl) [x, z] = snapCL(cl, x, z);
    mut(() => {
      const list = fixes(m.pid);
      const p = { name: "~new", x, z, tags: {} };
      M.points.push(p);
      const at = m.after == null ? list.length : list.findIndex((q) => q.name === m.after) + 1;
      list.splice(at, 0, p); renumber(m.pid, list);
      sel = { kind: "fix", name: p.name, proc: m.pid };
      if (m.after != null) m.after = p.name;
    }, true);
    return;     // stays in the mode: keep clicking to add more
  }
  if (m.kind === "addcirc") {
    mut(() => { const n = circ(m.owner).length + 1; M.points.push({ name: m.owner + "C" + String(n).padStart(2, "0"), x, z, tags: {} }); }, true);
    return;
  }
  if (m.kind === "newpad") {
    const alt = await groundAt(x, z), name = nextFree(m.aero + "H", 2);
    setMode(null);
    mut(() => { M.landing.push({ name, type: "heli", x, z, alt, dir: "x" }); sel = { kind: "fac", name }; }, true);
    return;
  }
  if (m.kind === "newrwy") {
    if (!m.start) { m.start = [x, z]; setMode({ ...m, text: "click the far end of the strip" }); return; }
    const [x1, z1] = m.start, alt = await groundAt(x1, z1);
    let name = m.aero + String(desig(bearing(x - x1, z - z1))).padStart(2, "0");
    if (FAC[name] || FAC[otherEnd(name)]) { toast(`${name} exists -- add L/R/C by renaming`, "err"); name += "L"; }
    setMode(null);
    mut(() => { M.landing.push({ name, type: "rwy", x1, z1, x2: x, z2: z, alt, width: "narrow" }); sel = { kind: "fac", name }; }, true);
    return;
  }
  if (m.kind === "newpoint") {
    const name = (prompt("Name (3 letters = aerodrome/POI, 5 = waypoint)") || "").toUpperCase().trim();
    setMode(null);
    if (!/^[A-Z]{3}$|^[A-Z]{5}$/.test(name)) return toast("3 or 5 letters", "err");
    if (PT[name]) return toast(name + " exists", "err");
    mut(() => { M.points.push({ name, x, z, tags: {} }); sel = { kind: "point", name }; }, true);
  }
}
// A runway's designator follows its geometry when an end is dragged.
function fixRunwayName(n) {
  const r = rec(n); if (!r) return;
  const want = r.name.slice(0, 3) + String(desig(bearing(r.x2 - r.x1, r.z2 - r.z1))).padStart(2, "0") + (RWY_RE.exec(r.name)[3] || "");
  if (want === r.name) return;
  if (FAC[want] && FAC[want].rec !== r) return toast(`would be ${want}, which exists -- left as ${r.name}`, "err");
  const oldO = otherEnd(r.name), newO = otherEnd(want);
  for (const l of M.landing) { if (l.fac === r.name) l.fac = want; if (l.fac === oldO) l.fac = newO; }
  renameEverywhere(r.name, want); renameEverywhere(oldO, newO);
  r.name = want; derive(); sel = { kind: "fac", name: want };
  toast(`renamed ${n} -> ${want} (its procedures follow)`, "ok");
}

// --------------------------------------------------------------------------------- panels
function select(s) { sel = s; if (s) { const a = (s.proc || s.name || "").slice(0, 3); if (aeros().includes(a)) { selAero = a; $("aeroSel").value = a; } } refresh(); }
function fitTo(ps) {
  if (!ps.length) return;
  const xs = ps.map((p) => p.x), zs = ps.map((p) => p.z);
  const w = Math.max(...xs) - Math.min(...xs) + 400, hgt = Math.max(...zs) - Math.min(...zs) + 400;
  center((Math.max(...xs) + Math.min(...xs)) / 2, (Math.max(...zs) + Math.min(...zs)) / 2, Math.min(4, W() / w, Hh() / hgt));
}
function center(x, z, s) { view.x = x; view.z = z; if (s) view.s = s; draw(); }
function refresh() { renderAeroTree(); renderCourses(); renderEditor(); renderReport(); draw(); }

function renderAeroTree() {
  const s = $("aeroSel"), list = aeros();
  if (s.options.length !== list.length + 1) s.innerHTML = `<option value="">--</option>` + list.map((a) => `<option>${a}</option>`).join("");
  s.value = selAero || "";
  const t = $("aeroTree"); t.innerHTML = ""; if (!selAero) return;
  t.className = "tree";
  const add = (cls, text, s2, title) => { const d = document.createElement("div"); d.className = cls; d.textContent = text; if (title) d.title = title;
    if (s2) { d.onclick = () => { select(s2); const p = posOf(s2.name) || (s2.kind === "proc" && fixes(s2.name)[0]); if (p) center(p.x, p.z); }; if (sel && sel.kind === s2.kind && sel.name === s2.name) d.classList.add("sel"); }
    t.appendChild(d); };
  add("hd", "Facilities");
  for (const f of Object.values(FAC).filter((f) => f.aero === selAero).sort((a, b) => a.name.localeCompare(b.name)))
    add("item", `${f.name}  ${f.type === "rwy" ? Math.round(f.dir).toString().padStart(3, "0") + "° " + Math.round(f.len) + "m " + f.width : "pad"}  Y${f.alt}`, { kind: "fac", name: f.name });
  add("hd", "Arrivals");
  for (const l of procs(selAero).filter((l) => l.type === "arr")) add("item", `${l.name} → ${l.fac}  (${fixes(l.name).length})`, { kind: "proc", name: l.name });
  add("hd", "Departures");
  for (const l of procs(selAero).filter((l) => l.type === "dep")) add("item", `${l.name} ← ${l.fac}  (${fixes(l.name).length})`, { kind: "proc", name: l.name });
  const ga = M.landing.filter((l) => l.type === "goaround-wp" && l.seq.some((t) => t.startsWith(selAero)));
  if (ga.length) { add("hd", "Missed-approach circuits"); for (const l of ga) add("item", `${l.name}  min ${l.alt}`, { kind: "ga", name: l.name }); }
  const orphans = [...new Set(M.points.map((p) => procOf(p.name)).filter((q) => q && q.id.startsWith(selAero) && !rec(q.id)).map((q) => q.id))];
  if (orphans.length) { add("hd", "Points with no header"); orphans.forEach((o) => add("item", o, { kind: "proc", name: o })); }
}
function renderCourses() {
  const f = $("courseFilter").value.toUpperCase(), el = $("courseList"); el.innerHTML = "";
  for (const c of M.courses) if (!f || c.name.includes(f) || c.seq.includes(f)) {
    const d = document.createElement("div"); d.className = "item" + (sel && sel.kind === "course" && sel.name === c.name ? " sel" : "");
    d.textContent = `${c.name}  (${c.seq.length})`; d.onclick = () => select({ kind: "course", name: c.name }); el.appendChild(d);
  }
}
function h(tag, attrs, ...kids) {
  const e = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) { if (k.startsWith("on")) e[k] = v; else if (v === true) e.setAttribute(k, ""); else if (v != null && v !== false) e.setAttribute(k, v); }
  for (const k of kids.flat()) e.append(k instanceof Node ? k : document.createTextNode(String(k)));
  return e;
}
const num = (v, onset, ph) => h("input", { type: "number", value: v ?? "", placeholder: ph || "", onchange: (e) => onset(e.target.value === "" ? null : Math.round(+e.target.value)) });

function renderEditor() {
  const ed = $("editor"); ed.innerHTML = "";
  if (!sel) {
    ed.append(h("p", { class: "muted" }, "Select something on the chart, or an aerodrome on the left."));
    if (selAero) aeroButtons(ed);
    if ($("editEnroute").checked) ed.append(h("div", { class: "row" }, h("button", { onclick: () => setMode({ kind: "newpoint", text: "click to place the new point" }) }, "New en-route point")));
    return;
  }
  if (sel.kind === "proc" || sel.kind === "fix") return procEditor(ed, sel.proc || sel.name);
  if (sel.kind === "fac") return facEditor(ed, FAC[sel.name]);
  if (sel.kind === "point") return pointEditor(ed, PT[sel.name]);
  if (sel.kind === "course") return courseEditor(ed, M.courses.find((c) => c.name === sel.name));
  if (sel.kind === "ga") return gaEditor(ed, rec(sel.name));
}
function aeroButtons(ed) {
  ed.append(h("h4", {}, "Aerodrome " + selAero),
    h("div", { class: "row" },
      h("button", { onclick: () => setMode({ kind: "newpad", aero: selAero, text: `click to place a helipad at ${selAero}` }) }, "New helipad"),
      h("button", { onclick: () => setMode({ kind: "newrwy", aero: selAero, text: "click the start (threshold) of the strip" }) }, "New runway")));
}
function procEditor(ed, pid) {
  const l = rec(pid), fx = fixes(pid), cl = centreline(pid);
  const kind = l ? l.type : (pid[3] === "A" ? "arr" : "dep");
  ed.append(h("h4", {}, `${kind === "arr" ? "Arrival" : "Departure"} ${pid}`));
  if (!l) ed.append(h("div", { class: "row lvl-warn" }, "No header in landing.db: never flown. ",
    h("button", { class: "small", onclick: () => mut(() => M.landing.push({ name: pid, type: kind, fac: Object.values(FAC).find((f) => f.aero === pid.slice(0, 3))?.name || "", ga: null })) }, "Create header")));
  else {
    const facs = Object.values(FAC).filter((f) => f.aero === pid.slice(0, 3)).map((f) => f.name).sort();
    ed.append(h("div", { class: "row" }, kind === "arr" ? "lands on" : "from",
      h("select", { onchange: (e) => mut(() => { l.fac = e.target.value; }, true) }, facs.map((n) => h("option", { selected: n === l.fac }, n)))));
    if (kind === "arr") {
      const gas = M.landing.filter((g) => g.type === "goaround-wp" || g.type === "goaround").map((g) => g.name);
      ed.append(h("div", { class: "row" }, "missed approach",
        h("select", { onchange: (e) => mut(() => { l.ga = e.target.value || null; }, true) }, h("option", { value: "" }, "(match by name)"), gas.map((g) => h("option", { selected: g === l.ga }, g)))));
    }
  }
  const tb = h("table", { class: "fix" }, h("tr", {}, h("th", {}, "fix"), h("th", {}, "x"), h("th", {}, "z"), cl ? h("th", { title: "metres out along the extended centreline; type a distance to put the fix ON it" }, "out") : "", h("th", {}, "≥alt"), h("th", {}, "≤alt"), h("th", {}, "≤spd"), kind === "arr" ? h("th", {}, "IAF") : "", h("th", {}, "")));
  for (const p of fx) {
    const on = sel.kind === "fix" && (sel.name === p.name || sel.name.startsWith(p.name + "C"));
    const t = p.tags;
    const set = (k) => (v) => mut(() => { if (v == null) delete t[k]; else t[k] = v; }, true);
    tb.append(h("tr", { class: on ? "sel" : "" },
      h("td", { onclick: () => { select({ kind: "fix", name: p.name, proc: pid }); center(p.x, p.z); } }, p.name.slice(5) + (circ(p.name).length ? " ⟲" : "")),
      h("td", {}, num(p.x, (v) => mut(() => { p.x = v; }, true))), h("td", {}, num(p.z, (v) => mut(() => { p.z = v; }, true))),
      cl ? h("td", {}, outCell(cl, p)) : "",
      h("td", {}, num(t.lo, set("lo"))), h("td", {}, num(t.hi, set("hi"))), h("td", {}, num(t.spd, set("spd"))),
      kind === "arr" ? h("td", {}, h("input", { type: "checkbox", checked: !!t.iaf, onchange: (e) => mut(() => { M.points.forEach((q) => { if (procOf(q.name)?.id === pid) delete q.tags.iaf; }); if (e.target.checked) t.iaf = true; }, true) })) : "",
      h("td", {}, h("button", { class: "small danger", title: "delete fix", onclick: () => mut(() => {
        for (const k of circ(p.name)) M.points.splice(M.points.indexOf(k), 1);
        M.points.splice(M.points.indexOf(p), 1); renumber(pid, fixes(pid)); }) }, "×"))));
  }
  ed.append(tb);
  const selFix = sel.kind === "fix" ? (procOf(sel.name)?.c != null ? sel.name.slice(0, 7) : sel.name) : null;
  ed.append(h("div", { class: "row" },
    h("button", { onclick: () => setMode({ kind: "addfix", pid, after: null, text: `click to append fixes to ${pid}` }) }, "Append fixes"),
    selFix ? h("button", { onclick: () => setMode({ kind: "addfix", pid, after: selFix, text: `click to insert after ${selFix}` }) }, "Insert after " + selFix.slice(5)) : ""));
  if (cl) {
    const i = selFix ? fx.findIndex((p) => p.name === selFix) : -1;
    // "to the field": an arrival's fixes from this one to the threshold, a departure's from the strip to this one
    const run = i < 0 ? [] : cl.arr ? fx.slice(i) : fx.slice(0, i + 1);
    const put = (ps) => mut(() => { for (const p of ps) [p.x, p.z] = snapCL(cl, p.x, p.z); }, true);
    ed.append(h("h4", {}, `Line up with ${cl.f.name}`),
      h("div", { class: "row" },
        h("label", { class: "tog", title: "drag and click-placed fixes slide along the centreline; hold Shift for one drag/click instead" },
          h("input", { type: "checkbox", checked: lineup, onchange: (e) => { lineup = e.target.checked; draw(); } }), " snap to centreline (or hold Shift)")),
      h("div", { class: "row" },
        selFix ? h("button", { onclick: () => put(fx.slice(i, i + 1)) }, "Line up " + selFix.slice(5)) : "",
        run.length > 1 ? h("button", { onclick: () => put(run) }, cl.arr ? `Line up ${selFix.slice(5)}…threshold` : `Line up strip…${selFix.slice(5)}`) : "",
        h("button", { onclick: () => put(fx) }, "Line up all")),
      h("div", { class: "muted" }, cl.f.type === "rwy" ? `extended centreline ${Math.round(cl.f.dir)}°` + (cl.arr ? ` inbound, back from the ${cl.f.name} threshold` : ` outbound, from the far end of ${cl.f.name}`)
        : `along pad ${cl.f.name}'s heading`));
  }
  if (selFix) {
    const loop = circ(selFix);
    ed.append(h("h4", {}, `Circling at ${selFix}`),
      h("div", { class: "muted" }, loop.length ? loop.map((q) => q.name.slice(7)).join(" → ") + " → back" : "none -- a loop the FMS flies as many laps as the altitude change needs"),
      h("div", { class: "row" },
        h("button", { onclick: () => setMode({ kind: "addcirc", owner: selFix, text: `click to add circling points to ${selFix}` }) }, loop.length ? "Add points" : "Draw loop"),
        loop.length ? h("button", { class: "danger", onclick: () => mut(() => { for (const k of circ(selFix)) M.points.splice(M.points.indexOf(k), 1); }, true) }, "Remove loop") : ""));
  }
  ed.append(h("h4", {}, "Tools"), h("div", { class: "row" },
    h("button", { onclick: () => makeReverse(pid) }, `Reverse → new ${kind === "arr" ? "departure" : "arrival"}`),
    h("button", { class: "danger", onclick: () => { if (confirm(`Delete ${pid} and all its points?`)) mut(() => {
      M.points = M.points.filter((p) => procOf(p.name)?.id !== pid); M.landing = M.landing.filter((x) => x.name !== pid); sel = null; }); } }, "Delete procedure")));
  if (suggestion) suggestBox(ed);
}
// A fix's distance out along the centreline; red-italic when it is off the line. Typing a value
// puts it ON the line at that distance.
function outCell(cl, p) {
  const { along, off } = alongCL(cl, p.x, p.z), offL = Math.abs(off) > 1.5;
  const e = num(Math.round(along), (v) => v != null && mut(() => { [p.x, p.z] = onCL(cl, v); }, true));
  if (offL) { e.classList.add("offcl"); e.title = `${Math.round(Math.abs(off))} m off the centreline; enter a distance to put it on`; }
  else e.title = "on the centreline";
  return e;
}
async function makeReverse(pid) {
  const l = rec(pid); if (!l) return toast("needs a header first", "err");
  // an arrival onto TMU36 reversed is a departure from TMU36's OTHER direction? No: from the
  // strip end the aircraft leaves BY. The reverse of "arrive and land on 36" is "take off on 18"
  // flown back out along the same path -- so the facility is the other end of the strip.
  const f = FAC[l.fac], fac = f && f.type === "rwy" ? f.other : l.fac;
  await suggest(fac, l.type === "arr" ? "dep" : "arr", "straight", pid);
}
function facEditor(ed, f) {
  if (!f) return;
  const r = f.rec;
  ed.append(h("h4", {}, f.type === "rwy" ? `Runway ${r.name} / ${otherEnd(r.name)}` : `Helipad ${f.name}`));
  if (f.type === "rwy") {
    ed.append(h("div", { class: "muted" }, `${Math.round(f.len)} m, ${r.name} lands ${Math.round(FAC[r.name].dir)}°. Drag the ends on the chart.`),
      h("div", { class: "row" }, "start", num(r.x1, (v) => mut(() => { r.x1 = v; fixRunwayName(r.name); }, true)), num(r.z1, (v) => mut(() => { r.z1 = v; fixRunwayName(r.name); }, true))),
      h("div", { class: "row" }, "end", num(r.x2, (v) => mut(() => { r.x2 = v; fixRunwayName(r.name); }, true)), num(r.z2, (v) => mut(() => { r.z2 = v; fixRunwayName(r.name); }, true))),
      h("div", { class: "row" }, "surface Y", num(r.alt, (v) => mut(() => { r.alt = v; }, true)), "width",
        h("select", { onchange: (e) => mut(() => { r.width = e.target.value; }, true) }, ["narrow", "wide"].map((w) => h("option", { selected: w === r.width }, w)))));
  } else {
    ed.append(h("div", { class: "row" }, "x", num(r.x, (v) => mut(() => { r.x = v; }, true)), "z", num(r.z, (v) => mut(() => { r.z = v; }, true))),
      h("div", { class: "row" }, "surface Y", num(r.alt, (v) => mut(() => { r.alt = v; }, true)), "dir",
        h("input", { value: r.dir, size: 6, onchange: (e) => mut(() => { r.dir = e.target.value.toLowerCase(); }, true) })));
  }
  ed.append(h("h4", {}, `Procedures for ${f.name}`), h("div", {}, M.landing.filter((l) => l.fac === f.name).map((l) =>
    h("div", { class: "item", onclick: () => select({ kind: "proc", name: l.name }) }, `${l.name}  ${l.type}  (${fixes(l.name).length} fixes)`))));
  ed.append(h("div", { class: "row" },
    h("button", { onclick: () => { const id = nextProcId(f.aero, "A"); mut(() => { M.landing.push({ name: id, type: "arr", fac: f.name, ga: null }); sel = { kind: "proc", name: id }; }, true); setMode({ kind: "addfix", pid: id, after: null, text: `click to place ${id}'s fixes, in order` }); } }, "New arrival"),
    h("button", { onclick: () => { const id = nextProcId(f.aero, "D"); mut(() => { M.landing.push({ name: id, type: "dep", fac: f.name, ga: null }); sel = { kind: "proc", name: id }; }, true); setMode({ kind: "addfix", pid: id, after: null, text: `click to place ${id}'s fixes, in order` }); } }, "New departure")));
  ed.append(h("h4", {}, "Suggest"), h("div", { class: "row" },
    ...["straight", "left", "right"].map((v) => h("button", { onclick: () => suggest(f.name, "arr", v) }, `arrival ${v === "straight" ? "straight-in" : v + " base"}`)),
    ...["straight", "left", "right"].map((v) => h("button", { onclick: () => suggest(f.name, "dep", v) }, `departure ${v}`))));
  if (suggestion) suggestBox(ed);
  ed.append(h("div", { class: "row" }, h("button", { class: "danger", onclick: () => {
    const used = M.landing.filter((l) => l.fac === f.name || l.fac === f.other);
    if (used.length) return toast("used by " + used.map((l) => l.name).join(", "), "err");
    if (confirm(`Delete ${r.name}?`)) mut(() => { M.landing = M.landing.filter((l) => l !== r); sel = null; }); } }, f.type === "rwy" ? "Delete strip" : "Delete pad")));
  aeroButtons(ed);
}
function pointEditor(ed, p) {
  if (!p) return;
  const used = M.courses.filter((c) => c.seq.includes(p.name)).map((c) => c.name);
  ed.append(h("h4", {}, p.name), h("div", { class: "row" }, "x", num(p.x, (v) => mut(() => { p.x = v; }, true)), "z", num(p.z, (v) => mut(() => { p.z = v; }, true))),
    h("div", { class: "muted" }, used.length ? "on courses: " + used.join(", ") : "on no course"),
    $("editEnroute").checked ? h("div", { class: "row" }, h("button", { class: "danger", onclick: () => {
      if (used.length) return toast("still used by " + used.join(", "), "err");
      mut(() => { M.points.splice(M.points.indexOf(p), 1); sel = null; }); } }, "Delete point")) : h("div", { class: "muted" }, "tick 'edit en-route' to move or delete"));
}
function courseEditor(ed, c) {
  if (!c) return;
  const ta = h("textarea", { rows: 4, style: "width:100%" }); ta.value = c.seq.join(",");
  ed.append(h("h4", {}, "Course " + c.name),
    h("div", { class: "row" }, "name", h("input", { value: c.name, onchange: (e) => { const n = e.target.value.toUpperCase(); if (!/^[A-Z0-9-]+$/.test(n)) return toast("A-Z 0-9 -", "err"); mut(() => { renameEverywhere(c.name, n); c.name = n; sel = { kind: "course", name: n }; }, true); } })),
    ta, h("div", { class: "row" },
      h("button", { onclick: () => mut(() => { c.seq = ta.value.toUpperCase().split(",").map((s) => s.trim()).filter(Boolean); }, true) }, "Apply"),
      h("button", { class: "danger", onclick: () => confirm(`Delete course ${c.name}?`) && mut(() => { M.courses = M.courses.filter((x) => x !== c); sel = null; }) }, "Delete")),
    h("div", { class: "muted" }, "Tokens: points, other courses, arrival/departure ids, facilities."));
}
function gaEditor(ed, g) {
  if (!g) return;
  const ta = h("textarea", { rows: 3, style: "width:100%" }); ta.value = g.seq ? g.seq.join(",") : "";
  ed.append(h("h4", {}, "Go-around circuit " + g.name), h("div", { class: "row" }, "minimum", num(g.alt, (v) => mut(() => { g.alt = v; }, true))),
    ta, h("div", { class: "row" }, h("button", { onclick: () => mut(() => { g.seq = ta.value.toUpperCase().split(",").map((s) => s.trim()).filter(Boolean); }, true) }, "Apply")),
    h("div", { class: "muted" }, "Starts AND ends at the runway end it serves."));
}

// ------------------------------------------------------------------------------ suggestions
async function suggest(fac, kind, variant, from) {
  const r = await (await fetch("/api/suggest", { method: "POST", body: JSON.stringify({ model: M, fac, kind, variant, from }) })).json();
  if (r.error) return toast(r.error, "err");
  suggestion = r;
  fitTo([...r.points, FAC[fac]].filter(Boolean));
  renderEditor();
}
function suggestBox(ed) {
  const s = suggestion;
  ed.append(h("div", { class: "suggest" }, h("b", {}, `Suggested ${s.id}: `), s.note,
    h("div", {}, s.report.filter((r) => r.level !== "info" || $("showInfo").checked).map((r) => h("div", { class: "lvl-" + r.level }, `${r.level}: ${r.msg}`))),
    h("div", { class: "row" },
      h("button", { class: "primary", onclick: () => { const S = suggestion; suggestion = null;
        mut(() => { M.landing.push(S.header); M.points.push(...S.points); sel = { kind: "proc", name: S.id }; }, true); toast(`${S.id} accepted -- not saved yet`, "ok"); } }, "Accept"),
      h("button", { onclick: () => { suggestion = null; renderEditor(); draw(); } }, "Reject"))));
}

// ------------------------------------------------------------------------------- validation
let vTimer = null;
function scheduleValidate() { clearTimeout(vTimer); vTimer = setTimeout(validate, 1200); }
async function validate() {
  const r = await (await fetch("/api/validate", { method: "POST", body: JSON.stringify({ model: M }) })).json();
  report = r.report || []; renderReport(); draw();
}
function visibleReport() {
  const info = $("showInfo").checked, only = $("onlySel").checked;
  const key = sel ? (sel.proc || sel.name) : selAero;
  return report.filter((r) => (info || r.level !== "info") && (!only || !key || r.where.startsWith(key) || (sel && sel.kind === "fac" && rec(r.where)?.fac === sel.name)));
}
function renderReport() {
  const el = $("report"); el.innerHTML = "";
  const v = visibleReport();
  const n = (l) => report.filter((r) => r.level === l).length;
  $("repCount").textContent = `${n("error")} errors, ${n("warn")} warnings`;
  for (const r of v) el.append(h("div", { class: "rep", onclick: () => { if (r.at) center(r.at[0], r.at[1], Math.max(view.s, 0.5)); if (rec(r.where)) select({ kind: rec(r.where).type === "goaround-wp" ? "ga" : (FAC[r.where] ? "fac" : "proc"), name: r.where }); } },
    h("b", { class: "lvl-" + r.level }, r.level.toUpperCase()), " ", h("b", {}, r.where), " ", r.msg));
}

// ------------------------------------------------------------------------------- load / save
async function load() {
  M = await (await fetch("/api/db")).json();
  derive(); undo = []; setDirty(false);
  $("datadir").textContent = M.data_dir;
  for (const p of M.problems || []) toast(p, "err");
  refresh(); validate();
}
$("saveBtn").onclick = async () => {
  const body = { model: M, stamp: M.stamp };
  let r = await fetch("/api/save", { method: "POST", body: JSON.stringify(body) });
  let j = await r.json();
  if (r.status === 422) {
    report = j.report.concat(report.filter((x) => x.level !== "error")); renderReport();
    return toast(j.error, "err");
  }
  if (!r.ok) return toast(j.error || "save failed", "err");
  M.stamp = j.stamp; setDirty(false); toast("saved -- #24 sends it on its next broadcast. Backup: " + j.backup, "ok");
};
$("validateBtn").onclick = validate;
$("undoBtn").onclick = doUndo;
$("aeroSel").onchange = (e) => { selAero = e.target.value || null; sel = null; const p = PT[selAero]; if (p) center(p.x, p.z, 0.4); refresh(); };
$("courseFilter").oninput = renderCourses;
$("showInfo").onchange = () => { renderReport(); draw(); };
$("onlySel").onchange = () => { renderReport(); draw(); };
$("editEnroute").onchange = renderEditor;
$("newCourse").onclick = () => { const n = (prompt("Course name (A-Z 0-9 -), e.g. TMU-WAX") || "").toUpperCase(); if (!/^[A-Z0-9-]+$/.test(n)) return;
  mut(() => { M.courses.push({ name: n, seq: [], gap: true }); sel = { kind: "course", name: n }; }, true); };
$("findBox").onkeydown = (e) => {
  if (e.key !== "Enter") return;
  const n = e.target.value.toUpperCase().trim(), p = posOf(n);
  if (p) { center(p.x, p.z, Math.max(view.s, 0.3)); select(PT[n] ? (procOf(n) ? { kind: "fix", name: n, proc: procOf(n).id } : { kind: "point", name: n }) : { kind: "fac", name: n }); }
  else if (rec(n)) { const f = fixes(n)[0] || FAC[rec(n).fac]; if (f) center(f.x, f.z); select({ kind: rec(n).type === "goaround-wp" ? "ga" : "proc", name: n }); }
  else if (M.courses.some((c) => c.name === n)) select({ kind: "course", name: n });
  else toast("nothing called " + n, "err");
};
window.addEventListener("beforeunload", (e) => { if (dirty) { e.preventDefault(); e.returnValue = ""; } });
window.addEventListener("resize", resize);
resize(); load();
