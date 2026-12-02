"""Terrain for the Stevensen Chart.

TWO sources, and they are not interchangeable:

* HEIGHTS FOR SAFETY come from the autopilot's own terrain database -- disk #1's .agt tiles,
  the ones #68 serves to the GPWS and the FMS's terrain avoidance (TERRAIN.md). One record
  per 16x16 chunk, every height the TOP of an 8 m level, so it errs high: the same answer the
  aircraft gets. Validation uses max(terrain top, obstacle top) -- floating islands included.
* THE MAP TEXTURE comes from the relief tiles (`terrainbuild.jar relief`): one 512x512 data PNG
  per region straight from the world's heightmaps, styled here (Jeppesen-ish hypsometric tint,
  hillshade, pale water, hatched floating islands from the .agt).
"""
import io
import math
import os
import struct
import threading
import time

import numpy as np
from PIL import Image

MIN_Y, CELL, NONE = -64, 8, 0xFF
F_NODATA = 0x80
TILE = 256


class AGT:
    """The autopilot's terrain database, read-only, cached per region. terrain-update.sh rewrites
    tiles every few minutes while this runs, so a cached region is re-stat'ed (at most every
    RECHECK s) and reloaded when its file changed."""
    RECHECK = 5.0

    def __init__(self, d):
        self.dir = d
        self.cache = {}           # (rx, rz) -> (checked_at, mtime, rec)
        self.lock = threading.Lock()

    def mtime(self, rx, rz):
        try:
            return os.path.getmtime(os.path.join(self.dir, f"{rx}_{rz}.agt"))
        except OSError:
            return None

    def region(self, rx, rz):
        k, now = (rx, rz), time.monotonic()
        with self.lock:
            c = self.cache.get(k)
        if c and now - c[0] < self.RECHECK:
            return c[2]
        mt = self.mtime(rx, rz)
        if c and mt == c[1]:
            with self.lock:
                self.cache[k] = (now, mt, c[2])
            return c[2]
        rec = None
        if mt is not None:
            b = open(os.path.join(self.dir, f"{rx}_{rz}.agt"), "rb").read()
            if len(b) == 4128 and b[:4] == b"AGT1":
                rec = np.frombuffer(b, dtype=np.uint8, offset=32).reshape(32, 32, 4)  # [lz][lx][field]
        with self.lock:
            self.cache[k] = (now, mt, rec)
        return rec

    def chunk(self, cx, cz):
        """(top Y of ground-or-obstacle, obstacle?, nodata?) for chunk cx,cz."""
        r = self.region(cx >> 5, cz >> 5)
        if r is None:
            return None, False, True
        terr, otop, _, flag = (int(v) for v in r[cz & 31, cx & 31])
        if flag & F_NODATA:
            return None, False, True
        top = MIN_Y + CELL * terr + 7 if terr != NONE else None
        if otop != NONE:
            ot = MIN_Y + CELL * otop + 7
            top = ot if top is None else max(top, ot)
        return top, otop != NONE, False

    def corridor_max(self, x1, z1, x2, z2, half_w=48.0):
        """Highest charted top along a leg, within half_w either side. Returns
        (maxY or None, (x, z) where, uncharted chunk count)."""
        dx, dz = x2 - x1, z2 - z1
        ln = math.hypot(dx, dz)
        n = max(1, int(ln / 8))
        ux, uz = (dx / ln, dz / ln) if ln > 1e-6 else (0.0, 0.0)
        px, pz = -uz, ux
        seen, best, where, nodata = set(), None, None, 0
        for i in range(n + 1):
            t = i / n
            cx0, cz0 = x1 + dx * t, z1 + dz * t
            for o in (-half_w, -half_w / 2, 0.0, half_w / 2, half_w):
                x, z = cx0 + px * o, cz0 + pz * o
                c = (int(math.floor(x / 16)), int(math.floor(z / 16)))
                if c in seen:
                    continue
                seen.add(c)
                top, _, nd = self.chunk(*c)
                if nd:
                    nodata += 1
                elif top is not None and (best is None or top > best):
                    best, where = top, (c[0] * 16 + 8, c[1] * 16 + 8)
        return best, where, nodata

    def max_in(self, x, z, r):
        best = None
        for cx in range(int(math.floor((x - r) / 16)), int(math.floor((x + r) / 16)) + 1):
            for cz in range(int(math.floor((z - r) / 16)), int(math.floor((z + r) / 16)) + 1):
                top, _, nd = self.chunk(cx, cz)
                if top is not None and (best is None or top > best):
                    best = top
        return best


# ------------------------------------------------------------------------------ chart style
# Ground colour by height ABOVE SEA LEVEL (Y 63), in bands, Jeppesen-like: near-white lowland
# through pale tans to brown. Water pale blue, darker with depth.
BANDS = [(-999, (246, 244, 236)), (8, (241, 236, 220)), (24, (235, 226, 201)), (48, (228, 214, 180)),
         (80, (219, 199, 156)), (120, (207, 181, 132)), (170, (192, 160, 108)), (230, (174, 138, 88)),
         (300, (152, 116, 72)), (400, (128, 96, 60))]
BAND_EDGES = np.array([b[0] for b in BANDS[1:]], dtype=np.int32)
BAND_RGB = np.array([b[1] for b in BANDS], dtype=np.float32)
WATER_SHALLOW, WATER_DEEP = np.array([214, 234, 245], np.float32), np.array([176, 210, 232], np.float32)
NODATA_RGB = np.array([226, 226, 226], np.float32)
SEA = 63


class Relief:
    """Relief data tiles -> styled chart tiles (and a coarse overview for small scales)."""

    def __init__(self, relief_dir, agt, cache_dir):
        self.dir, self.agt, self.cache_dir = relief_dir, agt, cache_dir
        os.makedirs(cache_dir, exist_ok=True)
        self.regions = {}
        self.lock = threading.Lock()

    def region(self, rx, rz):
        """(height Y int16 [512,512] or None, flags uint8) from the relief PNG."""
        k = (rx, rz)
        with self.lock:
            if k in self.regions:
                return self.regions[k]
        p = os.path.join(self.dir, f"{rx}_{rz}.png")
        val = None
        if os.path.exists(p):
            a = np.asarray(Image.open(p).convert("RGB"), dtype=np.int32)
            h = (a[..., 0] | ((a[..., 1] & 7) << 8)) - 64
            val = (h.astype(np.int16), a[..., 1].astype(np.uint8), a[..., 2].astype(np.uint8))
        with self.lock:
            if len(self.regions) > 600:
                self.regions.clear()
            self.regions[k] = val
        return val

    def sample(self, x0, z0, step, n):
        """n x n grid of (height, flags, depth) starting at world x0,z0, every `step` blocks."""
        H = np.full((n, n), -999, np.int16)
        F = np.full((n, n), 32, np.uint8)
        D = np.zeros((n, n), np.uint8)
        xs = x0 + np.arange(n) * step
        zs = z0 + np.arange(n) * step
        rxs, rzs = xs // 512, zs // 512
        for rx in np.unique(rxs):
            ci = np.nonzero(rxs == rx)[0]
            for rz in np.unique(rzs):
                ri = np.nonzero(rzs == rz)[0]
                r = self.region(int(rx), int(rz))
                if r is None:
                    continue
                lx, lz = xs[ci] - rx * 512, zs[ri] - rz * 512
                H[np.ix_(ri, ci)] = r[0][np.ix_(lz, lx)]
                F[np.ix_(ri, ci)] = r[1][np.ix_(lz, lx)]
                D[np.ix_(ri, ci)] = r[2][np.ix_(lz, lx)]
        return H, F, D

    def tile(self, z, tx, tz):
        """PNG bytes for chart tile (z, tx, tz). z >= 0: 2**z blocks per pixel."""
        p = os.path.join(self.cache_dir, f"{z}_{tx}_{tz}.png")
        step = 1 << z
        x0, z0 = tx * TILE * step, tz * TILE * step
        if os.path.exists(p):
            # stale if any relief region under it was rebuilt since (terrain-update.sh runs
            # `relief` after each pass), or its .agt was (the hatching comes from that) -- a
            # stat or two per region, cheap next to a re-render
            t = os.path.getmtime(p)
            span = TILE * step
            fresh = True
            for rx in range(x0 // 512, (x0 + span - 1) // 512 + 1):
                for rz in range(z0 // 512, (z0 + span - 1) // 512 + 1):
                    q = os.path.join(self.dir, f"{rx}_{rz}.png")
                    a = self.agt.mtime(rx, rz)
                    if (os.path.exists(q) and os.path.getmtime(q) > t) or (a is not None and a > t):
                        fresh = False
                        with self.lock:
                            self.regions.pop((rx, rz), None)
            if fresh:
                return open(p, "rb").read()
        # one extra row/column for the hillshade gradient
        H, F, D = self.sample(x0, z0, step, TILE + 1)
        img = self.style(H, F, D, step)
        # floating islands / obstacles from the autopilot's database, hatched by chunk
        img = self.hatch(img, x0, z0, step)
        bio = io.BytesIO()
        Image.fromarray(img).save(bio, "PNG", optimize=False)
        b = bio.getvalue()
        with open(p + ".tmp", "wb") as fh:
            fh.write(b)
        os.replace(p + ".tmp", p)
        return b

    def style(self, H, F, D, step):
        Hs = H.astype(np.float32)
        nod = (F & 32) != 0
        water = (F & 8) != 0
        asl = H.astype(np.int32) - SEA
        band = np.searchsorted(BAND_EDGES, asl, side="right")
        rgb = BAND_RGB[band]
        # hillshade, light from the north-west, gentle (a chart, not a photograph)
        gx = (Hs[:-1, 1:] - Hs[:-1, :-1]) / step
        gz = (Hs[1:, :-1] - Hs[:-1, :-1]) / step
        shade = np.clip(1.0 + (-gx * 0.7 - gz * 0.7) * 0.18, 0.78, 1.12)
        rgb = rgb[:-1, :-1] * shade[..., None]
        # band edges as thin contour lines
        b2 = band[:-1, :-1]
        edge = (b2 != band[:-1, 1:]) | (b2 != band[1:, :-1])
        if step < 8:              # at small scales point-sampled contours are only noise
            rgb[edge] = rgb[edge] * 0.72
        w = water[:-1, :-1]
        deep = np.clip(D[:-1, :-1].astype(np.float32) / 12.0, 0, 1)[..., None]
        rgb[w] = (WATER_SHALLOW * (1 - deep) + WATER_DEEP * deep)[w]
        coast = w & ~(water[:-1, 1:] & water[1:, :-1])
        rgb[coast] = (110, 150, 180)
        rgb[nod[:-1, :-1]] = NODATA_RGB
        return np.clip(rgb, 0, 255).astype(np.uint8)

    def hatch(self, img, x0, z0, step):
        span = TILE * step
        if span > 8192:
            return img
        out = img.copy()
        yy, xx = np.mgrid[0:TILE, 0:TILE]
        diag = ((xx * step + yy * step + x0 + z0) // max(4, step)) % 6 == 0
        for cx in range(x0 // 16, (x0 + span) // 16 + 1):
            for cz in range(z0 // 16, (z0 + span) // 16 + 1):
                top, obst, _ = self.agt.chunk(cx, cz)
                if not obst:
                    continue
                px0, pz0 = (cx * 16 - x0) // step, (cz * 16 - z0) // step
                px1, pz1 = max(px0 + 1, (cx * 16 + 16 - x0) // step), max(pz0 + 1, (cz * 16 + 16 - z0) // step)
                sl = (slice(max(0, pz0), min(TILE, pz1)), slice(max(0, px0), min(TILE, px1)))
                m = diag[sl]
                out[sl][m] = (176, 64, 40)
        return out

    def height_at(self, x, z):
        r = self.region(x // 512, z // 512)
        if r is None:
            return None
        return int(r[0][z % 512, x % 512])
