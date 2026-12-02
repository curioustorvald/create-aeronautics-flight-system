package aer.terrain;

import java.awt.image.BufferedImage;
import java.nio.file.*;
import java.util.*;
import java.util.concurrent.*;
import java.util.concurrent.atomic.*;

/**
 * relief -- the Stevensen Chart's map texture, straight from the world's heightmaps.
 *
 * One 512x512 PNG per region, one pixel per block column, and it is DATA, not a picture: the
 * chart styles it (hypsometric tint, hillshade, water) in the webapp, so the look can change
 * without re-reading 26 GB of region files. Per pixel, lossless:
 *
 *   R      low 8 bits of H              -- H = the ground's top face (OCEAN_FLOOR: highest
 *   G bit0-2 bits 8-10 of H                 solid block, +1) as world Y + 64, 0..2047
 *   G bit3 WATER   (MOTION_BLOCKING_NO_LEAVES above OCEAN_FLOOR: a fluid lies on the ground)
 *   G bit4 CANOPY  (MOTION_BLOCKING above MOTION_BLOCKING_NO_LEAVES: leaves over it)
 *   G bit5 NODATA  (chunk absent, unfinished or torn)
 *   B      fluid depth in blocks (NO_LEAVES - OCEAN_FLOOR), capped at 255
 *
 * HEIGHTS FOR SAFETY STILL COME FROM THE TERRAIN DATABASE (.agt), not from this. The
 * heightmaps know nothing of floating islands (an island over a column hides the ground under
 * it from MOTION_BLOCKING but not from OCEAN_FLOOR's "highest solid" -- it IS the highest
 * solid), so the chart overlays the database's obstacle chunks for those. This is a texture.
 *
 * Only the regions the terrain database covers, unless --all; a region is redone when its .mca
 * is newer than its PNG (or with --force). Reads world/region only, writes only its own
 * directory, atomically (tmp + move) -- safe against a live server, like `update`.
 */
final class Relief {
    static final int WATER = 8, CANOPY = 16, NODATA = 32;

    static void run(Path out, boolean all, int threads) throws Exception {
        Files.createDirectories(out);
        List<Object[]> jobs = new ArrayList<>();
        try (DirectoryStream<Path> ds = Files.newDirectoryStream(Main.regionDir, "r.*.*.mca")) {
            for (Path p : ds) {
                String[] f = p.getFileName().toString().split("\\.");
                int rx = Integer.parseInt(f[1]), rz = Integer.parseInt(f[2]);
                if (!all && !Files.exists(Main.outDir.resolve(Tile.name(rx, rz)))) continue;
                if (!Main.near.isEmpty()) {          // --near X,Z [--radius M]: only around there
                    double cxw = rx * 512 + 256, czw = rz * 512 + 256, best = Double.MAX_VALUE;
                    for (double[] q : Main.near) best = Math.min(best, Math.hypot(q[0] - cxw, q[1] - czw));
                    if (best > Main.radius + 362) continue;
                }
                Path png = out.resolve(rx + "_" + rz + ".png");
                if (!Main.force && Files.exists(png)
                        && Files.getLastModifiedTime(png).compareTo(Files.getLastModifiedTime(p)) >= 0)
                    continue;
                jobs.add(new Object[]{rx, rz, p, png});
            }
        }
        System.out.printf("relief: %d region(s) to do -> %s (%d threads)%n", jobs.size(), out, threads);
        ExecutorService pool = Executors.newFixedThreadPool(Math.max(1, threads));
        AtomicInteger done = new AtomicInteger(), failed = new AtomicInteger();
        for (Object[] j : jobs) {
            pool.submit(() -> {
                try {
                    one((Integer) j[0], (Integer) j[1], (Path) j[2], (Path) j[3]);
                    int d = done.incrementAndGet();
                    if (!Main.quiet && d % 50 == 0) System.out.printf("  %d/%d%n", d, jobs.size());
                } catch (Exception e) {
                    failed.incrementAndGet();
                    System.err.println("  " + j[2] + ": " + e);
                }
            });
        }
        pool.shutdown();
        pool.awaitTermination(7, TimeUnit.DAYS);
        System.out.printf("relief: %d written, %d failed%n", done.get(), failed.get());
    }

    static void one(int rx, int rz, Path mca, Path png) throws Exception {
        BufferedImage img = new BufferedImage(512, 512, BufferedImage.TYPE_INT_RGB);
        int[] row = new int[512 * 512];
        Arrays.fill(row, NODATA << 8);
        Region reg = new Region(rx, rz, mca);
        Nbt nbt = new Nbt();
        ChunkAnalyzer an = new ChunkAnalyzer();
        try {
            for (int cz = 0; cz < 32; cz++) {
                for (int cx = 0; cx < 32; cx++) {
                    int len = reg.read(cx, cz);
                    if (len <= 0 || !an.heightmaps(nbt, reg.buffer(), len)) continue;
                    for (int z = 0; z < 16; z++) {
                        for (int x = 0; x < 16; x++) {
                            int of = an.of(x, z), nl = an.nl(x, z), mb = an.mb(x, z);
                            // ground's top face, as world Y + 64 (0..2047, 11 bits)
                            int h = Math.max(0, Math.min(2047, an.minY + of + 64));
                            int g = (h >> 8) & 7;
                            if (nl > of) g |= WATER;
                            if (mb > nl) g |= CANOPY;
                            int depth = Math.min(255, Math.max(0, nl - of));
                            row[((cz << 4) + z) * 512 + (cx << 4) + x] = ((h & 255) << 16) | (g << 8) | depth;
                        }
                    }
                }
            }
        } finally {
            reg.close();
        }
        img.setRGB(0, 0, 512, 512, row, 0, 512);
        Path tmp = png.resolveSibling(png.getFileName() + ".tmp");
        javax.imageio.ImageIO.write(img, "png", tmp.toFile());
        Files.move(tmp, png, StandardCopyOption.REPLACE_EXISTING, StandardCopyOption.ATOMIC_MOVE);
    }
}
