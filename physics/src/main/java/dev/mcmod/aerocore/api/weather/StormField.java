package dev.mcmod.aerocore.api.weather;

import dev.mcmod.aerocore.api.Vec3d;

import java.util.ArrayList;
import java.util.List;
import java.util.SplittableRandom;

/**
 * 0.45 M2: Evaluates an active collection of moving {@link StormCell}s at any position and time, provides aviation
 * weather-radar reflectivity sweeps (Nexrad dBZ), and generates natural drifting cells deterministically.
 */
public final class StormField {
    /** Hard clamp on total storm-added horizontal wind speed (m/s) so overlapping supercells stay flyable/finite. */
    public static final double MAX_STORM_WIND_MPS = 42.0;
    public static final double DEFAULT_CLEAR_VISIBILITY_M = 20_000.0;

    private final List<StormCell> cells;

    public StormField(List<StormCell> cells) {
        this.cells = List.copyOf(cells);
    }

    public static final StormField EMPTY = new StormField(List.of());

    public List<StormCell> cells() { return cells; }
    public boolean isEmpty() { return cells.isEmpty(); }

    /** Combines all active storm cells at world position {@code (x, y, z)} and time {@code t} (s). */
    public StormCell.Sample sample(double x, double y, double z, double t, double baseVisibilityM) {
        if (cells.isEmpty()) {
            return new StormCell.Sample(Vec3d.ZERO, 0, 0, 0f, baseVisibilityM, 0, 0, 0, 0, 0, 0);
        }
        double wx = 0, wz = 0, wy = 0, rain = 0, zSum = 0, turbSq = 0, swell = 0, pDrop = 0, light = 0, shear = 0, maxInt = 0;
        double baseExt = 1.0 / Math.max(15.0, baseVisibilityM);
        double clearExt = 1.0 / DEFAULT_CLEAR_VISIBILITY_M;
        double extraExt = 0.0;

        for (StormCell cell : cells) {
            StormCell.Sample s = cell.sample(x, y, z, t, DEFAULT_CLEAR_VISIBILITY_M);
            if (s.intensity() <= 1e-4 && s.visibilityM() >= DEFAULT_CLEAR_VISIBILITY_M - 1.0) { continue; }
            wx += s.windDeltaMps().x();
            wz += s.windDeltaMps().z();
            wy += s.verticalDeltaMps();
            rain += s.rainMmH();
            if (s.rainMmH() > 0.05) { zSum += 200.0 * Math.pow(s.rainMmH(), 1.6); }
            turbSq += s.turbulenceSigmaMps() * s.turbulenceSigmaMps();
            swell = Math.max(swell, s.swellHsBonusM());
            pDrop += s.pressureDropPa();
            light += s.lightningPerMin();
            shear = Math.max(shear, s.windShearPerS());
            maxInt = Math.max(maxInt, s.intensity());
            double cellExt = 1.0 / Math.max(15.0, s.visibilityM());
            if (cellExt > clearExt) { extraExt += (cellExt - clearExt); }
        }
        double wMag = Math.hypot(wx, wz);
        if (wMag > MAX_STORM_WIND_MPS) {
            double sc = MAX_STORM_WIND_MPS / wMag;
            wx *= sc;
            wz *= sc;
        }
        wy = Math.clamp(wy, -22.0, 22.0);
        float dbz = zSum > 1.0 ? (float) Math.clamp(10.0 * Math.log10(zSum), 0.0, 70.0) : 0f;
        double vis = 1.0 / Math.max(1e-6, baseExt + extraExt);
        return new StormCell.Sample(new Vec3d(wx, 0, wz), wy, rain, dbz, Math.clamp(vis, 18.0, baseVisibilityM),
                Math.min(14.0, Math.sqrt(turbSq)), Math.min(6.0, swell), Math.min(3200.0, pDrop),
                Math.min(30.0, light), Math.min(0.2, shear), Math.min(1.2, maxInt));
    }

    /** Nearest active cell to {@code (x, z)} within {@code maxRangeM}, or null. */
    public StormCell nearest(double x, double z, double t, double maxRangeM) {
        StormCell best = null;
        double bestD2 = maxRangeM * maxRangeM;
        for (StormCell c : cells) {
            if (!c.isAlive(t)) { continue; }
            double dx = c.centerX(t) - x, dz = c.centerZ(t) - z;
            double d2 = dx * dx + dz * dz;
            if (d2 < bestD2) { bestD2 = d2; best = c; }
        }
        return best;
    }

    /**
     * Evaluates a forward-looking or top-down weather radar grid (row 0 = farthest ahead, row {@code rows-1} = near;
     * col 0 = left/port, col {@code cols-1} = right/starboard) oriented along {@code headingRad} (0 = +X, pi/2 = +Z).
     * Returns dBZ values [0..70] (and negative values {@code -1..-10} encoding dense dry fog when no rain is present).
     */
    public float[] radarGrid(double cx, double cz, double altY, double headingRad, double rangeM,
                             int cols, int rows, boolean forwardOnly, double t) {
        float[] out = new float[cols * rows];
        if (cells.isEmpty() || cols <= 0 || rows <= 0 || rangeM <= 0) { return out; }
        double fx = Math.cos(headingRad), fz = Math.sin(headingRad);
        double rx = -fz, rz = fx;
        for (int r = 0; r < rows; r++) {
            double v = rows == 1 ? 0.5 : (double) r / (rows - 1);
            double fwd = forwardOnly ? (1.0 - v) * rangeM : (1.0 - 2.0 * v) * rangeM;
            for (int c = 0; c < cols; c++) {
                double u = cols == 1 ? 0.5 : (double) c / (cols - 1);
                double right = (2.0 * u - 1.0) * rangeM;
                if (fwd * fwd + right * right > rangeM * rangeM) { continue; }
                double wx = cx + fwd * fx + right * rx;
                double wz = cz + fwd * fz + right * rz;
                StormCell.Sample s = sample(wx, altY, wz, t, DEFAULT_CLEAR_VISIBILITY_M);
                if (s.reflectivityDbz() >= 10f) {
                    out[r * cols + c] = s.reflectivityDbz();
                } else if (s.visibilityM() < 600) {
                    out[r * cols + c] = -(float) Math.clamp((600 - s.visibilityM()) / 60.0, 1.0, 10.0);
                }
            }
        }
        return out;
    }

    /** Standard aviation Nexrad weather radar ARGB colour (negative values draw translucent grey-cyan fog echoes). */
    public static int radarColorArgb(float value) {
        if (value < -0.5f) {
            int alpha = (int) Math.clamp((-value / 10f) * 140f + 40f, 40, 180);
            return (alpha << 24) | 0x9ec8d6;   // low-visibility fog bank echo
        }
        if (value < 15f) { return 0; }
        if (value < 24f) { return 0x881fa83a; }   // light rain (dark green)
        if (value < 32f) { return 0xbb35df4e; }   // moderate rain (bright green)
        if (value < 41f) { return 0xddf2d422; }   // heavy rain (yellow)
        if (value < 48f) { return 0xeeff7b1a; }   // intense rain (orange)
        if (value < 55f) { return 0xffee1e24; }   // severe convective core (red)
        return 0xffd92bff;                         // extreme supercell / hail (magenta)
    }

    /** Filters out expired cells at time {@code t}. */
    public static List<StormCell> prune(List<StormCell> current, double t) {
        List<StormCell> alive = new ArrayList<>(current.size());
        for (StormCell c : current) { if (c.isAlive(t)) { alive.add(c); } }
        return alive;
    }

    /** Spawns one natural moving cell upwind of an anchor point using prevailing wind direction and weather level. */
    public static StormCell spawnNatural(long id, long seed, double anchorX, double anchorZ,
                                         double windDirRad, double windSpeedMps, double rainLevel, double thunderLevel, double nowS) {
        SplittableRandom rng = new SplittableRandom(seed ^ (id * 0x9E3779B97F4A7C15L));
        double roll = rng.nextDouble();
        StormCell.Kind kind;
        if (thunderLevel > 0.35 && roll < 0.45) {
            kind = StormCell.Kind.SUPERCELL;
        } else if (rainLevel > 0.25 && roll < 0.72) {
            kind = roll < 0.18 ? StormCell.Kind.SUPERCELL : StormCell.Kind.SQUALL;
        } else if (roll < 0.38) {
            kind = StormCell.Kind.FOG_BANK;
        } else if (roll < 0.68) {
            kind = StormCell.Kind.SQUALL;
        } else if (roll < 0.90) {
            kind = StormCell.Kind.GALE;
        } else {
            kind = StormCell.Kind.SUPERCELL;
        }
        double dir = windDirRad + (rng.nextDouble() - 0.5) * 0.45;
        double drift = kind == StormCell.Kind.FOG_BANK
                ? 2.0 + rng.nextDouble() * 3.0
                : Math.max(5.5, windSpeedMps * (0.7 + 0.5 * rng.nextDouble()));
        double radius = switch (kind) {
            case SQUALL -> 260 + rng.nextDouble() * 280;
            case SUPERCELL -> 380 + rng.nextDouble() * 420;
            case FOG_BANK -> 300 + rng.nextDouble() * 380;
            case GALE -> 480 + rng.nextDouble() * 520;
        };
        double upwindDist = 650 + rng.nextDouble() * 900;
        double lateral = (rng.nextDouble() - 0.5) * 1400;
        double fx = Math.cos(dir), fz = Math.sin(dir);
        double sx = anchorX - fx * upwindDist - fz * lateral;
        double sz = anchorZ - fz * upwindDist + fx * lateral;
        double intensity = Math.clamp(0.45 + 0.45 * rng.nextDouble() + 0.20 * rainLevel + 0.20 * thunderLevel, 0.35, 1.05);
        double life = switch (kind) {
            case SUPERCELL -> 720 + rng.nextDouble() * 600;
            case GALE -> 840 + rng.nextDouble() * 600;
            case FOG_BANK -> 600 + rng.nextDouble() * 540;
            case SQUALL -> 480 + rng.nextDouble() * 420;
        };
        return StormCell.preset(id, kind, sx, sz, fx * drift, fz * drift, radius, intensity, nowS, life);
    }
}
