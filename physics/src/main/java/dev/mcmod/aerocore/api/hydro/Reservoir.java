package dev.mcmod.aerocore.api.hydro;

import java.util.function.DoubleUnaryOperator;

/**
 * A reservoir (0.48): its level–area–storage relation from its water surface's area at a table of levels (the area
 * linear between them, the storage its integral; vertical walls above the top), the level a storage fills it to, the
 * modified Puls (storage-indication) routing of the inflow through it, 2S₂/Δt + O₂ = I₁ + I₂ + 2S₁/Δt − O₁ (Chow,
 * Maidment and Mays, Applied Hydrology, 1988, §8.2), and the evaporation off its surface.
 */
public final class Reservoir {
    private final double[] levels, areas, storage;

    /** From levels (m, rising) and the water surface's area at each (m², not falling). */
    public Reservoir(double[] levelsM, double[] areasM2) {
        if (levelsM.length < 2 || levelsM.length != areasM2.length) { throw new IllegalArgumentException("a reservoir needs two or more levels, each with its area"); }
        levels = levelsM.clone();
        areas = areasM2.clone();
        storage = new double[levels.length];
        for (int i = 1; i < levels.length; i++) {
            if (!(levels[i] > levels[i - 1])) { throw new IllegalArgumentException("levels must rise"); }
            if (areas[i] < 0) { throw new IllegalArgumentException("areas cannot be negative"); }
            storage[i] = storage[i - 1] + 0.5 * (areas[i - 1] + areas[i]) * (levels[i] - levels[i - 1]);
        }
    }

    public double bottomM() { return levels[0]; }

    public double topM() { return levels[levels.length - 1]; }

    /** The storage (m³) at the table's top. */
    public double capacityM3() { return storage[storage.length - 1]; }

    private int segment(double level) {
        int i = 0;
        while (i < levels.length - 2 && level > levels[i + 1]) { i++; }
        return i;
    }

    /** The water surface's area (m²) at a level. */
    public double areaAt(double level) {
        if (level <= levels[0]) { return level < levels[0] ? 0 : areas[0]; }
        if (level >= topM()) { return areas[areas.length - 1]; }
        int i = segment(level);
        double f = (level - levels[i]) / (levels[i + 1] - levels[i]);
        return areas[i] + f * (areas[i + 1] - areas[i]);
    }

    /** The storage (m³) up to a level. */
    public double storageAt(double level) {
        if (level <= levels[0]) { return 0; }
        if (level >= topM()) { return capacityM3() + areas[areas.length - 1] * (level - topM()); }
        int i = segment(level);
        double d = level - levels[i], span = levels[i + 1] - levels[i];
        return storage[i] + areas[i] * d + 0.5 * (areas[i + 1] - areas[i]) / span * d * d;
    }

    /** The level (m) a storage fills it to (bisection; the storage rises with the level). */
    public double levelAt(double storageM3) {
        if (storageM3 <= 0) { return levels[0]; }
        if (storageM3 >= capacityM3()) {
            double top = areas[areas.length - 1];
            return top > 0 ? topM() + (storageM3 - capacityM3()) / top : topM();
        }
        double lo = levels[0], hi = topM();
        for (int i = 0; i < 200 && hi - lo > 1e-12 * Math.max(1, Math.abs(hi)); i++) {
            double mid = 0.5 * (lo + hi);
            if (storageAt(mid) < storageM3) { lo = mid; } else { hi = mid; }
        }
        return 0.5 * (lo + hi);
    }

    /**
     * One step of modified Puls routing: from a level, the inflow at the step's start and end (m³/s), over dt (s), with
     * the outflow (m³/s, not falling with the level) as a function of the level: the level at the step's end.
     */
    public double route(double level, double inflowStartM3s, double inflowEndM3s, double dt, DoubleUnaryOperator outflowM3s) {
        double right = inflowStartM3s + inflowEndM3s + 2 * storageAt(level) / dt - outflowM3s.applyAsDouble(level);
        double lo = levels[0];
        if (2 * storageAt(lo) / dt + outflowM3s.applyAsDouble(lo) >= right) { return lo; }
        double hi = Math.max(level, lo) + 1;
        while (2 * storageAt(hi) / dt + outflowM3s.applyAsDouble(hi) < right && hi - lo < 1e5) { hi = lo + 2 * (hi - lo); }
        for (int i = 0; i < 200 && hi - lo > 1e-10 * Math.max(1, Math.abs(hi)); i++) {
            double mid = 0.5 * (lo + hi);
            if (2 * storageAt(mid) / dt + outflowM3s.applyAsDouble(mid) < right) { lo = mid; } else { hi = mid; }
        }
        return 0.5 * (lo + hi);
    }

    /** The evaporation (m³/s) off a water surface at a depth a day (mm/day; 2–8 in most climates). */
    public static double evaporationM3s(double areaM2, double mmPerDay) { return areaM2 * mmPerDay / 1000 / 86400; }
}
