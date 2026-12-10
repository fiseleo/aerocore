package dev.mcmod.aerocore.api.road;

/**
 * Fixed-time traffic signal timing by Webster (Traffic Signal Settings, Road Research Technical Paper 39, 1958) (0.48):
 * the optimum cycle C₀ = (1.5 L + 5) / (1 − Y) for the lost time L and the sum Y of the phases' critical flow ratios
 * y = q / s, effective greens shared in proportion to y, and the average delay a vehicle meets at an approach,
 * d = c (1 − λ)² / (2 (1 − λ x)) + x² / (2 q (1 − x)) − 0.65 (c / q²)^⅓ x^(2 + 5λ), λ = g / c, x = q c / (g s).
 * Flows in vehicles per second (or per hour where named), times in seconds.
 */
public final class TrafficSignal {
    private TrafficSignal() {}

    /** The cycle's bounds kept to (s). */
    public static final double MIN_CYCLE_S = 30, MAX_CYCLE_S = 150;
    /** A saturation flow per lane (vehicles an hour of green): a typical through lane. */
    public static final double SATURATION_VPH_PER_LANE = 1800;

    /** Webster's optimum cycle (s), kept between MIN_CYCLE_S and MAX_CYCLE_S (MAX when the phases are oversaturated, Y ≥ 1). */
    public static double optimumCycleS(double lostTimeS, double[] flowRatios) {
        double y = 0;
        for (double r : flowRatios) { y += r; }
        if (y >= 0.95) { return MAX_CYCLE_S; }
        return Math.clamp((1.5 * lostTimeS + 5) / (1 - y), MIN_CYCLE_S, MAX_CYCLE_S);
    }

    /** The phases' effective greens (s): the cycle less its lost time, shared by their flow ratios. */
    public static double[] greensS(double cycleS, double lostTimeS, double[] flowRatios) {
        double y = 0;
        for (double r : flowRatios) { y += r; }
        double[] g = new double[flowRatios.length];
        for (int i = 0; i < g.length; i++) { g[i] = y <= 0 ? (cycleS - lostTimeS) / g.length : (cycleS - lostTimeS) * flowRatios[i] / y; }
        return g;
    }

    /** An approach's degree of saturation x = q c / (g s). */
    public static double saturation(double cycleS, double greenS, double flowVps, double saturationVps) {
        return flowVps * cycleS / (greenS * saturationVps);
    }

    /** Webster's average delay a vehicle (s) at an approach; infinite at or past saturation (x ≥ 1). */
    public static double delayS(double cycleS, double greenS, double flowVps, double saturationVps) {
        if (flowVps <= 0) { return cycleS * Math.pow(1 - greenS / cycleS, 2) / 2; }
        double lambda = greenS / cycleS, x = saturation(cycleS, greenS, flowVps, saturationVps);
        if (x >= 1) { return Double.POSITIVE_INFINITY; }
        return cycleS * (1 - lambda) * (1 - lambda) / (2 * (1 - lambda * x)) + x * x / (2 * flowVps * (1 - x))
                - 0.65 * Math.cbrt(cycleS / (flowVps * flowVps)) * Math.pow(x, 2 + 5 * lambda);
    }

    /** An approach's capacity (vehicles a second): s g / c. */
    public static double capacityVps(double cycleS, double greenS, double saturationVps) { return saturationVps * greenS / cycleS; }

    /** A yellow interval for a speed and approach grade (ITE kinematic): t + v / (2 a + 2 g G), t 1 s, a 3 m/s² (s). */
    public static double yellowS(double speedKmh, double grade) {
        double v = speedKmh / 3.6;
        return 1.0 + v / (2 * 3.0 + 2 * 9.81 * grade);
    }
}
