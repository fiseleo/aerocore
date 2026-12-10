package dev.mcmod.aerocore.api.tunnel;

/**
 * Daytime lighting of a road tunnel by CIE 88:2004 (0.48): a driver coming in from daylight needs light at the portal
 * that falls off as the eye adapts. The threshold zone, a stopping distance long, carries L_th = k L₂₀ (L₂₀ the access
 * zone's luminance seen from a stopping distance out; k by stopping distance and lighting system) for its first half
 * and falls linearly to 0.4 L_th over its second; the transition zone follows L = L_th (1.9 + t)^(−1.4), t the seconds
 * driven into it, down to the interior's level; the exit zone rises over a stopping distance to five times the interior
 * 20 m before the exit. At night the interior level runs the whole length. Luminances in cd/m².
 */
public final class TunnelLighting {
    private TunnelLighting() {}

    public enum Traffic { LOW, MEDIUM, HIGH }

    public enum Zone { THRESHOLD, TRANSITION, INTERIOR, EXIT }

    private static final double[] STOP_M = {60, 100, 160, 200};
    private static final double[] K_SYMMETRIC = {0.05, 0.06, 0.07, 0.10};
    private static final double[] K_COUNTER_BEAM = {0.04, 0.05, 0.06, 0.07};

    /** The ratio k = L_th / L₂₀ for a stopping distance (m), symmetric or counter-beam lighting. */
    public static double thresholdRatio(double stoppingM, boolean counterBeam) { return interp(STOP_M, counterBeam ? K_COUNTER_BEAM : K_SYMMETRIC, stoppingM); }

    /** Typical interior luminance (cd/m²) by stopping distance (60, 100, 160 m) and traffic. */
    public static double interiorLuminance(double stoppingM, Traffic traffic) {
        double[] row = switch (traffic) { case LOW -> new double[]{1.5, 2.5, 4.5}; case MEDIUM -> new double[]{2, 4, 6}; case HIGH -> new double[]{3, 6, 10}; };
        return interp(new double[]{60, 100, 160}, row, stoppingM);
    }

    /** Which zone a point (m from the entrance portal) is in. */
    public static Zone zone(double xM, double lengthM, double stoppingM, double speedKmh, double accessLuminance, Traffic traffic, boolean counterBeam) {
        if (xM < stoppingM) { return Zone.THRESHOLD; }
        if (xM > lengthM - 20 - stoppingM) { return Zone.EXIT; }
        double lth = thresholdRatio(stoppingM, counterBeam) * accessLuminance, lin = interiorLuminance(stoppingM, traffic);
        double t = (xM - stoppingM) / (speedKmh / 3.6);
        return lth * Math.pow(1.9 + t, -1.4) > lin ? Zone.TRANSITION : Zone.INTERIOR;
    }

    /** The luminance (cd/m²) needed at a point (m from the entrance portal) by day; the interior's at night. */
    public static double luminance(double xM, double lengthM, double stoppingM, double speedKmh, double accessLuminance, Traffic traffic, boolean counterBeam, boolean night) {
        double lin = interiorLuminance(stoppingM, traffic);
        if (night) { return lin; }
        double lth = thresholdRatio(stoppingM, counterBeam) * accessLuminance;
        double l;
        if (xM < stoppingM / 2) {
            l = lth;
        } else if (xM < stoppingM) {
            l = lth * (1 - 0.6 * (xM - stoppingM / 2) / (stoppingM / 2));
        } else {
            double t = (xM - stoppingM) / (speedKmh / 3.6);
            l = Math.max(lin, lth * Math.pow(1.9 + t, -1.4));
        }
        // the exit zone: up to five times the interior 20 m before the exit, over a stopping distance before that
        double exitStart = lengthM - 20 - stoppingM;
        if (xM > exitStart) { l = Math.max(l, lin * (1 + 4 * Math.min(1, (xM - exitStart) / stoppingM))); }
        return Math.max(l, lin);
    }

    /** The access zone's luminance L₂₀ (cd/m²) by the view out of the portal: a typical 3000 to 8000 by day, more facing the sun or snow. */
    public static double accessLuminance(double skyShare, double skyLuminance, double groundLuminance) {
        return skyShare * skyLuminance + (1 - skyShare) * groundLuminance;
    }

    private static double interp(double[] xs, double[] ys, double x) {
        if (x <= xs[0]) { return ys[0]; }
        for (int i = 1; i < xs.length; i++) {
            if (x <= xs[i]) { return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]); }
        }
        return ys[ys.length - 1];
    }
}
