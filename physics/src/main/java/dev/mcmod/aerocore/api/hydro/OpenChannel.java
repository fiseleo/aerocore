package dev.mcmod.aerocore.api.hydro;

/**
 * Open-channel flow (0.48): Manning's equation for uniform flow in a trapezoidal (or rectangular) channel, its normal
 * depth for a flow, the critical depth (Q² T / (g A³) = 1), the Froude number and the specific energy (Chow, Open-Channel
 * Hydraulics, 1959, ch. 3–6; Manning's n from Chow's table 5-6).
 */
public final class OpenChannel {
    private OpenChannel() {}

    public static final double G = 9.80665;

    /** Manning's n: finished concrete, a clean earth channel, a cut in rock, a natural stream. */
    public static final double N_CONCRETE = 0.013, N_EARTH = 0.022, N_ROCK = 0.035, N_STREAM = 0.035;

    /** A trapezoidal section: its bottom's width (m) and its sides' slope (horizontal a metre of rise; 0 a rectangle). */
    public record Section(double bottomM, double sideSlope) {
        public Section {
            if (!(bottomM >= 0) || !(sideSlope >= 0) || bottomM + sideSlope <= 0) { throw new IllegalArgumentException("a channel needs a width or sloping sides"); }
        }

        public static Section rectangle(double widthM) { return new Section(widthM, 0); }

        public double areaM2(double depthM) { return (bottomM + sideSlope * depthM) * depthM; }

        public double wettedPerimeterM(double depthM) { return bottomM + 2 * depthM * Math.sqrt(1 + sideSlope * sideSlope); }

        public double topWidthM(double depthM) { return bottomM + 2 * sideSlope * depthM; }

        public double hydraulicRadiusM(double depthM) {
            double p = wettedPerimeterM(depthM);
            return p <= 0 ? 0 : areaM2(depthM) / p;
        }
    }

    /** Manning's velocity (m/s): V = R^⅔ S^½ / n. */
    public static double velocityMs(double n, double hydraulicRadiusM, double slope) {
        return Math.pow(Math.max(hydraulicRadiusM, 0), 2.0 / 3) * Math.sqrt(Math.max(slope, 0)) / n;
    }

    /** The uniform flow (m³/s) at a depth. */
    public static double flowM3s(Section s, double depthM, double n, double slope) {
        if (depthM <= 0) { return 0; }
        return s.areaM2(depthM) * velocityMs(n, s.hydraulicRadiusM(depthM), slope);
    }

    /** The normal depth (m): the uniform flow's depth carrying a flow (bisection; the flow rises with the depth). */
    public static double normalDepthM(Section s, double flowM3s, double n, double slope) {
        if (flowM3s <= 0 || slope <= 0) { return flowM3s <= 0 ? 0 : Double.POSITIVE_INFINITY; }
        double hi = 1;
        while (flowM3s(s, hi, n, slope) < flowM3s && hi < 1e4) { hi *= 2; }
        double lo = 0;
        for (int i = 0; i < 200 && hi - lo > 1e-12 * hi; i++) {
            double mid = 0.5 * (lo + hi);
            if (flowM3s(s, mid, n, slope) < flowM3s) { lo = mid; } else { hi = mid; }
        }
        return 0.5 * (lo + hi);
    }

    /** The critical depth (m): where Q² T / (g A³) = 1 (bisection; the left side falls with the depth). */
    public static double criticalDepthM(Section s, double flowM3s) {
        if (flowM3s <= 0) { return 0; }
        double q2 = flowM3s * flowM3s;
        double hi = 1;
        while (q2 * s.topWidthM(hi) / (G * Math.pow(s.areaM2(hi), 3)) > 1 && hi < 1e4) { hi *= 2; }
        double lo = 0;
        for (int i = 0; i < 200 && hi - lo > 1e-12 * hi; i++) {
            double mid = 0.5 * (lo + hi);
            if (q2 * s.topWidthM(mid) / (G * Math.pow(s.areaM2(mid), 3)) > 1) { lo = mid; } else { hi = mid; }
        }
        return 0.5 * (lo + hi);
    }

    /** The Froude number V / √(g D), D = A / T the hydraulic depth (above 1: supercritical). */
    public static double froude(Section s, double flowM3s, double depthM) {
        double a = s.areaM2(depthM);
        if (a <= 0) { return Double.POSITIVE_INFINITY; }
        return flowM3s / a / Math.sqrt(G * a / s.topWidthM(depthM));
    }

    /** The specific energy (m): y + V² / 2g. */
    public static double specificEnergyM(Section s, double flowM3s, double depthM) {
        double v = flowM3s / s.areaM2(depthM);
        return depthM + v * v / (2 * G);
    }
}
