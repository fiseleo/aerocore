package dev.mcmod.aerocore.api.hydro;

/**
 * A dam's breach (0.48): Froehlich's regressions of past failures for its final average width
 * B = 0.27 k₀ V^0.32 h_b^0.04 and its formation time t_f = 63.2 √(V / (g h_b²)) (Froehlich, J. Hydraulic Engineering
 * 134(12), 2008), its sides' slope, the peak outflow Q_p = 0.607 V^0.295 h_w^1.24 (Froehlich, 1995), and the flow through
 * a trapezoidal breach as a broad-crested weir 1.7 b h^1.5 + 1.35 z h^2.5 (Fread's DAMBRK, in SI units).
 */
public final class Breach {
    private Breach() {}

    public enum Mode {
        OVERTOPPING(1.3, 1.0), PIPING(1.0, 0.7);

        final double k0;
        /** Its sides' slope (horizontal a metre of height). */
        public final double sideSlope;

        Mode(double k0, double sideSlope) {
            this.k0 = k0;
            this.sideSlope = sideSlope;
        }
    }

    /** The breach's final average width (m) from the reservoir's volume over its bottom (m³) and the breach's height (m). */
    public static double averageWidthM(double volumeM3, double breachHeightM, Mode mode) {
        return 0.27 * mode.k0 * Math.pow(Math.max(volumeM3, 0), 0.32) * Math.pow(Math.max(breachHeightM, 1e-3), 0.04);
    }

    /** How long (s) the breach takes to form. */
    public static double formationSeconds(double volumeM3, double breachHeightM) {
        return 63.2 * Math.sqrt(Math.max(volumeM3, 0) / (OpenChannel.G * Math.max(breachHeightM, 1e-3) * Math.max(breachHeightM, 1e-3)));
    }

    /** The peak outflow (m³/s) from the volume (m³) and the water's height over the breach's bottom (m). */
    public static double peakM3s(double volumeM3, double waterHeightM) {
        return 0.607 * Math.pow(Math.max(volumeM3, 0), 0.295) * Math.pow(Math.max(waterHeightM, 0), 1.24);
    }

    /** The flow (m³/s) through a trapezoidal breach of a bottom width (m) and side slope under a head over its bottom (m). */
    public static double weirFlowM3s(double bottomWidthM, double sideSlope, double headM) {
        if (headM <= 0) { return 0; }
        return 1.7 * Math.max(bottomWidthM, 0) * Math.pow(headM, 1.5) + 1.35 * sideSlope * Math.pow(headM, 2.5);
    }

    /** The share (0–1) of its final size a breach has reached a time (s) after it began forming (linear growth). */
    public static double progress(double secondsSinceStart, double formationSeconds) {
        return Math.max(0, Math.min(1, secondsSinceStart / Math.max(formationSeconds, 1e-9)));
    }
}
