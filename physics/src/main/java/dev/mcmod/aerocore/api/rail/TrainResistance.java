package dev.mcmod.aerocore.api.rail;

/**
 * Modified <b>Davis / AREMA</b> train running resistance, grade force and curve resistance (0.44, M6).
 * <ul>
 * <li>Running resistance: {@code R = (A + B * v_kmh) * M_t + C * v_kmh^2} (N), where {@code M_t} is mass in tonnes.</li>
 * <li>Grade resistance: {@code R_g = m * g * sin(atan(gradeRatio))} (N; positive uphill).</li>
 * <li>Curve resistance (Röckl / AREMA empirical): {@code R_c = (700 / max(R_m, 25)) * M_t} (N) for standard gauge.</li>
 * </ul>
 */
public final class TrainResistance {
    private TrainResistance() {}

    public enum StockType {
        /** Heavy electric or diesel-electric locomotive (higher bearing + aerodynamic bluffness). */
        LOCOMOTIVE(13.0, 0.14, 0.052),
        /** Streamlined passenger coach (trailing car behind locomotive). */
        PASSENGER_COACH(9.5, 0.09, 0.016),
        /** Loaded/empty freight hopper, flatcar or tank car. */
        FREIGHT_CAR(11.5, 0.11, 0.028);

        /** N/t constant bearing/rolling term. */
        public final double aNPerT;
        /** N/(t · km/h) flange/track damping term. */
        public final double bNPerTKmh;
        /** N/(km/h)^2 aerodynamic drag coefficient per vehicle. */
        public final double cNPerKmh2;

        StockType(double aNPerT, double bNPerTKmh, double cNPerKmh2) {
            this.aNPerT = aNPerT;
            this.bNPerTKmh = bNPerTKmh;
            this.cNPerKmh2 = cNPerKmh2;
        }
    }

    /** Davis rolling + flange + aerodynamic resistance (N, always nonnegative magnitude). */
    public static double davisN(StockType type, double massKg, double speedMps) {
        double tonnes = Math.max(0.0, massKg) * 0.001;
        double vKmh = Math.abs(speedMps) * 3.6;
        return (type.aNPerT + type.bNPerTKmh * vKmh) * tonnes + type.cNPerKmh2 * vKmh * vKmh;
    }

    /** Grade resistance force (N; positive uphill when {@code gradeRatio > 0}). */
    public static double gradeN(double massKg, double gradeRatio) {
        double sinTheta = gradeRatio / Math.sqrt(1.0 + gradeRatio * gradeRatio);
        return Math.max(0.0, massKg) * 9.80665 * sinTheta;
    }

    /** Curve flange-rubbing resistance (N, Röckl formula scaled by track gauge). */
    public static double curveN(double massKg, double radiusM, double gaugeM) {
        if (!Double.isFinite(radiusM) || radiusM <= 0) { return 0.0; }
        double tonnes = Math.max(0.0, massKg) * 0.001;
        double scale = Math.max(0.5, gaugeM / 1.435);
        return (700.0 * scale / Math.max(25.0, radiusM)) * tonnes;
    }
}
