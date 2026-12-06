package dev.mcmod.aerocore.api.damage;

/**
 * Hydrostatic pressure &amp; ring-stiffened cylindrical pressure-hull structural rating (0.44, M4).
 * <ul>
 * <li>External pressure: {@code P(z) = P_atm + rho * g * z} (Pa).</li>
 * <li>Membrane hoop-yield collapse pressure (thin-wall cylinder): {@code P_y = sigma_y * t / R}.</li>
 * <li>Elastic lobar buckling pressure between ring frames (<b>Windenburg–Trilling / DTMB Eq.</b>):
 *     {@code P_b = 2.42 * E * (t / D)^2.5 / ((1 - nu^2)^0.75 * (L_f / D - 0.45 * sqrt(t / D)))}.</li>
 * <li>Combined inelastic crush pressure (Merchant–Rankine interaction): {@code 1 / P_c = 1 / P_y + 1 / P_b}.</li>
 * <li>Orifice flooding rate (Torricelli / Bernoulli): {@code Q = C_d * A * sqrt(2 * dP / rho)}.</li>
 * </ul>
 */
public final class PressureHull {
    private PressureHull() {}

    public static final double P_ATM_PA = 101_325.0;
    public static final double SEAWATER_DENSITY = 1_025.0;
    public static final double GRAVITY = 9.80665;
    public static final double DEFAULT_CD = 0.62;

    /** Standard submarine pressure-hull alloys (yield stress Pa, Young's modulus Pa, Poisson's ratio, density kg/m^3). */
    public enum Alloy {
        MILD_STEEL(250e6, 205e9, 0.30, 7_850),
        HY_80(550e6, 207e9, 0.30, 7_850),
        HY_100(690e6, 207e9, 0.30, 7_850),
        TITANIUM_6AL4V(830e6, 114e9, 0.34, 4_430),
        ALUMINIUM_7075(460e6, 71.7e9, 0.33, 2_810);

        public final double yieldPa;
        public final double modulusPa;
        public final double poisson;
        public final double densityKgM3;

        Alloy(double yieldPa, double modulusPa, double poisson, double densityKgM3) {
            this.yieldPa = yieldPa;
            this.modulusPa = modulusPa;
            this.poisson = poisson;
            this.densityKgM3 = densityKgM3;
        }
    }

    public record Rating(double yieldPressurePa, double bucklingPressurePa, double crushPressurePa,
                         double crushDepthM, double testDepthM, double operatingDepthM) {}

    /** Gauge hydrostatic pressure above atmospheric at depth {@code depthM} (m, clamped &gt;= 0). */
    public static double gaugePressurePa(double depthM, double waterDensityKgM3) {
        return Math.max(0.0, depthM) * Math.max(0.0, waterDensityKgM3) * GRAVITY;
    }

    /** Absolute hydrostatic pressure (Pa) at depth {@code depthM}. */
    public static double absolutePressurePa(double depthM, double waterDensityKgM3) {
        return P_ATM_PA + gaugePressurePa(depthM, waterDensityKgM3);
    }

    /**
     * Evaluates ring-stiffened cylindrical pressure-hull ratings using Windenburg–Trilling lobar buckling combined
     * with membrane hoop yield via Merchant–Rankine interaction. Test depth uses a 1.50 safety factor; normal
     * operating depth uses a 1.80 safety factor (standard naval practice).
     */
    public static Rating rate(double diameterM, double thicknessM, double frameSpacingM, Alloy alloy, double waterDensityKgM3) {
        if (!(diameterM > 0) || !(thicknessM > 0) || !(frameSpacingM > 0) || !(waterDensityKgM3 > 0)) {
            throw new IllegalArgumentException("Diameter, thickness, frameSpacing and density must be positive");
        }
        double radiusM = 0.5 * diameterM;
        double py = alloy.yieldPa * (thicknessM / radiusM);
        double td = thicknessM / diameterM;
        double denom = Math.pow(1.0 - alloy.poisson * alloy.poisson, 0.75)
                * Math.max(0.08, (frameSpacingM / diameterM) - 0.45 * Math.sqrt(td));
        double pb = 2.42 * alloy.modulusPa * Math.pow(td, 2.5) / denom;
        double pc = (py * pb) / (py + pb);
        double rhoG = waterDensityKgM3 * GRAVITY;
        double crushM = pc / rhoG;
        return new Rating(py, pb, pc, crushM, crushM / 1.50, crushM / 1.80);
    }

    /** Safety factor {@code P_crush / P_gauge} at current depth ({@code Double.POSITIVE_INFINITY} at surface). */
    public static double safetyFactor(Rating rating, double depthM, double waterDensityKgM3) {
        double p = gaugePressurePa(depthM, waterDensityKgM3);
        return p <= 1e-6 ? Double.POSITIVE_INFINITY : rating.crushPressurePa() / p;
    }

    /** Volumetric water flooding rate (m^3/s) through a hull breach of area {@code holeAreaM2} at depth {@code depthM}. */
    public static double floodingFlowM3PerS(double holeAreaM2, double depthM, double internalGaugePa,
                                            double waterDensityKgM3, double dischargeCoeff) {
        if (holeAreaM2 <= 0 || waterDensityKgM3 <= 0 || dischargeCoeff <= 0) { return 0.0; }
        double dp = gaugePressurePa(depthM, waterDensityKgM3) - Math.max(0.0, internalGaugePa);
        if (dp <= 0) { return 0.0; }
        return dischargeCoeff * holeAreaM2 * Math.sqrt(2.0 * dp / waterDensityKgM3);
    }
}
