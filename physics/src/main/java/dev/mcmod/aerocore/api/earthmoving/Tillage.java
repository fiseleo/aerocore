package dev.mcmod.aerocore.api.earthmoving;

import java.util.Objects;

/**
 * Agricultural tillage draft and rotary PTO power models (0.44, M3), after
 * <b>ASAE / ASABE D497.7</b> (<i>Agricultural Machinery Management Data</i>, Tables 1 &amp; 2):
 * <pre>
 *   D = F_i * (A + B * S + C * S^2) * W * T
 * </pre>
 * where {@code D} is horizontal draft (N), {@code F_i} is the dimensionless soil texture factor
 * (fine clay = 1.0, medium loam, coarse sand), {@code S} is forward field speed in <b>km/h</b>,
 * {@code W} is working width (m; or equivalent row count for row planters), and {@code T} is tillage
 * depth in <b>cm</b> ({@code T = 1} for shallow surface seeding tools per D497.7 Table 1).
 *
 * <p>Vertical reaction follows typical soil suction (positive downward pull on the implement for shares,
 * chisels and subsoilers, helping penetration; negative upward reaction for disc gangs and coulters that
 * require frame weight to penetrate).
 */
public final class Tillage {
    private Tillage() {}

    /** Soil texture class per ASABE D497.7 Table 1 ({@code i = 1} fine, {@code 2} medium, {@code 3} coarse). */
    public enum SoilTexture {
        FINE,    // clay / heavy silty clay
        MEDIUM,  // loam / silt loam / clay loam
        COARSE;  // sand / sandy loam

        /** Classifies an earthmoving {@link Material} by its cohesion (Pa) into D497.7 texture bands. */
        public static SoilTexture fromMaterial(Material m) {
            if (m == null) { return MEDIUM; }
            if (m.cohesionPa() >= 22_000) { return FINE; }
            if (m.cohesionPa() <= 6_000) { return COARSE; }
            return MEDIUM;
        }
    }

    /**
     * Published ASABE D497.7 Table 1 draft coefficients.
     * {@code suctionRatio}: vertical downward soil force divided by horizontal draft (+ down, - up).
     */
    public enum Implement {
        /** Moldboard plow (deep inverting primary tillage, 15–30 cm): D = Fi*(652 + 5.1*S^2)*W*T. */
        MOLDBOARD_PLOW(652.0, 0.0, 5.1, 1.00, 0.70, 0.45, 0.24, true, 0.22),
        /** Chisel plow (5 cm straight points on 0.30 m shank spacing, per metre width): Fi*(303 + 18*S)*W*T. */
        CHISEL_PLOW(303.0, 18.0, 0.0, 1.00, 0.85, 0.65, 0.18, true, 0.20),
        /** Heavy tandem disc harrow (concave notched blades, cuts residue): Fi*(364 + 18.8*S)*W*T; pushes upward (-0.30). */
        DISC_HARROW(364.0, 18.8, 0.0, 1.00, 0.88, 0.78, -0.30, true, 0.12),
        /** Subsoiler / ripper (narrow winged shanks on 0.75 m spacing, per m width, 30–50 cm deep). */
        SUBSOILER(301.0, 0.0, 2.4, 1.00, 0.70, 0.45, 0.22, true, 0.38),
        /** Field cultivator (secondary seedbed preparation, sweeps): Fi*(153 + 9.3*S)*W*T. */
        FIELD_CULTIVATOR(153.0, 9.3, 0.0, 1.00, 0.85, 0.65, 0.14, true, 0.10),
        /** Grain drill with double-disc furrow openers (D497.7 T = 1 surface basis, N/m). */
        SEED_DRILL(300.0, 0.0, 0.0, 1.00, 0.85, 0.70, -0.25, false, 0.04),
        /** Row-crop precision planter (D497.7 mounted seeding only, N/m at 0.75 m rows). */
        ROW_PLANTER(1200.0, 0.0, 0.0, 1.00, 0.90, 0.80, -0.20, false, 0.05);

        public final double a, b, c;
        public final double fFine, fMedium, fCoarse;
        public final double suctionRatio;
        public final boolean depthDependent;
        public final double typicalDepthM;

        Implement(double a, double b, double c, double fFine, double fMedium, double fCoarse,
                  double suctionRatio, boolean depthDependent, double typicalDepthM) {
            this.a = a; this.b = b; this.c = c;
            this.fFine = fFine; this.fMedium = fMedium; this.fCoarse = fCoarse;
            this.suctionRatio = suctionRatio;
            this.depthDependent = depthDependent;
            this.typicalDepthM = typicalDepthM;
        }

        public double textureFactor(SoilTexture texture) {
            return switch (Objects.requireNonNull(texture, "texture")) {
                case FINE -> fFine;
                case MEDIUM -> fMedium;
                case COARSE -> fCoarse;
            };
        }
    }

    /** Computed tillage reaction forces at steady ground speed. */
    public record Result(double draftN, double verticalDownN, double drawbarPowerW, double soilFactor) {}

    /**
     * Computes ASABE D497.7 horizontal draft (N), vertical downward pull (N; negative pushes upward requiring weight),
     * and drawbar power (W = draft * speed).
     *
     * @param implement implement geometry class
     * @param texture   soil texture (fine/medium/coarse)
     * @param widthM    working width (m, &gt; 0)
     * @param depthM    working depth below surface (m, &gt;= 0)
     * @param speedMps  horizontal travel speed (m/s, &gt;= 0)
     */
    public static Result draft(Implement implement, SoilTexture texture, double widthM, double depthM, double speedMps) {
        Objects.requireNonNull(implement, "implement");
        Objects.requireNonNull(texture, "texture");
        if (!(widthM > 0) || !Double.isFinite(widthM) || !(depthM >= 0) || !Double.isFinite(depthM) || !Double.isFinite(speedMps)) {
            throw new IllegalArgumentException("Tillage width must be positive and depth/speed finite");
        }
        double v = Math.abs(speedMps);
        if (depthM <= 1e-5 || v <= 1e-5) {
            return new Result(0.0, 0.0, 0.0, implement.textureFactor(texture));
        }
        double fi = implement.textureFactor(texture);
        double kmh = v * 3.6;
        // Smooth low-speed ramp below 0.25 m/s so static friction/velocity never oscillates around zero.
        double ramp = Math.min(1.0, v / 0.25);
        double tFactor = implement.depthDependent ? depthM * 100.0 : Math.min(1.0, depthM / Math.max(0.01, implement.typicalDepthM));
        double d = fi * (implement.a + implement.b * kmh + implement.c * kmh * kmh) * widthM * tFactor * ramp;
        return new Result(d, d * implement.suctionRatio, d * v, fi);
    }

    /**
     * ASABE D497.7 Table 2 rotary PTO power for a small-grain combine harvester header + threshing rotor (W):
     * {@code P_kW = 20 + 0.0*W + 3.6*F_tph} (scaled smoothly for small headers; {@code cropYieldKgPerM2} ~ 0.6–1.2).
     */
    public static double combinePowerW(double headerWidthM, double speedMps, double cropYieldKgPerM2) {
        double w = Math.max(0.5, headerWidthM);
        double v = Math.max(0.0, Math.abs(speedMps));
        double feedKgPerS = w * v * Math.max(0.0, cropYieldKgPerM2);
        double feedTph = feedKgPerS * 3.6;
        double baseKw = 4.0 + 2.5 * w;
        return (baseKw + 3.6 * feedTph) * 1000.0;
    }

    /**
     * ASABE D497.7 Table 2 PTO power for a large round/square baler (W): {@code P_kW = 4.0 + 1.1*F_tph}
     * adjusted by bale density ratio relative to 180 kg/m³ dry straw.
     */
    public static double balerPowerW(double feedKgPerS, double baleDensityKgPerM3) {
        double feedTph = Math.max(0.0, feedKgPerS) * 3.6;
        double densFactor = Math.clamp(baleDensityKgPerM3 / 180.0, 0.5, 2.5);
        return (4.0 + 1.4 * feedTph * densFactor) * 1000.0;
    }

    /**
     * Boom sprayer hydraulic pump power (W) from working width, forward speed, application volume (L/ha) and nozzle pressure (Pa).
     */
    public static double sprayerPowerW(double boomWidthM, double speedMps, double litresPerHa, double pressurePa, double pumpEff) {
        double haPerS = Math.max(0.0, boomWidthM) * Math.max(0.0, Math.abs(speedMps)) / 10_000.0;
        double flowM3PerS = haPerS * Math.max(0.0, litresPerHa) * 1e-3;
        return flowM3PerS * Math.max(0.0, pressurePa) / Math.clamp(pumpEff, 0.2, 0.98);
    }
}
