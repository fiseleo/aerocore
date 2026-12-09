package dev.mcmod.aerocore.api.construction;

/**
 * Normal-weight concrete mixes by ACI 211.1-91's absolute volume method (0.48), and what a mix gives.
 * <ol>
 * <li>Mixing water and air (kg/m³ and %, Table 6.3.3) by slump and the coarse aggregate's largest size, with or without
 * entrained air.</li>
 * <li>The water–cement ratio for a 28-day strength: Abrams' law f = A / B^(w/c), fitted to Table 6.3.4(a) (without air
 * A 121.8 MPa, B 14.17; with air 101.6 MPa and 15.38, within about 1 MPa of the table's 15–40 MPa rows).</li>
 * <li>Cement = water / (w/c).</li>
 * <li>Coarse aggregate: its dry-rodded volume per m³ (Table 6.3.6) by largest size and the sand's fineness modulus, times
 * its dry-rodded density.</li>
 * <li>Sand: the rest of the cubic metre by absolute volume (water 1000, cement 3150, the aggregates by their specific
 * gravity).</li>
 * </ol>
 * A mix's slump comes back from its water by the same table (interpolated, 0 below the stiffest row), its strength by
 * Abrams, and its adiabatic temperature rise from the cement's heat of hydration (ΔT = cement Q / (ρ c), c 1000 J/kg K).
 */
public final class MixDesign {
    private MixDesign() {}

    public static final double CEMENT_SG = 3.15, WATER_KG_M3 = 1000, CONCRETE_HEAT_J_PER_KG_K = 1000;
    public static final double ABRAMS_A_PA = 121.8e6, ABRAMS_B = 14.17, ABRAMS_A_AIR_PA = 101.6e6, ABRAMS_B_AIR = 15.38;

    private static final double[] SIZES_MM = {9.5, 12.5, 19, 25, 37.5, 50, 75, 150};
    /** Mid slumps of the table's rows (25–50, 75–100, 150–175 mm). */
    private static final double[] SLUMPS_MM = {37.5, 87.5, 162.5};
    private static final double[][] WATER = {{207, 199, 190, 179, 166, 154, 130, 113}, {228, 216, 205, 193, 181, 169, 145, 124}, {243, 228, 216, 202, 190, 178, 160, 140}};
    private static final double[][] WATER_AIR = {{181, 175, 168, 160, 150, 142, 122, 107}, {202, 193, 184, 175, 165, 157, 133, 119}, {216, 205, 197, 184, 174, 166, 154, 135}};
    private static final double[] ENTRAPPED = {3, 2.5, 2, 1.5, 1, 0.5, 0.3, 0.2};
    private static final double[] ENTRAINED = {6.0, 5.5, 5.0, 4.5, 4.5, 4.0, 3.5, 3.0};
    private static final double[] FM = {2.40, 2.60, 2.80, 3.00};
    private static final double[][] COARSE = {{.50, .48, .46, .44}, {.59, .57, .55, .53}, {.66, .64, .62, .60}, {.71, .69, .67, .65},
            {.75, .73, .71, .69}, {.78, .76, .74, .72}, {.82, .80, .78, .76}, {.87, .85, .83, .81}};

    /** What goes into a cubic metre (kg) and what it gives. */
    public record Mix(double waterKg, double cementKg, double sandKg, double coarseKg, double airShare, boolean airEntrained,
                      double maxSizeMm, double waterCementRatio, double strengthPa, double slumpMm, double densityKgM3) {
        /** The adiabatic temperature rise (K) of this mix with a cement's heat of hydration (J/kg). */
        public double adiabaticRiseK(double cementHeatJPerKg) { return cementKg * cementHeatJPerKg / (densityKgM3 * CONCRETE_HEAT_J_PER_KG_K); }
    }

    private static double interp(double[] xs, double[] ys, double x) {
        if (x <= xs[0]) { return ys[0]; }
        if (x >= xs[xs.length - 1]) { return ys[ys.length - 1]; }
        int i = 1;
        while (xs[i] < x) { i++; }
        double t = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
        return ys[i - 1] + t * (ys[i] - ys[i - 1]);
    }

    private static double[] column(double[][] table, double size) {
        double[] out = new double[table.length];
        for (int r = 0; r < table.length; r++) { out[r] = interp(SIZES_MM, table[r], size); }
        return out;
    }

    /** Mixing water (kg/m³) for a slump (mm) and largest aggregate size (mm). */
    public static double waterKg(double slumpMm, double maxSizeMm, boolean airEntrained) {
        return interp(SLUMPS_MM, column(airEntrained ? WATER_AIR : WATER, maxSizeMm), slumpMm);
    }

    /** The air's share of the volume (entrapped, or the recommended entrained for moderate exposure). */
    public static double airShare(double maxSizeMm, boolean airEntrained) { return interp(SIZES_MM, airEntrained ? ENTRAINED : ENTRAPPED, maxSizeMm) / 100; }

    /** The slump (mm) a mix's water gives (0 below the table's stiffest row). */
    public static double slumpMm(double waterKg, double maxSizeMm, boolean airEntrained) {
        double[] w = column(airEntrained ? WATER_AIR : WATER, maxSizeMm);
        if (waterKg <= w[0]) {
            // below the stiffest row: about 2 mm of slump per kg of water less (zero slump 18 kg below it)
            return Math.max(0, SLUMPS_MM[0] - (w[0] - waterKg) * 2.1);
        }
        if (waterKg >= w[2]) { return Math.min(250, SLUMPS_MM[2] + (waterKg - w[2]) * 5); }
        return interp(w, SLUMPS_MM, waterKg);
    }

    /** The 28-day cylinder strength (Pa) of a water–cement ratio by Abrams. */
    public static double strengthPa(double waterCementRatio, boolean airEntrained) {
        return airEntrained ? ABRAMS_A_AIR_PA / Math.pow(ABRAMS_B_AIR, waterCementRatio) : ABRAMS_A_PA / Math.pow(ABRAMS_B, waterCementRatio);
    }

    /** The water–cement ratio for a 28-day strength (Pa). */
    public static double waterCementRatio(double strengthPa, boolean airEntrained) {
        double a = airEntrained ? ABRAMS_A_AIR_PA : ABRAMS_A_PA, b = airEntrained ? ABRAMS_B_AIR : ABRAMS_B;
        return Math.log(a / strengthPa) / Math.log(b);
    }

    /** The coarse aggregate's dry-rodded volume per m³ of concrete. */
    public static double coarseVolume(double maxSizeMm, double finenessModulus) {
        double[] byFm = new double[FM.length];
        for (int j = 0; j < FM.length; j++) {
            double[] col = new double[SIZES_MM.length];
            for (int i = 0; i < SIZES_MM.length; i++) { col[i] = COARSE[i][j]; }
            byFm[j] = interp(SIZES_MM, col, maxSizeMm);
        }
        return interp(FM, byFm, finenessModulus);
    }

    /**
     * Designs a cubic metre for a strength (Pa, the required average), slump (mm), largest aggregate (mm), sand fineness
     * modulus, the coarse aggregate's dry-rodded density (kg/m³) and specific gravities.
     */
    public static Mix design(double strengthPa, double slumpMm, double maxSizeMm, boolean airEntrained, double finenessModulus,
                             double coarseRoddedKgM3, double sandSg, double coarseSg) {
        double water = waterKg(slumpMm, maxSizeMm, airEntrained);
        double wc = waterCementRatio(strengthPa, airEntrained);
        double cement = water / wc;
        double coarse = coarseVolume(maxSizeMm, finenessModulus) * coarseRoddedKgM3;
        double air = airShare(maxSizeMm, airEntrained);
        double sandVolume = 1 - water / WATER_KG_M3 - cement / (CEMENT_SG * 1000) - coarse / (coarseSg * 1000) - air;
        if (!(sandVolume > 0)) { throw new IllegalArgumentException("Nothing is left for sand: the paste fills the metre"); }
        double sand = sandVolume * sandSg * 1000;
        return new Mix(water, cement, sand, coarse, air, airEntrained, maxSizeMm, wc, strengthPa(wc, airEntrained), slumpMm, water + cement + sand + coarse);
    }

    /** What a batch gives (kg of each per batch; air share and largest size as made). */
    public static Mix of(double waterKg, double cementKg, double sandKg, double coarseKg, double maxSizeMm, boolean airEntrained, double sandSg, double coarseSg) {
        double air = airShare(maxSizeMm, airEntrained);
        double volume = (waterKg / WATER_KG_M3 + cementKg / (CEMENT_SG * 1000) + sandKg / (sandSg * 1000) + coarseKg / (coarseSg * 1000)) / (1 - air);
        double scale = 1 / volume;
        double w = waterKg * scale, c = cementKg * scale;
        double wc = c > 0 ? w / c : Double.POSITIVE_INFINITY;
        double strength = c > 0 ? strengthPa(wc, airEntrained) : 0;
        return new Mix(w, c, sandKg * scale, coarseKg * scale, air, airEntrained, maxSizeMm, wc, strength, slumpMm(w, maxSizeMm, airEntrained),
                (waterKg + cementKg + sandKg + coarseKg) * scale);
    }
}
