package dev.mcmod.aerocore.api.geotech;

/**
 * Water under and through structures (0.48): a dam's or a weir's base on soil, a cofferdam.
 * <ul>
 * <li>Lane's weighted creep (1935): C_w = (Σ L_v + Σ L_h / 3) / H, the seepage path's vertical and horizontal lengths
 * against the head; piping is resisted when C_w reaches the soil's ratio (Lane's table: very fine sand or silt 8.5, fine
 * sand 7.0, medium sand 6.0, coarse sand 5.0, fine gravel 4.0, medium gravel 3.5, coarse gravel 3.0, boulders 2.5, soft
 * clay 3.0, medium clay 2.0, hard clay 1.8, very hard clay 1.6).</li>
 * <li>The critical (quick) gradient i_c = γ' / γ_w, and the exit gradient's factor of safety i_c / i_exit.</li>
 * <li>Uplift under a base L long (USACE EM 1110-2-2100, 3-3): the pressure head falls linearly from the headwater H_h
 * at the heel to the tailwater H_t at the toe; a drain line x_d from the heel with effectiveness E lowers the head
 * there to H_t + (1 - E)(H_h - H_t)(L - x_d) / L, linear on both sides of it.</li>
 * </ul>
 */
public final class Seepage {
    private Seepage() {}

    public static final double WATER_NM3 = 9810;

    /** Lane's safe weighted creep ratios by soil. */
    public enum Soil {
        SILT(8.5), FINE_SAND(7.0), MEDIUM_SAND(6.0), COARSE_SAND(5.0), FINE_GRAVEL(4.0), MEDIUM_GRAVEL(3.5), COARSE_GRAVEL(3.0),
        BOULDERS(2.5), SOFT_CLAY(3.0), MEDIUM_CLAY(2.0), HARD_CLAY(1.8), VERY_HARD_CLAY(1.6);
        public final double creepRatio;
        Soil(double creepRatio) { this.creepRatio = creepRatio; }
    }

    public static double weightedCreep(double verticalM, double horizontalM, double headM) { return (verticalM + horizontalM / 3) / headM; }

    /** Whether a path holds a soil against piping (Lane). */
    public static boolean safeAgainstPiping(Soil soil, double verticalM, double horizontalM, double headM) {
        return weightedCreep(verticalM, horizontalM, headM) >= soil.creepRatio;
    }

    public static double criticalGradient(double submergedUnitWeightNm3) { return submergedUnitWeightNm3 / WATER_NM3; }

    /** The uplift's resultant per metre of the structure's length (N/m) and its distance from the heel (m). */
    public record Uplift(double forcePerM, double fromHeelM) {}

    /** Uplift under a base (heads in m of water; no drains: drainM &lt; 0 or effectiveness 0). */
    public static Uplift uplift(double baseM, double headwaterM, double tailwaterM, double drainM, double effectiveness) {
        double hh = Math.max(0, headwaterM), ht = Math.max(0, tailwaterM), l = baseM;
        if (!(drainM > 0 && drainM < l) || effectiveness <= 0) {
            double f = WATER_NM3 * (hh + ht) / 2 * l;
            double x = hh + ht > 0 ? l * (hh + 2 * ht) / (3 * (hh + ht)) : l / 2;
            return new Uplift(f, x);
        }
        double hd = ht + (1 - Math.min(1, effectiveness)) * (hh - ht) * (l - drainM) / l;
        double f1 = WATER_NM3 * (hh + hd) / 2 * drainM, x1 = (hh + hd) > 0 ? drainM * (hh + 2 * hd) / (3 * (hh + hd)) : drainM / 2;
        double l2 = l - drainM;
        double f2 = WATER_NM3 * (hd + ht) / 2 * l2, x2 = drainM + ((hd + ht) > 0 ? l2 * (hd + 2 * ht) / (3 * (hd + ht)) : l2 / 2);
        double f = f1 + f2;
        return new Uplift(f, f > 0 ? (f1 * x1 + f2 * x2) / f : l / 2);
    }
}
