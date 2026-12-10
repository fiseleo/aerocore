package dev.mcmod.aerocore.api.tunnel;

/**
 * Drill-and-blast design and its vibration (0.48): the Langefors–Kihlström largest burden of a row of holes and the
 * practical burden after drilling errors (Langefors and Kihlström, The Modern Technique of Rock Blasting, 1978), the
 * powder factor of a round, the peak particle velocity of the ground at a scaled distance by the US Bureau of Mines'
 * square-root law (USBM RI 8507, Siskind et al. 1980), and the vibration young concrete takes by its age (Hulshizer and
 * Desai 1984).
 */
public final class Blasting {
    private Blasting() {}

    /** A typical site law's constants for PPV = K (D / √W)^(−β): K (mm/s) and β (USBM's mean for many sites). */
    public static final double K_MM_S = 1140, BETA = 1.6;

    /**
     * The largest burden (m): B_max = (d / 33) √(P s / (c̄ f (E/B))), d the hole's diameter (mm), P the packing degree
     * (kg of explosive a litre of hole), s its weight strength against LFB dynamite, c̄ the rock constant (0.4 typical;
     * + 0.05 for burdens from 1.4 to 15 m), f the fixation (1 a vertical hole, 0.9 at 3:1, 0.85 at 2:1), E/B the
     * spacing to burden ratio (1.25 usual).
     */
    public static double maxBurdenM(double holeMm, double packingKgPerL, double weightStrength, double rockConstant, double fixation, double spacingRatio) {
        return holeMm / 33 * Math.sqrt(packingKgPerL * weightStrength / (rockConstant * fixation * spacingRatio));
    }

    /** The practical burden (m): the largest less the drilling's errors, 0.05 m for the collar and 3 cm a metre of hole. */
    public static double practicalBurdenM(double maxBurdenM, double holeDepthM) { return Math.max(0, maxBurdenM - 0.05 - 0.03 * holeDepthM); }

    /** A round's powder factor (kg of explosive a cubic metre of rock broken). */
    public static double powderFactor(double chargeKg, double faceAreaM2, double pullM) { return chargeKg / (faceAreaM2 * pullM); }

    /** A rough rule for a tunnel round's specific charge (kg/m³) by its face's area: 14 / A + 0.8, more in a small face. */
    public static double tunnelSpecificCharge(double faceAreaM2) { return 14 / faceAreaM2 + 0.8; }

    /** The scaled distance D / √W (m / kg^½): the distance (m) over the root of the charge a delay (kg). */
    public static double scaledDistance(double distanceM, double chargePerDelayKg) { return distanceM / Math.sqrt(Math.max(chargePerDelayKg, 1e-9)); }

    /** The peak particle velocity (mm/s) at a distance from a charge a delay, by the site law K (D / √W)^(−β). */
    public static double ppvMmS(double distanceM, double chargePerDelayKg, double k, double beta) {
        return k * Math.pow(Math.max(scaledDistance(distanceM, chargePerDelayKg), 0.1), -beta);
    }

    /** The peak particle velocity (mm/s) by the typical site law. */
    public static double ppvMmS(double distanceM, double chargePerDelayKg) { return ppvMmS(distanceM, chargePerDelayKg, K_MM_S, BETA); }

    /** The largest charge a delay (kg) that keeps a place at a distance under a PPV (mm/s), by a site law. */
    public static double maxChargeKg(double distanceM, double ppvLimitMmS, double k, double beta) {
        double sd = Math.pow(ppvLimitMmS / k, -1 / beta);
        return (distanceM / sd) * (distanceM / sd);
    }

    /**
     * The PPV (mm/s) concrete takes unharmed by its age (hours since it was poured), Hulshizer and Desai's guide: 102 to
     * 3 h (still plastic), 38 from 3 to 11 h (setting, weakest), 51 to 24 h, 102 to 2 days, 178 to 7 days, 254 after.
     */
    public static double concreteLimitMmS(double ageHours) {
        return ageHours < 3 ? 102 : ageHours < 11 ? 38 : ageHours < 24 ? 51 : ageHours < 48 ? 102 : ageHours < 168 ? 178 : 254;
    }

    /** USBM RI 8507's limit for houses at low frequency (mm/s): 12.7 (0.5 in/s, plaster) below 40 Hz, 50.8 above. */
    public static double houseLimitMmS(double frequencyHz) { return frequencyHz < 40 ? 12.7 : 50.8; }
}
