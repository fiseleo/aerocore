package dev.mcmod.aerocore.api.hydro;

/**
 * Spillways and outlets (0.48): an ogee crest's flow by the US Bureau of Reclamation's coefficient (Design of Small Dams,
 * 3rd ed., 1987, §9.13: C₀ = 3.95 ft^½/s, 2.18 m^½/s, at the design head with a deep approach; C rising with the head
 * over the design head roughly as (Hₑ/H_d)^0.12 from 0.2 to 1.33, a fit of its fig. 9-25), the crest's effective length
 * past its piers and abutments, a broad-crested weir (Bos, Discharge Measurement Structures, 1989) and an orifice or a
 * gated conduit.
 */
public final class Weir {
    private Weir() {}

    public static final double G = OpenChannel.G;

    /** An ogee crest's coefficient at its design head (m^½/s). */
    public static final double OGEE_C = 2.18;
    /** A pier's contraction coefficient (round-nosed) and an abutment's (rounded, at 90°). */
    public static final double PIER_K = 0.01, ABUTMENT_K = 0.1;
    /** A broad crest's discharge coefficient (rounded upstream edge). */
    public static final double BROAD_CD = 0.93;
    /** An orifice's discharge coefficient (sharp-edged, a sluice gate in free flow) and a bellmouthed conduit's. */
    public static final double ORIFICE_CD = 0.6, CONDUIT_CD = 0.85;

    /** An ogee crest's coefficient (m^½/s) at a head against its design head. */
    public static double ogeeCoefficient(double headM, double designHeadM) {
        double r = Math.max(0.2, Math.min(1.33, headM / Math.max(designHeadM, 1e-9)));
        return OGEE_C * Math.pow(r, 0.12);
    }

    /** The flow (m³/s) over an ogee crest: Q = C L Hₑ^1.5, Hₑ the head over the crest. */
    public static double ogeeM3s(double effectiveLengthM, double headM, double designHeadM) {
        if (headM <= 0 || effectiveLengthM <= 0) { return 0; }
        return ogeeCoefficient(headM, designHeadM) * effectiveLengthM * Math.pow(headM, 1.5);
    }

    /** A crest's effective length (m): L = L' − 2 (N K_p + K_a) Hₑ, with N piers. */
    public static double effectiveLengthM(double netLengthM, int piers, double pierK, double abutmentK, double headM) {
        return Math.max(0, netLengthM - 2 * (piers * pierK + abutmentK) * Math.max(headM, 0));
    }

    /** The head (m) an ogee crest needs to pass a flow (bisection). */
    public static double ogeeHeadM(double effectiveLengthM, double flowM3s, double designHeadM) {
        if (flowM3s <= 0) { return 0; }
        double hi = 1;
        while (ogeeM3s(effectiveLengthM, hi, designHeadM) < flowM3s && hi < 1e4) { hi *= 2; }
        double lo = 0;
        for (int i = 0; i < 200 && hi - lo > 1e-12 * hi; i++) {
            double mid = 0.5 * (lo + hi);
            if (ogeeM3s(effectiveLengthM, mid, designHeadM) < flowM3s) { lo = mid; } else { hi = mid; }
        }
        return 0.5 * (lo + hi);
    }

    /** A broad-crested weir's flow (m³/s): Q = C_d (2/3) √(2g/3) b H^1.5. */
    public static double broadCrestedM3s(double widthM, double headM, double cd) {
        if (headM <= 0 || widthM <= 0) { return 0; }
        return cd * (2.0 / 3) * Math.sqrt(2 * G / 3) * widthM * Math.pow(headM, 1.5);
    }

    /** An orifice's flow (m³/s): Q = C_d A √(2 g h), h the head over its centre. */
    public static double orificeM3s(double areaM2, double headM, double cd) {
        if (headM <= 0 || areaM2 <= 0) { return 0; }
        return cd * areaM2 * Math.sqrt(2 * G * headM);
    }
}
