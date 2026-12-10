package dev.mcmod.aerocore.api.tunnel;

/**
 * Rock mass classification for tunnels (0.48): Bieniawski's Rock Mass Rating (RMR89; Engineering Rock Mass
 * Classifications, 1989), Barton's Q (NGI 1974), the GSI from RMR89 (Hoek, Kaiser and Bawden 1995), the RMR–Q relation
 * RMR = 9 ln Q + 44, and from the class the stand-up time of an unsupported span and the support Bieniawski gives for a
 * 10 m horseshoe tunnel drilled and blasted.
 */
public final class RockMass {
    private RockMass() {}

    public enum Groundwater { DRY, DAMP, WET, DRIPPING, FLOWING }

    /** How the joints lie to the drive (strike and dip), worse to better for a tunnel. */
    public enum Orientation { VERY_FAVOURABLE, FAVOURABLE, FAIR, UNFAVOURABLE, VERY_UNFAVOURABLE }

    /** The five classes, I very good rock (RMR 81–100) to V very poor (under 21). */
    public enum RockClass { I, II, III, IV, V }

    /** The intact rock's strength rating from its uniaxial compressive strength (MPa). */
    public static int strengthRating(double ucsMpa) {
        return ucsMpa > 250 ? 15 : ucsMpa > 100 ? 12 : ucsMpa > 50 ? 7 : ucsMpa > 25 ? 4 : ucsMpa > 5 ? 2 : ucsMpa >= 1 ? 1 : 0;
    }

    /** The RQD rating (RQD in %). */
    public static int rqdRating(double rqdPct) {
        return rqdPct >= 90 ? 20 : rqdPct >= 75 ? 17 : rqdPct >= 50 ? 13 : rqdPct >= 25 ? 8 : 3;
    }

    /** The joint spacing rating (m). */
    public static int spacingRating(double spacingM) {
        return spacingM > 2 ? 20 : spacingM > 0.6 ? 15 : spacingM > 0.2 ? 10 : spacingM > 0.06 ? 8 : 5;
    }

    /** The groundwater rating. */
    public static int groundwaterRating(Groundwater w) {
        return switch (w) { case DRY -> 15; case DAMP -> 10; case WET -> 7; case DRIPPING -> 4; case FLOWING -> 0; };
    }

    /** The adjustment for joint orientation in a tunnel. */
    public static int orientationAdjustment(Orientation o) {
        return switch (o) { case VERY_FAVOURABLE -> 0; case FAVOURABLE -> -2; case FAIR -> -5; case UNFAVOURABLE -> -10; case VERY_UNFAVOURABLE -> -12; };
    }

    /** RMR89: the five ratings (the joints' condition 0 to 30 given as it is) and the orientation's adjustment, 0 to 100. */
    public static int rmr(double ucsMpa, double rqdPct, double spacingM, int jointConditionRating, Groundwater water, Orientation orientation) {
        int r = strengthRating(ucsMpa) + rqdRating(rqdPct) + spacingRating(spacingM) + Math.clamp(jointConditionRating, 0, 30)
                + groundwaterRating(water) + orientationAdjustment(orientation);
        return Math.clamp(r, 0, 100);
    }

    /** RMR's class. */
    public static RockClass rockClass(double rmr) {
        return rmr > 80 ? RockClass.I : rmr > 60 ? RockClass.II : rmr > 40 ? RockClass.III : rmr > 20 ? RockClass.IV : RockClass.V;
    }

    /** Barton's Q = (RQD / J_n) (J_r / J_a) (J_w / SRF) (RQD at least 10). */
    public static double q(double rqdPct, double jn, double jr, double ja, double jw, double srf) {
        return Math.max(10, rqdPct) / jn * (jr / ja) * (jw / srf);
    }

    /** RMR from Q (Bieniawski 1976): 9 ln Q + 44. */
    public static double rmrFromQ(double q) { return 9 * Math.log(q) + 44; }

    /** Q from RMR: the same relation turned round. */
    public static double qFromRmr(double rmr) { return Math.exp((rmr - 44) / 9); }

    /** The GSI from RMR89 counted dry and with no orientation adjustment (valid above 23): RMR89′ − 5. */
    public static double gsi(double rmrDryUnadjusted) { return Math.max(0, rmrDryUnadjusted - 5); }

    // the stand-up chart's classes: an RMR in each, its unsupported span (m) and how long that stands (hours)
    private static final double[] CHART_RMR = {10, 30, 50, 70, 90};
    private static final double[] CHART_SPAN_M = {1, 2.5, 5, 10, 15};
    private static final double[] CHART_LOG_HOURS = {Math.log10(0.5), Math.log10(10), Math.log10(7 * 24), Math.log10(365 * 24), Math.log10(20 * 365 * 24)};

    /**
     * How long an unsupported span stands (hours), from Bieniawski's classes (V: 30 minutes for 1 m; IV: 10 hours for
     * 2.5 m; III: a week for 5 m; II: a year for 10 m; I: 20 years for 15 m), log-linear between them. A span wider than
     * the class's stands ten times less for each quarter wider (the chart's lines are that steep), and not at all past
     * twice it; a narrower one stands as long as the class's (the chart gives no time past its lines).
     */
    public static double standUpHours(double rmr, double spanM) {
        double hours = Math.pow(10, interp(CHART_RMR, CHART_LOG_HOURS, rmr)), over = spanM / maxSpanM(rmr);
        if (over <= 1) { return hours; }
        return over >= 2 ? 0 : hours * Math.pow(10, -4 * (over - 1));
    }

    /** The span (m) the class's stand-up time is given for. */
    public static double maxSpanM(double rmr) { return interp(CHART_RMR, CHART_SPAN_M, rmr); }

    /** A class's excavation and support for a 10 m horseshoe tunnel (Bieniawski 1989 table): what a drive needs. */
    public record Support(String excavation, double roundM, double boltLengthM, double boltSpacingM, boolean mesh,
                          double crownShotcreteMm, double wallShotcreteMm, double steelSetSpacingM) {}

    public static Support support(RockClass c) {
        return switch (c) {
            case I -> new Support("full face", 3.0, 0, 0, false, 0, 0, 0);
            case II -> new Support("full face", 1.5, 3, 2.5, false, 50, 0, 0);
            case III -> new Support("top heading and bench", 1.5, 4, 1.75, true, 75, 30, 0);
            case IV -> new Support("top heading and bench", 1.0, 4.5, 1.25, true, 125, 100, 1.5);
            case V -> new Support("multiple drifts", 0.75, 5.5, 1.25, true, 175, 150, 0.75);
        };
    }

    private static double interp(double[] xs, double[] ys, double x) {
        if (x <= xs[0]) { return ys[0]; }
        for (int i = 1; i < xs.length; i++) {
            if (x <= xs[i]) { return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]); }
        }
        return ys[ys.length - 1];
    }
}
