package dev.mcmod.aerocore.api.road;

/**
 * A road's geometric design controls by AASHTO's Green Book (A Policy on Geometric Design of Highways and Streets, 7th
 * ed. 2018, metric) (0.48): stopping sight distance, the least radius of a curve for its superelevation and side
 * friction, the K values of crest and sag vertical curves, the length of a superelevation runoff, and a spiral's
 * length for comfort. Speeds in km/h, lengths in m, superelevation and grades as fractions (0.06 = 6 %).
 */
public final class GeometricDesign {
    private GeometricDesign() {}

    /** Brake reaction time (s) and deceleration (m/s²) of the stopping sight distance. */
    public static final double REACTION_S = 2.5, DECELERATION = 3.4;
    /** The driver's eye and the object's height for stopping sight on a crest (m). */
    public static final double EYE_M = 1.08, OBJECT_M = 0.60;

    /** Design speeds (km/h) and their side friction factors f_max. */
    private static final double[] SPEEDS = {15, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130};
    private static final double[] SIDE_FRICTION = {0.40, 0.35, 0.28, 0.23, 0.19, 0.17, 0.15, 0.14, 0.13, 0.12, 0.11, 0.09, 0.08};
    /** The maximum relative gradient Δ (%) between the edge of the travelled way and the axis of rotation. */
    private static final double[] GRADIENT_SPEEDS = {20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130};
    private static final double[] RELATIVE_GRADIENT = {0.80, 0.75, 0.70, 0.65, 0.60, 0.55, 0.50, 0.47, 0.44, 0.41, 0.38, 0.35};

    /** Stopping sight distance on the level: brake reaction plus braking, 0.278 V t + 0.039 V² / a. */
    public static double stoppingSightDistanceM(double speedKmh) {
        return 0.278 * speedKmh * REACTION_S + 0.039 * speedKmh * speedKmh / DECELERATION;
    }

    /** Stopping sight distance on a grade (positive uphill): 0.278 V t + V² / (254 (a / 9.81 + G)). */
    public static double stoppingSightDistanceM(double speedKmh, double grade) {
        return 0.278 * speedKmh * REACTION_S + speedKmh * speedKmh / (254 * (DECELERATION / 9.81 + grade));
    }

    /** The side friction factor f_max for a design speed (linear between the tabled speeds). */
    public static double sideFriction(double speedKmh) { return table(SPEEDS, SIDE_FRICTION, speedKmh); }

    /** The least radius for a speed and superelevation: V² / (127 (e + f_max)). */
    public static double minimumRadiusM(double speedKmh, double superelevation) {
        return speedKmh * speedKmh / (127 * (superelevation + sideFriction(speedKmh)));
    }

    /** The highest speed a curve of a radius and superelevation is designed for (km/h): solves V² = 127 R (e + f_max(V)). */
    public static double designSpeedKmh(double radiusM, double superelevation) {
        double lo = SPEEDS[0], hi = SPEEDS[SPEEDS.length - 1];
        if (minimumRadiusM(lo, superelevation) > radiusM) { return Math.sqrt(127 * radiusM * (superelevation + sideFriction(lo))); }
        if (minimumRadiusM(hi, superelevation) <= radiusM) { return hi; }
        for (int i = 0; i < 60; i++) {
            double mid = (lo + hi) / 2;
            if (minimumRadiusM(mid, superelevation) <= radiusM) { lo = mid; } else { hi = mid; }
        }
        return lo;
    }

    /** A crest curve's rate of vertical curvature K = L / A (m per % of grade change) for a sight distance, S < L. */
    public static double crestK(double sightM) {
        double root = Math.sqrt(EYE_M) + Math.sqrt(OBJECT_M);
        return sightM * sightM / (200 * root * root);
    }

    /** A sag curve's K for its headlight sight distance, S < L: S² / (120 + 3.5 S). */
    public static double sagK(double sightM) { return sightM * sightM / (120 + 3.5 * sightM); }

    /** A crest curve's least length (m) for a sight distance and grade change A (%), either case S < L or S > L. */
    public static double crestLengthM(double sightM, double gradeChangePct) {
        double a = Math.abs(gradeChangePct);
        if (a == 0) { return 0; }
        double root = Math.sqrt(EYE_M) + Math.sqrt(OBJECT_M);
        double l = a * crestK(sightM);
        return l >= sightM ? l : Math.max(0, 2 * sightM - 200 * root * root / a);
    }

    /** A sag curve's least length (m) for a headlight sight distance and grade change A (%), S < L or S > L. */
    public static double sagLengthM(double sightM, double gradeChangePct) {
        double a = Math.abs(gradeChangePct);
        if (a == 0) { return 0; }
        double l = a * sagK(sightM);
        return l >= sightM ? l : Math.max(0, 2 * sightM - (120 + 3.5 * sightM) / a);
    }

    /** The maximum relative gradient Δ (%) for a speed. */
    public static double relativeGradientPct(double speedKmh) { return table(GRADIENT_SPEEDS, RELATIVE_GRADIENT, speedKmh); }

    /**
     * A superelevation runoff's length (m): L_r = w n₁ e_d / Δ × b_w, w a lane's width, n₁ the lanes rotated,
     * e_d the design superelevation (%), b_w the adjustment for lanes rotated.
     */
    public static double runoffLengthM(double laneWidthM, double lanesRotated, double superelevation, double speedKmh) {
        double bw = lanesRotated <= 1 ? 1.0 : table(new double[]{1, 1.5, 2, 2.5, 3, 3.5}, new double[]{1.0, 0.83, 0.75, 0.70, 0.67, 0.64}, lanesRotated);
        return laneWidthM * lanesRotated * superelevation * 100 / relativeGradientPct(speedKmh) * bw;
    }

    /** A spiral's length for a comfortable rate of lateral acceleration C (m/s³; 0.3 to 0.9): 0.0214 V³ / (R C). */
    public static double spiralLengthM(double speedKmh, double radiusM, double lateralJerk) {
        return 0.0214 * speedKmh * speedKmh * speedKmh / (radiusM * lateralJerk);
    }

    private static double table(double[] xs, double[] ys, double x) {
        if (x <= xs[0]) { return ys[0]; }
        for (int i = 1; i < xs.length; i++) {
            if (x <= xs[i]) { return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]); }
        }
        return ys[ys.length - 1];
    }
}
