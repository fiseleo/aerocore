package dev.mcmod.aerocore.api.manufacture;

/**
 * Sheet metal forming loads (0.47): what a press must deliver to blank, bend and draw sheet.
 *
 * <ul>
 * <li>Blanking and piercing (Groover eq. 20.3): F = S t L, the shear strength S of the sheet (about 0.7 of its tensile
 *     strength) times its thickness and the cut's length.</li>
 * <li>Bending (Groover eq. 20.11): F = K_bf TS w t^2 / D, K_bf 1.33 for V-bending and 0.33 for edge bending, w the
 *     bend's length and D the die opening.</li>
 * <li>Deep drawing a cup (Groover eq. 20.15): F = pi D_p t TS (D_b / D_p - 0.7), D_p the punch's and D_b the blank's
 *     diameter. A panel is taken as a cup of the same perimeter (pi D_p) and draw ratio.</li>
 * </ul>
 */
public final class SheetForming {
    private SheetForming() {}

    /** Shear strength over tensile strength of sheet metals. */
    public static final double SHEAR_SHARE = 0.7;
    /** K_bf for V-bending and for edge bending. */
    public static final double V_BEND = 1.33, EDGE_BEND = 0.33;

    /** Force (N) to blank or pierce a cut of a length (m) through a thickness (m) of a tensile strength (Pa). */
    public static double blankingForceN(double cutLengthM, double thicknessM, double tensileStrengthPa) {
        positive(cutLengthM, thicknessM, tensileStrengthPa);
        return SHEAR_SHARE * tensileStrengthPa * thicknessM * cutLengthM;
    }

    /** Force (N) to bend a length (m) of a thickness (m) over a die opening (m) with a die factor K_bf. */
    public static double bendingForceN(double dieFactor, double tensileStrengthPa, double lengthM, double thicknessM, double dieOpeningM) {
        positive(dieFactor, tensileStrengthPa, lengthM); positive(thicknessM, dieOpeningM, 1);
        return dieFactor * tensileStrengthPa * lengthM * thicknessM * thicknessM / dieOpeningM;
    }

    /** Force (N) to draw a cup of a punch perimeter (m) from a blank whose diameter is a ratio of the punch's (D_b / D_p). */
    public static double drawingForceN(double punchPerimeterM, double thicknessM, double tensileStrengthPa, double drawRatio) {
        positive(punchPerimeterM, thicknessM, tensileStrengthPa);
        if (!(drawRatio >= 1)) { throw new IllegalArgumentException("The blank cannot be smaller than the punch"); }
        return punchPerimeterM * thicknessM * tensileStrengthPa * Math.max(drawRatio - 0.7, 0);
    }

    private static void positive(double a, double b, double c) {
        if (!(a > 0) || !(b > 0) || !(c > 0) || !Double.isFinite(a + b + c)) { throw new IllegalArgumentException("Dimensions and strengths must be positive"); }
    }
}
