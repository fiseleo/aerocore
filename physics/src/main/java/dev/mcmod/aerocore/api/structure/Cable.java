package dev.mcmod.aerocore.api.structure;

/**
 * Cables (0.48): suspension main cables, stays and hangers, between level ends a span L apart.
 * <ul>
 * <li>Parabolic (a load w per horizontal metre, a suspension bridge's deck): H = w L² / (8 f) for a mid-span sag f, the
 * end tension sqrt(H² + (w L / 2)²), the length L (1 + 8/3 (f / L)² - 32/5 (f / L)⁴) (series).</li>
 * <li>Catenary (its own weight w per metre of cable): y = a (cosh(x / a) - 1) from the low point, a = H / w; sag
 * a (cosh(L / 2a) - 1), length 2 a sinh(L / 2a), end tension H + w f; H for a sag by Newton's method.</li>
 * <li>A sagging stay's stiffness, Ernst's equivalent modulus E_eq = E / (1 + (γ l)² E / (12 σ³)), γ its weight per
 * volume (N/m³), l its horizontal projection, σ its stress.</li>
 * <li>Irvine's parameter λ² = (w L / H)² L / (H L_e / (E A)), L_e = L (1 + 8 (f / L)²): how far a cable's own sag rather
 * than its stretch sets its stiffness (above 4π² the first symmetric mode passes the antisymmetric).</li>
 * </ul>
 */
public final class Cable {
    private Cable() {}

    public static double parabolicHorizontalN(double loadPerM, double spanM, double sagM) { return loadPerM * spanM * spanM / (8 * sagM); }

    public static double parabolicMaxN(double loadPerM, double spanM, double sagM) {
        double h = parabolicHorizontalN(loadPerM, spanM, sagM), v = loadPerM * spanM / 2;
        return Math.sqrt(h * h + v * v);
    }

    public static double parabolicLengthM(double spanM, double sagM) {
        double r = sagM / spanM;
        return spanM * (1 + 8.0 / 3 * r * r - 32.0 / 5 * r * r * r * r);
    }

    public static double catenarySagM(double weightPerM, double spanM, double horizontalN) {
        double a = horizontalN / weightPerM;
        return a * (Math.cosh(spanM / (2 * a)) - 1);
    }

    public static double catenaryLengthM(double weightPerM, double spanM, double horizontalN) {
        double a = horizontalN / weightPerM;
        return 2 * a * Math.sinh(spanM / (2 * a));
    }

    public static double catenaryMaxN(double weightPerM, double spanM, double horizontalN) {
        return horizontalN + weightPerM * catenarySagM(weightPerM, spanM, horizontalN);
    }

    /** The horizontal tension (N) that gives a catenary a mid-span sag (Newton's method from the parabola's). */
    public static double catenaryHorizontalN(double weightPerM, double spanM, double sagM) {
        if (!(weightPerM > 0) || !(spanM > 0) || !(sagM > 0)) { throw new IllegalArgumentException("Weight, span and sag are positive"); }
        double h = parabolicHorizontalN(weightPerM, spanM, sagM);
        for (int i = 0; i < 100; i++) {
            double f = catenarySagM(weightPerM, spanM, h) - sagM;
            double dh = Math.max(h * 1e-7, 1e-9);
            double slope = (catenarySagM(weightPerM, spanM, h + dh) - catenarySagM(weightPerM, spanM, h - dh)) / (2 * dh);
            double next = h - f / slope;
            if (!(next > 0)) { next = h / 2; }
            if (Math.abs(next - h) <= 1e-13 * h) { return next; }
            h = next;
        }
        return h;
    }

    public static double ernstModulusPa(double modulusPa, double weightPerM3, double horizontalLengthM, double stressPa) {
        double g = weightPerM3 * horizontalLengthM;
        return modulusPa / (1 + g * g * modulusPa / (12 * stressPa * stressPa * stressPa));
    }

    public static double irvineLambda2(double loadPerM, double spanM, double horizontalN, double axialRigidityN) {
        double sag = loadPerM * spanM * spanM / (8 * horizontalN);
        double le = spanM * (1 + 8 * Math.pow(sag / spanM, 2));
        double r = loadPerM * spanM / horizontalN;
        return r * r * spanM / (horizontalN * le / axialRigidityN);
    }
}
