package dev.mcmod.aerocore.api.structure;

/**
 * A rectangular reinforced concrete section (0.48): width b, height h, tension steel A_s at effective depth d, compression
 * steel A_s2 at depth d2 (0 for none), of a concrete class and a bar grade.
 * <ul>
 * <li>Bending resistance by EN 1992-1-1 6.1 with the rectangular stress block (3.1.7(3)): λ = 0.8, η = 1 (up to
 * C50/60), f_cd = α_cc f_ck / γ_c (α_cc 1.0, γ_c 1.5), f_yd = f_yk / γ_s (γ_s 1.15), ε_cu3 = 3.5 ‰, steel elastic-perfectly
 * plastic (E_s 200 GPa); the neutral axis found by equilibrium with strain compatibility, M_Rd taken about the tension
 * steel.</li>
 * <li>Shear without shear reinforcement, 6.2.2 (6.2.a, b): V_Rd,c = max(C_Rd,c k (100 ρ_l f_ck)^(1/3), v_min) b d,
 * C_Rd,c = 0.18 / γ_c, k = 1 + sqrt(200 / d[mm]) ≤ 2, ρ_l = A_s / (b d) ≤ 0.02, v_min = 0.035 k^1.5 f_ck^0.5.</li>
 * <li>Minimum tension steel, 9.2.1.1: A_s,min = max(0.26 f_ctm / f_yk, 0.0013) b d.</li>
 * <li>ACI 318-19 for comparison: Whitney's block 0.85 f'c over β1 c, β1 = 0.85 - 0.05 (f'c - 28) / 7 within 0.65–0.85,
 * the steel yielding; φ = 0.90 tension-controlled (ε_t ≥ 0.005) down to 0.65 at ε_t = f_y / E_s.</li>
 * <li>Deflection stiffness: gross I_g = b h³ / 12, cracked (transformed, n = E_s / E_cm) I_cr = b c³ / 3 + n A_s (d -
 * c)², and Branson's effective I_e = (M_cr / M_a)³ I_g + (1 - (M_cr / M_a)³) I_cr ≤ I_g, M_cr = f_ctm I_g / (h / 2).</li>
 * </ul>
 */
public record RcSection(double widthM, double heightM, double depthM, double tensionSteelM2, double compressionSteelM2, double compressionDepthM,
                        Grades.Concrete concrete, Grades.Rebar rebar) {
    public static final double GAMMA_C = 1.5, GAMMA_S = 1.15, ALPHA_CC = 1.0, LAMBDA = 0.8, ETA = 1.0;

    public RcSection {
        if (!(widthM > 0) || !(heightM > 0) || !(depthM > 0) || !(depthM <= heightM)) { throw new IllegalArgumentException("A section needs 0 < d <= h and b > 0"); }
        if (!(tensionSteelM2 >= 0) || !(compressionSteelM2 >= 0)) { throw new IllegalArgumentException("Steel areas are not negative"); }
        if (compressionSteelM2 > 0 && !(compressionDepthM > 0 && compressionDepthM < depthM)) { throw new IllegalArgumentException("Compression steel lies between the top and d"); }
        java.util.Objects.requireNonNull(concrete, "concrete"); java.util.Objects.requireNonNull(rebar, "rebar");
    }

    /** Singly reinforced. */
    public static RcSection singly(double widthM, double heightM, double depthM, double steelM2, Grades.Concrete concrete, Grades.Rebar rebar) {
        return new RcSection(widthM, heightM, depthM, steelM2, 0, 0, concrete, rebar);
    }

    public double designConcretePa() { return ALPHA_CC * concrete.characteristicPa() / GAMMA_C; }
    public double designSteelPa() { return rebar.yieldPa() / GAMMA_S; }

    /** The neutral axis depth x (m) at the ultimate moment. */
    public double neutralAxisM() {
        if (tensionSteelM2 == 0) { return 0; }
        double lo = 1e-9, hi = heightM / LAMBDA;
        for (int i = 0; i < 200; i++) {
            double x = 0.5 * (lo + hi);
            if (balance(x) > 0) { hi = x; } else { lo = x; }
        }
        return 0.5 * (lo + hi);
    }

    /** Compression minus tension (N) at a neutral axis depth: rises with x. */
    private double balance(double x) {
        double fc = ETA * designConcretePa() * LAMBDA * x * widthM;
        return fc + compressionSteelM2 * steelStress(x, compressionDepthM) - tensionSteelM2 * -steelStress(x, depthM);
    }

    /** Steel stress (Pa, compression positive) at a depth for a neutral axis x and ε_cu at the top. */
    private double steelStress(double x, double depth) {
        double strain = Grades.CONCRETE_ULTIMATE_STRAIN * (x - depth) / x;
        double s = rebar.modulusPa() * strain, fyd = designSteelPa();
        return Math.max(-fyd, Math.min(fyd, s));
    }

    /** M_Rd (N m). */
    public double momentResistanceNm() {
        if (tensionSteelM2 == 0) { return 0; }
        double x = neutralAxisM();
        double fc = ETA * designConcretePa() * LAMBDA * x * widthM;
        return fc * (depthM - LAMBDA * x / 2) + compressionSteelM2 * steelStress(x, compressionDepthM) * (depthM - compressionDepthM);
    }

    /** Whether the tension steel yields at the ultimate moment (a ductile section). */
    public boolean tensionSteelYields() {
        double x = neutralAxisM();
        return Grades.CONCRETE_ULTIMATE_STRAIN * (depthM - x) / x >= designSteelPa() / rebar.modulusPa();
    }

    /** V_Rd,c (N), no axial force. */
    public double shearResistanceN() {
        double dMm = depthM * 1000, fck = concrete.characteristicPa() / 1e6;
        double k = Math.min(2, 1 + Math.sqrt(200 / dMm));
        double rho = Math.min(0.02, tensionSteelM2 / (widthM * depthM));
        double v = 0.18 / GAMMA_C * k * Math.cbrt(100 * rho * fck);
        double vmin = 0.035 * Math.pow(k, 1.5) * Math.sqrt(fck);
        return Math.max(v, vmin) * 1e6 * widthM * depthM;
    }

    /** A_s,min (m²). */
    public double minimumSteelM2() {
        return Math.max(0.26 * concrete.tensilePa() / rebar.yieldPa(), 0.0013) * widthM * depthM;
    }

    public double grossInertiaM4() { return widthM * Math.pow(heightM, 3) / 12; }

    /** The cracking moment f_ctm I_g / (h / 2) (N m). */
    public double crackingMomentNm() { return concrete.tensilePa() * grossInertiaM4() / (heightM / 2); }

    /** The cracked transformed section's neutral axis depth (m) and second moment (m^4): {c, I_cr}. */
    public double[] cracked() {
        double n = rebar.modulusPa() / concrete.modulusPa();
        double as = tensionSteelM2, as2 = compressionSteelM2, d2 = compressionDepthM;
        // b c² / 2 + (n - 1) A_s2 (c - d2) = n A_s (d - c)
        double qa = widthM / 2, qb = (n - 1) * as2 + n * as, qc = -(n - 1) * as2 * d2 - n * as * depthM;
        double c = (-qb + Math.sqrt(qb * qb - 4 * qa * qc)) / (2 * qa);
        double icr = widthM * c * c * c / 3 + n * as * Math.pow(depthM - c, 2) + (n - 1) * as2 * Math.pow(c - d2, 2);
        return new double[]{c, icr};
    }

    public double crackedInertiaM4() { return cracked()[1]; }

    /** Branson's effective second moment (m^4) under a service moment (N m). */
    public double effectiveInertiaM4(double serviceMomentNm) {
        double ma = Math.abs(serviceMomentNm), mcr = crackingMomentNm(), ig = grossInertiaM4();
        if (ma <= mcr) { return ig; }
        double r = Math.pow(mcr / ma, 3);
        return Math.min(ig, r * ig + (1 - r) * crackedInertiaM4());
    }

    /** ACI 318 nominal moment M_n (N m), singly reinforced with the steel yielding. */
    public double aciNominalMomentNm() {
        double fc = concrete.characteristicPa(), fy = rebar.yieldPa();
        double a = tensionSteelM2 * fy / (0.85 * fc * widthM);
        return tensionSteelM2 * fy * (depthM - a / 2);
    }

    /** ACI 318 φ from the net tensile strain at nominal strength. */
    public double aciPhi() {
        double fcMpa = concrete.characteristicPa() / 1e6;
        double beta1 = Math.max(0.65, Math.min(0.85, 0.85 - 0.05 * (fcMpa - 28) / 7));
        double a = tensionSteelM2 * rebar.yieldPa() / (0.85 * concrete.characteristicPa() * widthM);
        double c = a / beta1, et = 0.003 * (depthM - c) / c, ey = rebar.yieldPa() / rebar.modulusPa();
        if (et >= 0.005) { return 0.90; }
        if (et <= ey) { return 0.65; }
        return 0.65 + 0.25 * (et - ey) / (0.005 - ey);
    }
}
