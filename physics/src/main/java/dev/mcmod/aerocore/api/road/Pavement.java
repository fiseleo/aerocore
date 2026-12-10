package dev.mcmod.aerocore.api.road;

/**
 * Pavement design and wear by the AASHTO Guide for Design of Pavement Structures (1993) (0.48): a flexible pavement's
 * structural number SN for its traffic, a rigid pavement's slab thickness, the serviceability a pavement has lost after
 * its traffic so far, and axle loads as equivalent standard axles (ESALs) by the fourth-power law (AASHO Road Test).
 * <p>The design equations are empirical and in US units: SN is in inches of "layer coefficient × thickness", the
 * subgrade's resilient modulus M_R and the concrete's moduli in psi, a slab's thickness D in inches. These methods take
 * SI and convert; W18 is the number of 80 kN (18 kip) single-axle loads.
 */
public final class Pavement {
    private Pavement() {}

    public static final double PSI_PER_MPA = 145.0377, MM_PER_IN = 25.4;
    /** The standard axles (N): single 80 kN; tandem and tridem loads that do about as much harm. */
    public static final double SINGLE_N = 80e3, TANDEM_N = 146e3, TRIDEM_N = 200e3;
    /** Initial serviceability (flexible, rigid) and the terminal 1.5 the equations are written about. */
    public static final double FLEXIBLE_P0 = 4.2, RIGID_P0 = 4.5;

    public enum Axle { SINGLE, TANDEM, TRIDEM }

    /** The standard normal deviate Z_R for a reliability (0.5 to 0.9999): negative above 50 % (Acklam's inverse normal). */
    public static double reliabilityDeviate(double reliability) {
        if (!(reliability > 0 && reliability < 1)) { throw new IllegalArgumentException("A reliability is between 0 and 1"); }
        return -inverseNormal(reliability);
    }

    /** log10 W18 a flexible pavement of structural number SN carries (AASHTO 93 flexible equation). */
    public static double flexibleLogEsals(double sn, double zr, double s0, double serviceabilityLoss, double subgradeMpa) {
        double mr = subgradeMpa * PSI_PER_MPA;
        return zr * s0 + 9.36 * Math.log10(sn + 1) - 0.20
                + Math.log10(serviceabilityLoss / (FLEXIBLE_P0 - 1.5)) / (0.40 + 1094 / Math.pow(sn + 1, 5.19))
                + 2.32 * Math.log10(mr) - 8.07;
    }

    /** The structural number SN a flexible pavement needs for W18 ESALs (bisection on the flexible equation). */
    public static double structuralNumber(double esals, double zr, double s0, double serviceabilityLoss, double subgradeMpa) {
        double target = Math.log10(esals), lo = 0.01, hi = 20;
        for (int i = 0; i < 100; i++) {
            double mid = (lo + hi) / 2;
            if (flexibleLogEsals(mid, zr, s0, serviceabilityLoss, subgradeMpa) < target) { lo = mid; } else { hi = mid; }
        }
        return (lo + hi) / 2;
    }

    /** A layered pavement's SN = Σ aᵢ Dᵢ mᵢ (coefficients per inch, thicknesses in mm, drainage coefficients). */
    public static double structuralNumber(double[] coefficients, double[] thicknessMm, double[] drainage) {
        double sn = 0;
        for (int i = 0; i < coefficients.length; i++) { sn += coefficients[i] * thicknessMm[i] / MM_PER_IN * (drainage == null ? 1 : drainage[i]); }
        return sn;
    }

    /** Typical layer coefficients: hot-mix asphalt surface, crushed-stone base, granular subbase (per inch). */
    public static final double ASPHALT_A = 0.44, BASE_A = 0.14, SUBBASE_A = 0.11;

    /**
     * The serviceability a flexible pavement has lost (ΔPSI) after W ESALs, at 50 % reliability (the equation turned
     * round): how worn it is now. 0 when new; past FLEXIBLE_P0 − 2.5 it is a poor road.
     */
    public static double flexibleServiceabilityLoss(double esals, double sn, double subgradeMpa) {
        if (esals <= 0) { return 0; }
        double mr = subgradeMpa * PSI_PER_MPA;
        double g = (Math.log10(esals) - 9.36 * Math.log10(sn + 1) + 0.20 - 2.32 * Math.log10(mr) + 8.07) * (0.40 + 1094 / Math.pow(sn + 1, 5.19));
        return Math.min(FLEXIBLE_P0 - 1.0, (FLEXIBLE_P0 - 1.5) * Math.pow(10, g));
    }

    /**
     * log10 W18 a jointed concrete slab of thickness D carries (AASHTO 93 rigid equation): its modulus of rupture S'c,
     * elastic modulus E_c (MPa), load transfer J, drainage C_d, the subgrade reaction k (MPa/m), terminal serviceability p_t.
     */
    public static double rigidLogEsals(double thicknessMm, double zr, double s0, double serviceabilityLoss, double terminal,
                                       double ruptureMpa, double modulusMpa, double loadTransfer, double drainage, double subgradeKMpaPerM) {
        double d = thicknessMm / MM_PER_IN, sc = ruptureMpa * PSI_PER_MPA, ec = modulusMpa * PSI_PER_MPA;
        double k = subgradeKMpaPerM * PSI_PER_MPA * 0.0254;   // MPa/m to pci (lb/in³)
        double ratio = sc * drainage * (Math.pow(d, 0.75) - 1.132) / (215.63 * loadTransfer * (Math.pow(d, 0.75) - 18.42 / Math.pow(ec / k, 0.25)));
        return zr * s0 + 7.35 * Math.log10(d + 1) - 0.06
                + Math.log10(serviceabilityLoss / (RIGID_P0 - 1.5)) / (1 + 1.624e7 / Math.pow(d + 1, 8.46))
                + (4.22 - 0.32 * terminal) * Math.log10(ratio);
    }

    /** The slab thickness (mm) a rigid pavement needs for W18 ESALs (bisection on the rigid equation, 100 to 600 mm). */
    public static double slabThicknessMm(double esals, double zr, double s0, double serviceabilityLoss, double terminal,
                                         double ruptureMpa, double modulusMpa, double loadTransfer, double drainage, double subgradeKMpaPerM) {
        double target = Math.log10(esals), lo = 100, hi = 600;
        for (int i = 0; i < 100; i++) {
            double mid = (lo + hi) / 2;
            if (rigidLogEsals(mid, zr, s0, serviceabilityLoss, terminal, ruptureMpa, modulusMpa, loadTransfer, drainage, subgradeKMpaPerM) < target) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        return (lo + hi) / 2;
    }

    /** An axle's ESALs by the fourth-power law: (P / P_standard)⁴ for its kind of axle. */
    public static double esals(double axleLoadN, Axle axle) {
        double standard = switch (axle) { case SINGLE -> SINGLE_N; case TANDEM -> TANDEM_N; case TRIDEM -> TRIDEM_N; };
        double r = axleLoadN / standard;
        return r * r * r * r;
    }

    // Acklam's rational approximation of the inverse standard normal CDF (relative error < 1.15e-9)
    private static double inverseNormal(double p) {
        double[] a = {-3.969683028665376e+01, 2.209460984245205e+02, -2.759285104469687e+02, 1.383577518672690e+02, -3.066479806614716e+01, 2.506628277459239e+00};
        double[] b = {-5.447609879822406e+01, 1.615858368580409e+02, -1.556989798598866e+02, 6.680131188771972e+01, -1.328068155288572e+01};
        double[] c = {-7.784894002430293e-03, -3.223964580411365e-01, -2.400758277161838e+00, -2.549732539343734e+00, 4.374664141464968e+00, 2.938163982698783e+00};
        double[] d = {7.784695709041462e-03, 3.224671290700398e-01, 2.445134137142996e+00, 3.754408661907416e+00};
        double low = 0.02425, high = 1 - low;
        if (p < low) {
            double q = Math.sqrt(-2 * Math.log(p));
            return (((((c[0] * q + c[1]) * q + c[2]) * q + c[3]) * q + c[4]) * q + c[5]) / ((((d[0] * q + d[1]) * q + d[2]) * q + d[3]) * q + 1);
        }
        if (p > high) {
            double q = Math.sqrt(-2 * Math.log(1 - p));
            return -(((((c[0] * q + c[1]) * q + c[2]) * q + c[3]) * q + c[4]) * q + c[5]) / ((((d[0] * q + d[1]) * q + d[2]) * q + d[3]) * q + 1);
        }
        double q = p - 0.5, r = q * q;
        return (((((a[0] * r + a[1]) * r + a[2]) * r + a[3]) * r + a[4]) * r + a[5]) * q / (((((b[0] * r + b[1]) * r + b[2]) * r + b[3]) * r + b[4]) * r + 1);
    }
}
