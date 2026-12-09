package dev.mcmod.aerocore.api.structure;

import dev.mcmod.aerocore.api.frame.FrameMaterial;
import dev.mcmod.aerocore.api.frame.Section;

/**
 * A steel member's resistance by EN 1993-1-1 (0.48), elastic (class 3: no plastic modulus), γ_M0 = γ_M1 = 1.0.
 * <p>Axes are the Section's: z the strong axis of an I (I_z = ∫ y² dA, bending in the up plane), y the weak. EN names
 * them the other way round (y-y strong); the curves below follow its Table 6.2 by the axis meant.
 * <ul>
 * <li>Cross-section (6.2.1(7)): |N| / A + the bending stresses at the farthest corner (Section.bendingPa) against f_y,
 * the bending's yield strength reduced by (1 - ρ), ρ = (2 V / V_pl - 1)², where the shear passes half its resistance
 * (6.2.8).</li>
 * <li>Shear (6.2.6): V_pl = A_v f_y / √3, A_v: a box or rectangular tube A h / (b + h) along its height (A b / (b + h)
 * across), a round tube 2 A / π, an I or channel 0.4 A along its web and 0.6 A across (rolled sections' webs carry
 * 0.3–0.5 A), anything else A / 2.</li>
 * <li>Flexural buckling (6.3.1): χ = 1 / (Φ + sqrt(Φ² - λ̄²)), Φ = 0.5 [1 + α (λ̄ - 0.2) + λ̄²], λ̄ = sqrt(A f_y / N_cr),
 * N_cr = π² E I / (k L)². Curves: hot-finished tubes a; a welded box b; an I a about its strong axis and b about its weak
 * (rolled, h / b &gt; 1.2); a channel or anything else c.</li>
 * <li>Lateral-torsional buckling of an open section (6.3.2.2, general case): M_cr = C1 π² E I_weak / L² sqrt(C_w /
 * I_weak + L² G J / (π² E I_weak)) (doubly symmetric, load at the shear centre, both ends free to turn in plan and to
 * warp), λ̄_LT = sqrt(W f_y / M_cr), χ_LT on curve a (rolled I, h / b ≤ 2), b (h / b &gt; 2), d (a channel). Closed
 * sections do not tip: χ_LT = 1.</li>
 * <li>Compression with bending (6.3.3, Annex B for class 3 with C_m = 1): k_ss = 1 + 0.6 λ̄_s n_s ≤ 1 + 0.6 n_s,
 * k_ww = 1 + 0.6 λ̄_w n_w ≤ 1 + 0.6 n_w, k_sw = k_ww, k_ws = 0.8 k_ss (closed) or 1 - 0.05 λ̄_w n_w / 0.75 ≥ 1 - 0.05
 * n_w / 0.75 (open, torsionally weak), n = N / (χ N_Rk) (s: strong, w: weak); then (6.61) and (6.62).</li>
 * </ul>
 */
public final class MemberCheck {
    private MemberCheck() {}

    public static final double GAMMA_M0 = 1.0, GAMMA_M1 = 1.0;

    /** Buckling curves and their imperfection factor α (EN 1993-1-1 Tables 6.1 and 6.3). */
    public enum Curve {
        A0(0.13), A(0.21), B(0.34), C(0.49), D(0.76);
        public final double alpha;
        Curve(double alpha) { this.alpha = alpha; }
    }

    /** A member's forces in its own axes: axial (N, tension positive), moments about the strong (z) and weak (y) axes, shears along y and z. */
    public record Forces(double axialN, double strongMomentNm, double weakMomentNm, double shearYN, double shearZN) {}

    /** Each check's usage (1 at the resistance) and the reduction factors. */
    public record Result(double crossSection, double shear, double bucklingStrong, double bucklingWeak, double lateralTorsional,
                         double interaction, double chiStrong, double chiWeak, double chiLt) {
        /** The governing usage. */
        public double usage() {
            return Math.max(Math.max(Math.max(crossSection, shear), Math.max(bucklingStrong, bucklingWeak)), Math.max(lateralTorsional, interaction));
        }
    }

    /** The reduction factor χ for a curve and non-dimensional slenderness (1 up to 0.2). */
    public static double chi(Curve curve, double slenderness) {
        if (!(slenderness > 0.2)) { return 1; }
        double phi = 0.5 * (1 + curve.alpha * (slenderness - 0.2) + slenderness * slenderness);
        return Math.min(1, 1 / (phi + Math.sqrt(phi * phi - slenderness * slenderness)));
    }

    /** Euler's critical load π² E I / L² (N) for an effective length. */
    public static double eulerN(double flexuralRigidityNm2, double effectiveLengthM) {
        return Math.PI * Math.PI * flexuralRigidityNm2 / (effectiveLengthM * effectiveLengthM);
    }

    /** The elastic critical moment for lateral-torsional buckling (N m), C1 for the moment's shape (1 uniform, 1.13 a uniform load on a simple span). */
    public static double criticalMomentNm(Section s, FrameMaterial m, double lengthM, double c1) {
        double ei = m.modulusPa() * s.iyM4(), l2 = lengthM * lengthM;
        return c1 * Math.PI * Math.PI * ei / l2 * Math.sqrt(s.warpingM6() / s.iyM4() + l2 * m.shearModulusPa() * s.torsionM4() / (Math.PI * Math.PI * ei));
    }

    /** The shear area (m²) along the section's y (true: up its web) or z. */
    public static double shearAreaM2(Section s, boolean alongY) {
        double a = s.areaM2(), h = 2 * s.outerYM(), b = 2 * s.outerZM();
        return switch (s.kind()) {
            case RECT_TUBE, BOX -> alongY ? a * h / (b + h) : a * b / (b + h);
            case ROUND_TUBE -> 2 * a / Math.PI;
            case I_BEAM, CHANNEL -> alongY ? 0.4 * a : 0.6 * a;
            default -> a / 2;
        };
    }

    private static Curve strongCurve(Section s) {
        return switch (s.kind()) { case RECT_TUBE, ROUND_TUBE, I_BEAM -> Curve.A; case BOX -> Curve.B; default -> Curve.C; };
    }

    private static Curve weakCurve(Section s) {
        return switch (s.kind()) { case RECT_TUBE, ROUND_TUBE -> Curve.A; case BOX, I_BEAM -> Curve.B; default -> Curve.C; };
    }

    /**
     * Checks a member of length L with effective length factors for buckling in the up plane (about the strong axis) and
     * sideways, under its forces, the moment's shape factor C1 for tipping (1 conservative).
     */
    public static Result check(Section s, FrameMaterial m, double lengthM, double effectiveStrong, double effectiveWeak, double c1, Forces f) {
        double fy = m.yieldPa(), a = s.areaM2();
        double vy = shearAreaM2(s, true) * fy / Math.sqrt(3) / GAMMA_M0, vz = shearAreaM2(s, false) * fy / Math.sqrt(3) / GAMMA_M0;
        double shear = Math.max(Math.abs(f.shearYN()) / vy, Math.abs(f.shearZN()) / vz);
        double rho = shear > 0.5 ? Math.pow(2 * shear - 1, 2) : 0;
        double bendYield = fy * Math.max(1 - rho, 1e-6);
        double cross = Math.abs(f.axialN()) / a / (fy / GAMMA_M0) + s.bendingPa(f.weakMomentNm(), f.strongMomentNm()) / (bendYield / GAMMA_M0);
        double nrk = a * fy;
        double ls = effectiveStrong * lengthM, lw = effectiveWeak * lengthM;
        double lamS = Math.sqrt(nrk / eulerN(m.modulusPa() * s.izM4(), ls)), lamW = Math.sqrt(nrk / eulerN(m.modulusPa() * s.iyM4(), lw));
        double chiS = chi(strongCurve(s), lamS), chiW = chi(weakCurve(s), lamW);
        double compression = Math.max(0, -f.axialN());
        double bS = compression / (chiS * nrk / GAMMA_M1), bW = compression / (chiW * nrk / GAMMA_M1);
        // lateral-torsional buckling: open sections only
        double wStrong = s.izM4() / s.outerYM(), wWeak = s.iyM4() / s.outerZM();
        double mS = wStrong * fy, mW = wWeak * fy;
        double chiLt = 1;
        boolean open = !s.closed();
        if (open && s.kind() != dev.mcmod.aerocore.api.frame.Section.Kind.CUSTOM) {
            double mcr = criticalMomentNm(s, m, lengthM, c1);
            double lamLt = Math.sqrt(mS / mcr);
            Curve curve = s.kind() == Section.Kind.CHANNEL ? Curve.D : s.outerYM() / s.outerZM() <= 2 ? Curve.A : Curve.B;
            chiLt = chi(curve, lamLt);
        }
        double ms = Math.abs(f.strongMomentNm()), mw = Math.abs(f.weakMomentNm());
        double lt = ms / (chiLt * mS / GAMMA_M1);
        double interaction;
        if (compression > 0) {
            double nS = bS, nW = bW;
            double kss = Math.min(1 + 0.6 * lamS * nS, 1 + 0.6 * nS), kww = Math.min(1 + 0.6 * lamW * nW, 1 + 0.6 * nW);
            double ksw = kww;
            double kws = open ? Math.max(1 - 0.05 * lamW * nW / 0.75, 1 - 0.05 * nW / 0.75) : 0.8 * kss;
            double e61 = bS + kss * ms / (chiLt * mS / GAMMA_M1) + ksw * mw / (mW / GAMMA_M1);
            double e62 = bW + kws * ms / (chiLt * mS / GAMMA_M1) + kww * mw / (mW / GAMMA_M1);
            interaction = Math.max(e61, e62);
        } else {
            interaction = lt + mw / (mW / GAMMA_M1);
        }
        return new Result(cross, shear, bS, bW, lt, interaction, chiS, chiW, chiLt);
    }
}
