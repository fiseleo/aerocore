package dev.mcmod.aerocore.api.geotech;

/**
 * A shallow foundation's ultimate bearing capacity and settlement (0.48), q_ult = c N_c s_c d_c + q N_q s_q d_q + ½ γ B'
 * N_γ s_γ d_γ (q the overburden γ D at the base), for a footing B wide and L long (B ≤ L; a strip has L infinite) at
 * depth D in a soil of cohesion c, friction angle φ and unit weight γ (Das, Principles of Foundation Engineering, ch. 3–4).
 * <ul>
 * <li>Terzaghi (1943): N_q = e^(2 (3π/4 - φ/2) tan φ) / (2 cos²(45° + φ/2)), N_c = (N_q - 1) cot φ (5.7 at φ = 0),
 * N_γ ≈ 2 (N_q + 1) tan φ / (1 + 0.4 sin 4φ) (Coduto's fit); square 1.3 c, 0.4 γ B; circle 1.3 c, 0.3 γ B (B the
 * diameter); no depth factors.</li>
 * <li>Meyerhof (1963): N_q = e^(π tan φ) tan²(45° + φ/2) (Prandtl–Reissner), N_c = (N_q - 1) cot φ (π + 2 at φ = 0),
 * N_γ = (N_q - 1) tan 1.4φ; with K_p = tan²(45° + φ/2), s_c = 1 + 0.2 K_p B / L, s_q = s_γ = 1 + 0.1 K_p B / L (φ &gt;
 * 10°, else 1), d_c = 1 + 0.2 sqrt(K_p) D / B, d_q = d_γ = 1 + 0.1 sqrt(K_p) D / B (φ &gt; 10°, else 1).</li>
 * <li>Vesic (1973): the same N_q and N_c, N_γ = 2 (N_q + 1) tan φ; s_c = 1 + (B / L)(N_q / N_c), s_q = 1 + (B / L) tan
 * φ, s_γ = 1 - 0.4 B / L; d_c = 1 + 0.4 D / B, d_q = 1 + 2 tan φ (1 - sin φ)² D / B, d_γ = 1 (D ≤ B).</li>
 * <li>An eccentric load: Meyerhof's effective footing B' = B - 2 e_B, L' = L - 2 e_L, the capacity q_ult(B', L') B' L'.</li>
 * <li>Immediate settlement on an elastic half-space: S = q B (1 - ν²) / E I_f, I_f 0.88 for a rigid square, 1.12 at a
 * flexible square's centre, 2 at a long strip's (Bowles, table 5-2 to 5-4).</li>
 * </ul>
 */
public final class Foundation {
    private Foundation() {}

    public enum Method { TERZAGHI, MEYERHOF, VESIC }

    /** A footing's shape: a strip (L infinite), a rectangle (B by L) or a circle (diameter B). */
    public enum Shape { STRIP, RECTANGLE, CIRCLE }

    public static final double RIGID_SQUARE = 0.88, FLEXIBLE_SQUARE_CENTRE = 1.12, STRIP_CENTRE = 2.0;

    /** The three bearing capacity factors {N_c, N_q, N_γ} by a method at a friction angle (rad). */
    public static double[] factors(Method method, double frictionRad) {
        double phi = frictionRad, t = Math.tan(phi);
        if (method == Method.TERZAGHI) {
            double a = Math.exp((0.75 * Math.PI - phi / 2) * t);
            double nq = a * a / (2 * Math.pow(Math.cos(Math.PI / 4 + phi / 2), 2));
            double nc = phi < 1e-9 ? 1.5 * Math.PI + 1 : (nq - 1) / t;
            double ng = 2 * (nq + 1) * t / (1 + 0.4 * Math.sin(4 * phi));
            return new double[]{nc, nq, ng};
        }
        double nq = Math.exp(Math.PI * t) * Math.pow(Math.tan(Math.PI / 4 + phi / 2), 2);
        double nc = phi < 1e-9 ? Math.PI + 2 : (nq - 1) / t;
        double ng = method == Method.MEYERHOF ? (nq - 1) * Math.tan(1.4 * phi) : 2 * (nq + 1) * t;
        return new double[]{nc, nq, ng};
    }

    /** Ultimate bearing pressure q_ult (Pa) of a footing (B, L in m; L ignored for a strip or circle) at depth D. */
    public static double ultimatePa(Method method, Shape shape, double widthM, double lengthM, double depthM,
                                    double cohesionPa, double frictionRad, double unitWeightNm3) {
        if (!(widthM > 0) || !(depthM >= 0) || !(cohesionPa >= 0) || !(frictionRad >= 0) || !(unitWeightNm3 > 0)) {
            throw new IllegalArgumentException("A footing needs B > 0, D >= 0, c >= 0, φ >= 0 and γ > 0");
        }
        double b = widthM, l = shape == Shape.RECTANGLE ? Math.max(lengthM, widthM) : shape == Shape.CIRCLE ? widthM : Double.POSITIVE_INFINITY;
        double ratio = shape == Shape.STRIP ? 0 : b / l;
        double[] n = factors(method, frictionRad);
        double q = unitWeightNm3 * depthM, phi = frictionRad;
        if (method == Method.TERZAGHI) {
            double sc = 1, sg = 0.5;
            if (shape == Shape.RECTANGLE) { sc = 1 + 0.3 * ratio; sg = 0.5 - 0.1 * ratio; }
            if (shape == Shape.CIRCLE) { sc = 1.3; sg = 0.3; }
            return cohesionPa * n[0] * sc + q * n[1] + sg * unitWeightNm3 * b * n[2];
        }
        double sc, sq, sg, dc, dq, dg, db = Math.min(depthM / b, 1);
        if (method == Method.MEYERHOF) {
            double kp = Math.pow(Math.tan(Math.PI / 4 + phi / 2), 2), big = phi > Math.toRadians(10) ? 1 : 0;
            sc = 1 + 0.2 * kp * ratio; sq = sg = 1 + big * 0.1 * kp * ratio;
            dc = 1 + 0.2 * Math.sqrt(kp) * depthM / b; dq = dg = 1 + big * 0.1 * Math.sqrt(kp) * depthM / b;
        } else {
            sc = 1 + ratio * n[1] / n[0]; sq = 1 + ratio * Math.tan(phi); sg = 1 - 0.4 * ratio;
            dc = 1 + 0.4 * db; dq = 1 + 2 * Math.tan(phi) * Math.pow(1 - Math.sin(phi), 2) * db; dg = 1;
        }
        return cohesionPa * n[0] * sc * dc + q * n[1] * sq * dq + 0.5 * unitWeightNm3 * b * n[2] * sg * dg;
    }

    /**
     * The ultimate load (N) of a rectangular footing under a load with eccentricities e_B and e_L (m) from its centre:
     * q_ult on the effective footing B' = B - 2 e_B, L' = L - 2 e_L, times its area; 0 once the load leaves the footing.
     */
    public static double eccentricUltimateN(Method method, double widthM, double lengthM, double depthM, double eccentricityBM, double eccentricityLM,
                                            double cohesionPa, double frictionRad, double unitWeightNm3) {
        double b = widthM - 2 * Math.abs(eccentricityBM), l = lengthM - 2 * Math.abs(eccentricityLM);
        if (!(b > 0) || !(l > 0)) { return 0; }
        double bb = Math.min(b, l), ll = Math.max(b, l);
        return ultimatePa(method, Shape.RECTANGLE, bb, ll, depthM, cohesionPa, frictionRad, unitWeightNm3) * bb * ll;
    }

    /** Immediate settlement (m): q B (1 - ν²) / E I_f. */
    public static double elasticSettlementM(double pressurePa, double widthM, double modulusPa, double poisson, double influence) {
        return pressurePa * widthM * (1 - poisson * poisson) / modulusPa * influence;
    }

    /** Typical drained Young's modulus of soils (Pa), Bowles table 2-8's middle: soft clay 4, stiff clay 25, loose sand 15, dense sand 60, gravel 120, rock 5000 MPa. */
    public static double typicalModulusPa(dev.mcmod.aerocore.api.earthmoving.Material m) {
        if (m.compressivePa() > 1e6) { return 5e9; }
        double c = m.cohesionPa(), phiDeg = Math.toDegrees(m.frictionRad());
        if (c > 0 && phiDeg < 20) { return c > 40e3 ? 25e6 : 4e6; }
        if (phiDeg >= 40) { return 120e6; }
        return phiDeg >= 35 ? 60e6 : 15e6;
    }
}
