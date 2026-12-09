package dev.mcmod.aerocore.api.structure;

/**
 * Prestressed concrete (0.48): the force a tendon keeps and the stresses it puts in a beam, EN 1992-1-1 5.10.
 * <ul>
 * <li>Friction (5.10.5.2, 5.45): P(x) = P_max e^(-μ (θ + k x)), θ the tendon's turning (rad) to x, k the unintended
 * angle per metre (0.005–0.01).</li>
 * <li>Elastic shortening of a pretensioned member: Δσ_p = (E_p / E_cm) σ_c at the tendon.</li>
 * <li>Relaxation of a class 2 (low relaxation) strand (3.29): Δσ_pr / σ_pi = 0.66 ρ_1000 e^(9.1 μ) (t / 1000)^(0.75 (1 -
 * μ)) 10⁻⁵, μ = σ_pi / f_pk, ρ_1000 = 2.5 %.</li>
 * <li>Long-term creep, shrinkage and relaxation together (5.46): Δσ = [ε_cs E_p + 0.8 Δσ_pr + (E_p / E_cm) φ σ_c,QP] /
 * [1 + (E_p / E_cm) (A_p / A_c) (1 + A_c z_cp² / I_c) (1 + 0.8 φ)].</li>
 * <li>Fibre stresses (compression positive, the tendon e below the centroid, sagging moment M positive): top P / A - P e
 * / Z_t + M / Z_t, bottom P / A + P e / Z_b - M / Z_b; and Magnel's four limits on e for a prestress at transfer (with
 * the self-weight moment) and in service (a share η of it, with the full moment).</li>
 * </ul>
 */
public final class Prestress {
    private Prestress() {}

    /** A class 2 strand's 1000-hour relaxation (2.5 %). */
    public static final double RHO_1000 = 0.025;

    public static double afterFrictionN(double maxN, double friction, double turnedRad, double wobblePerM, double xM) {
        return maxN * Math.exp(-friction * (turnedRad + wobblePerM * xM));
    }

    public static double elasticShorteningPa(double strandModulusPa, double concreteModulusPa, double concreteStressAtTendonPa) {
        return strandModulusPa / concreteModulusPa * concreteStressAtTendonPa;
    }

    public static double relaxationLossPa(double initialPa, double tensilePa, double hours) {
        double mu = initialPa / tensilePa;
        return initialPa * 0.66 * RHO_1000 * 100 * Math.exp(9.1 * mu) * Math.pow(Math.max(hours, 0) / 1000, 0.75 * (1 - mu)) * 1e-5;
    }

    /**
     * The long-term loss (Pa) of 5.46: shrinkage strain ε_cs (positive), relaxation loss, creep coefficient φ, concrete
     * stress at the tendon under the quasi-permanent loads (compression positive), tendon and concrete areas, the
     * tendon's distance below the centroid and the section's second moment.
     */
    public static double longTermLossPa(double shrinkage, double relaxationPa, double creep, double concreteStressPa, double strandModulusPa,
                                        double concreteModulusPa, double strandAreaM2, double concreteAreaM2, double eccentricityM, double inertiaM4) {
        double n = strandModulusPa / concreteModulusPa;
        double top = shrinkage * strandModulusPa + 0.8 * relaxationPa + n * creep * concreteStressPa;
        double bottom = 1 + n * strandAreaM2 / concreteAreaM2 * (1 + concreteAreaM2 * eccentricityM * eccentricityM / inertiaM4) * (1 + 0.8 * creep);
        return top / bottom;
    }

    /** Top and bottom fibre stresses (Pa, compression positive). */
    public record Fibres(double topPa, double bottomPa) {}

    public static Fibres stresses(double forceN, double eccentricityM, double momentNm, double areaM2, double topModulusM3, double bottomModulusM3) {
        return new Fibres(forceN / areaM2 - forceN * eccentricityM / topModulusM3 + momentNm / topModulusM3,
                forceN / areaM2 + forceN * eccentricityM / bottomModulusM3 - momentNm / bottomModulusM3);
    }

    /** Stress limits (Pa, compression positive; tension limits negative or 0). */
    public record Limits(double transferCompressionPa, double transferTensionPa, double serviceCompressionPa, double serviceTensionPa) {
        /** EN 1992-1-1 5.10.2.2 and 7.2: 0.6 f_ck(t) at transfer, 0.6 f_ck in service (characteristic), no tension in service, -f_ctm at transfer. */
        public static Limits of(Grades.Concrete atTransfer, Grades.Concrete inService) {
            return new Limits(0.6 * atTransfer.characteristicPa(), -atTransfer.tensilePa(), 0.6 * inService.characteristicPa(), 0);
        }
    }

    /**
     * Magnel's range of eccentricity (m) for a prestress at transfer P (N), the service prestress η P, the moments at
     * transfer and in service: {least, greatest}; least &gt; greatest when no tendon position works.
     */
    public static double[] eccentricityRangeM(double transferN, double serviceShare, double transferMomentNm, double serviceMomentNm,
                                              double areaM2, double topModulusM3, double bottomModulusM3, Limits l) {
        double p = transferN, ps = serviceShare * transferN;
        double e1 = (p / areaM2 + transferMomentNm / topModulusM3 - l.transferTensionPa()) * topModulusM3 / p;
        double e2 = (l.transferCompressionPa() - p / areaM2 + transferMomentNm / bottomModulusM3) * bottomModulusM3 / p;
        double e3 = (ps / areaM2 + serviceMomentNm / topModulusM3 - l.serviceCompressionPa()) * topModulusM3 / ps;
        double e4 = (l.serviceTensionPa() - ps / areaM2 + serviceMomentNm / bottomModulusM3) * bottomModulusM3 / ps;
        return new double[]{Math.max(e3, e4), Math.min(e1, e2)};
    }
}
