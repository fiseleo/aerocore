package dev.mcmod.aerocore.api.geotech;

/**
 * Lateral earth pressure on walls (0.48): retaining walls, abutments, a tunnel portal's wing walls (Das, Principles of
 * Geotechnical Engineering, ch. 13).
 * <ul>
 * <li>At rest, Jaky: K_0 = 1 - sin φ.</li>
 * <li>Rankine (a smooth vertical wall, level backfill): K_a = tan²(45° - φ/2), K_p = tan²(45° + φ/2); with cohesion the
 * active pressure γ z K_a - 2 c sqrt(K_a), a tension crack to z_c = 2 c / (γ sqrt(K_a)), and the thrust over a height H
 * with the crack ignored in tension: ½ γ (H - z_c)² K_a (the soil above z_c pulls on nothing).</li>
 * <li>Coulomb (a wall leaning θ from vertical, wall friction δ, backfill sloping α):
 * K_a = cos²(φ - θ) / (cos²θ cos(δ + θ) [1 + sqrt(sin(φ + δ) sin(φ - α) / (cos(δ + θ) cos(θ - α)))]²).</li>
 * <li>A uniform surcharge q adds q K over the height; water below the backfill's water table pushes with its own
 * γ_w z, the soil there with its submerged weight.</li>
 * </ul>
 */
public final class EarthPressure {
    private EarthPressure() {}

    public static final double WATER_NM3 = 9810;

    public static double atRest(double frictionRad) { return 1 - Math.sin(frictionRad); }
    public static double rankineActive(double frictionRad) { return Math.pow(Math.tan(Math.PI / 4 - frictionRad / 2), 2); }
    public static double rankinePassive(double frictionRad) { return Math.pow(Math.tan(Math.PI / 4 + frictionRad / 2), 2); }

    public static double coulombActive(double frictionRad, double wallFrictionRad, double wallLeanRad, double backfillSlopeRad) {
        double phi = frictionRad, d = wallFrictionRad, th = wallLeanRad, a = backfillSlopeRad;
        if (a > phi) { throw new IllegalArgumentException("A backfill steeper than φ does not stand"); }
        double root = Math.sqrt(Math.sin(phi + d) * Math.sin(phi - a) / (Math.cos(d + th) * Math.cos(th - a)));
        return Math.pow(Math.cos(phi - th), 2) / (Math.pow(Math.cos(th), 2) * Math.cos(d + th) * Math.pow(1 + root, 2));
    }

    /** The tension crack's depth (m) behind a wall in a cohesive soil, Rankine. */
    public static double crackDepthM(double cohesionPa, double frictionRad, double unitWeightNm3) {
        return 2 * cohesionPa / (unitWeightNm3 * Math.sqrt(rankineActive(frictionRad)));
    }

    /** A wall's thrust per metre of its length and where it acts. */
    public record Thrust(double forcePerM, double heightAboveBaseM) {}

    /**
     * The active thrust per metre (N/m) on a wall H high with a coefficient K, soil cohesion c (Rankine's crack), unit
     * weight γ, a surcharge q (Pa) and the water table h_w above the base (0: dry), and its height above the base.
     */
    public static Thrust thrust(double heightM, double coefficient, double cohesionPa, double unitWeightNm3, double surchargePa, double waterM) {
        int n = 400;
        double dz = heightM / n, force = 0, moment = 0, root = Math.sqrt(coefficient);
        double waterTop = heightM - Math.max(0, Math.min(heightM, waterM));
        for (int i = 0; i < n; i++) {
            double z = (i + 0.5) * dz;
            double wet = Math.max(0, z - waterTop);
            double effective = unitWeightNm3 * z - WATER_NM3 * wet + surchargePa;
            double p = Math.max(0, effective * coefficient - 2 * cohesionPa * root) + WATER_NM3 * wet;
            force += p * dz;
            moment += p * dz * (heightM - z);
        }
        return new Thrust(force, force > 0 ? moment / force : 0);
    }
}
