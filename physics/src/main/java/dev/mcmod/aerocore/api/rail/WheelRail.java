package dev.mcmod.aerocore.api.rail;

/**
 * Wheel–rail contact mechanics (0.44, M6):
 * <ul>
 * <li>Simplified <b>Polach / Kalker</b> saturating longitudinal and lateral creep forces (steel-on-steel
 *     dry adhesion {@code mu ≈ 0.35}, wet {@code 0.18}, sanded {@code 0.42}).</li>
 * <li><b>Klingel</b> conical wheelset self-centering wavelength {@code lambda = 2*pi*sqrt(r_0 * s / gamma)}.</li>
 * <li>Flange contact lateral restoring force beyond flangeway clearance ({@code ~8 mm}).</li>
 * <li><b>Nadal (1896) L/V derailment limit</b>: {@code (L/V)_crit = (tan(alpha) - mu) / (1 + mu * tan(alpha))}.</li>
 * </ul>
 */
public final class WheelRail {
    private WheelRail() {}

    public static final double DRY_ADHESION = 0.35;
    public static final double WET_ADHESION = 0.18;
    public static final double SANDED_ADHESION = 0.42;
    /** Typical UIC S1002 wheel flange face angle (degrees). */
    public static final double DEFAULT_FLANGE_ANGLE_DEG = 68.0;
    /** Nominal half-flangeway lateral clearance before hard flange contact (m). */
    public static final double DEFAULT_FLANGE_CLEARANCE_M = 0.008;

    public record ContactForces(double longitudinalN, double lateralN, double flangeN,
                                double lvRatio, double nadalLimit, boolean derailRisk) {}

    /** Nadal (1896) critical single-wheel L/V flange-climb derailment criterion. */
    public static double nadalLimit(double flangeAngleDeg, double frictionMu) {
        double alpha = Math.toRadians(Math.clamp(flangeAngleDeg, 45.0, 82.0));
        double mu = Math.clamp(frictionMu, 0.02, 0.70);
        double t = Math.tan(alpha);
        return (t - mu) / (1.0 + mu * t);
    }

    /** Klingel (1883) kinematic hunting wavelength (m) for wheel radius {@code r0}, gauge {@code gaugeM} and conicity {@code gamma}. */
    public static double klingelWavelengthM(double wheelRadiusM, double gaugeM, double conicity) {
        return 2.0 * Math.PI * Math.sqrt(Math.max(1e-4, wheelRadiusM * (0.5 * gaugeM) / Math.max(1e-3, conicity)));
    }

    /**
     * Simplified Polach creep saturation law producing combined longitudinal traction/braking force and lateral
     * creep force bounded by Coulomb ellipse {@code mu * normalLoadN}, plus flange restoring guidance when
     * {@code |lateralOffsetM| > clearanceM}.
     */
    public static ContactForces forces(double normalLoadN, double wheelSpeedMps, double groundSpeedMps,
                                       double lateralVelMps, double lateralOffsetM, double frictionMu,
                                       double flangeAngleDeg, double flangeStiffnessNPerM, double flangeDampingNsPerM) {
        if (!(normalLoadN > 0)) {
            return new ContactForces(0, 0, 0, 0, nadalLimit(flangeAngleDeg, frictionMu), false);
        }
        double mu = Math.clamp(frictionMu, 0.02, 0.70);
        double vRef = Math.max(0.5, 0.5 * (Math.abs(wheelSpeedMps) + Math.abs(groundSpeedMps)));
        double creepX = (wheelSpeedMps - groundSpeedMps) / vRef;
        double creepY = -lateralVelMps / vRef;
        double creepMag = Math.hypot(creepX, creepY);

        // Polach initial gradient factor (steel-on-steel saturates around 1–2 % creepage)
        double fMax = mu * normalLoadN;
        double eps = creepMag * 120.0; // linear Kalker slope scaled to 1.5 % peak saturation
        double fTotal = fMax * (2.0 / Math.PI) * (eps / (1.0 + eps * eps) + Math.atan(eps));
        double fx = creepMag > 1e-9 ? fTotal * (creepX / creepMag) : 0.0;
        double fyCreep = creepMag > 1e-9 ? fTotal * (creepY / creepMag) : 0.0;

        // Hard flange contact past flangeway clearance
        double flangeN = 0.0;
        double excess = Math.abs(lateralOffsetM) - DEFAULT_FLANGE_CLEARANCE_M;
        if (excess > 0) {
            double sign = -Math.signum(lateralOffsetM);
            flangeN = sign * Math.min(2.2 * normalLoadN, excess * flangeStiffnessNPerM)
                    - lateralVelMps * flangeDampingNsPerM;
        }
        double fy = fyCreep + flangeN;
        double lv = Math.abs(fy) / normalLoadN;
        double limit = nadalLimit(flangeAngleDeg, mu);
        return new ContactForces(fx, fy, flangeN, lv, limit, lv > limit);
    }
}
