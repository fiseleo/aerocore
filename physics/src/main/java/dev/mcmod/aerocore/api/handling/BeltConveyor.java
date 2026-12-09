package dev.mcmod.aerocore.api.handling;

import dev.mcmod.aerocore.api.Atmosphere;

/**
 * A belt conveyor's drive (0.47), after the simplified method of DIN 22101 (and ISO 5048): the peripheral force at the
 * drive pulley and the motor power for it.
 *
 * <p>F_U = C f L g (m'_R + (2 m'_G + m'_L) cos delta) + H g m'_L
 * <ul>
 * <li>f the fictitious friction factor (0.020 for well aligned conveyors in normal service; 0.012-0.016 for very good,
 *     0.023-0.030 for poor conditions or low temperatures), L the length (m, along the belt), H the lift (m),
 *     delta the slope.</li>
 * <li>m'_R the idlers' rotating mass per metre (carrying and return), m'_G the belt's, m'_L the load's (throughput over
 *     speed), kg/m.</li>
 * <li>C the length coefficient for the secondary resistances (feeding, pulleys, scrapers), from DIN 22101's table:
 *     9.0 at 3 m falling to 1.92 at 80 m and 1.09 at 1000 m.</li>
 * </ul>
 * The drive power is F_U v / eta. A unit load (boxes, workpieces) rides the same way: its m'_L is the loads' mass over
 * the belt's length.
 */
public final class BeltConveyor {
    private BeltConveyor() {}

    /** f for well aligned conveyors in normal service. */
    public static final double FRICTION_NORMAL = 0.020;

    private static final double[] LENGTH = {3, 4, 5, 6, 8, 10, 13, 16, 20, 25, 32, 40, 50, 63, 80, 90, 100, 120, 140, 160, 180, 200, 250, 300,
            350, 400, 450, 500, 550, 600, 700, 800, 900, 1000, 1500, 2000, 2500, 5000};
    private static final double[] C = {9.0, 7.6, 6.6, 5.9, 5.1, 4.5, 4.0, 3.6, 3.2, 2.9, 2.6, 2.4, 2.2, 2.0, 1.92, 1.86, 1.78, 1.70, 1.63, 1.56, 1.50,
            1.45, 1.38, 1.31, 1.27, 1.25, 1.22, 1.20, 1.18, 1.17, 1.14, 1.12, 1.10, 1.09, 1.06, 1.05, 1.04, 1.03};

    /** DIN 22101's length coefficient C at a length (m), log-interpolated (9.0 below 3 m, 1.03 past 5 km). */
    public static double lengthCoefficient(double lengthM) {
        Check.positive(lengthM, "Length");
        if (lengthM <= LENGTH[0]) { return C[0]; }
        for (int i = 1; i < LENGTH.length; i++) {
            if (lengthM <= LENGTH[i]) {
                double t = Math.log(lengthM / LENGTH[i - 1]) / Math.log(LENGTH[i] / LENGTH[i - 1]);
                return C[i - 1] + t * (C[i] - C[i - 1]);
            }
        }
        return C[C.length - 1];
    }

    /** The load per metre (kg/m) of a throughput (kg/s) at a belt speed (m/s). */
    public static double loadKgPerM(double throughputKgPerS, double speedMps) {
        return Check.nonNegative(throughputKgPerS, "Throughput") / Check.positive(speedMps, "Speed");
    }

    /**
     * The peripheral force (N) at the drive pulley of a belt of a length (m, along it) and lift (m, negative down)
     * carrying a load per metre, with its belt and idler masses per metre (kg/m) and friction factor f.
     */
    public static double peripheralForceN(double lengthM, double liftM, double loadKgPerM, double beltKgPerM, double idlerKgPerM, double friction) {
        Check.positive(lengthM, "Length"); Check.finite(liftM, "Lift");
        if (Math.abs(liftM) > lengthM) { throw new IllegalArgumentException("The lift cannot exceed the length"); }
        Check.nonNegative(loadKgPerM, "Load"); Check.nonNegative(beltKgPerM, "Belt mass"); Check.nonNegative(idlerKgPerM, "Idler mass");
        Check.positive(friction, "Friction factor");
        double g = Atmosphere.GRAVITY_MPS2, cos = Math.sqrt(1 - (liftM / lengthM) * (liftM / lengthM));
        return lengthCoefficient(lengthM) * friction * lengthM * g * (idlerKgPerM + (2 * beltKgPerM + loadKgPerM) * cos) + liftM * g * loadKgPerM;
    }

    /** The motor power (W) for a peripheral force (N) at a belt speed (m/s) through a drive of an efficiency (no less than 0: a downhill belt brakes). */
    public static double drivePowerW(double forceN, double speedMps, double efficiency) {
        Check.finite(forceN, "Force"); Check.nonNegative(speedMps, "Speed"); Check.share(efficiency, "Efficiency");
        return Math.max(forceN, 0) * speedMps / efficiency;
    }
}
