package dev.mcmod.aerocore.api.handling;

import dev.mcmod.aerocore.api.Atmosphere;

/**
 * An overhead travelling (bridge) crane's or gantry's drives (0.47): hoisting power and speed, travel resistance and
 * power, and the hook's sway.
 *
 * <ul>
 * <li>Hoisting: P = m g v / eta (the load and the hook block; m the mass hoisted).</li>
 * <li>Travel: the wheels' rolling resistance w m g (w about 0.005-0.007 for rail wheels on anti-friction bearings,
 *     flange friction included) and the acceleration m a; the motor's power at the end of accelerating is
 *     (m a + w m g) v / eta.</li>
 * <li>Sway: the hook is a pendulum of the rope's length, period 2 pi sqrt(l / g). An acceleration that lasts exactly
 *     one period (or a whole number of them) leaves no swing behind: the swing it excites at the start is cancelled at
 *     the end (the simplest anti-sway shaping).</li>
 * </ul>
 */
public final class OverheadCrane {
    private OverheadCrane() {}

    /** Rolling resistance of rail wheels on anti-friction bearings, flange friction included. */
    public static final double ROLLING_RAIL = 0.006;

    /** Hoisting power (W) for a mass (kg) at a speed (m/s) through drives of an efficiency. */
    public static double hoistPowerW(double massKg, double speedMps, double efficiency) {
        return Check.nonNegative(massKg, "Mass") * Atmosphere.GRAVITY_MPS2 * Check.nonNegative(speedMps, "Speed") / Check.share(efficiency, "Efficiency");
    }

    /** The speed (m/s) a hoist of a power (W) and efficiency lifts a mass (kg) at. */
    public static double hoistSpeedMps(double powerW, double massKg, double efficiency) {
        return Check.nonNegative(powerW, "Power") * Check.share(efficiency, "Efficiency") / (Check.positive(massKg, "Mass") * Atmosphere.GRAVITY_MPS2);
    }

    /** Travel resistance (N) of a mass (kg; the crane or trolley with its load) at a rolling resistance factor. */
    public static double travelResistanceN(double massKg, double rolling) {
        return Check.nonNegative(massKg, "Mass") * Atmosphere.GRAVITY_MPS2 * Check.nonNegative(rolling, "Rolling resistance");
    }

    /** Travel power (W) at the end of accelerating a mass (kg) at an acceleration (m/s^2) to a speed (m/s). */
    public static double travelPowerW(double massKg, double speedMps, double accelMps2, double rolling, double efficiency) {
        double force = Check.nonNegative(massKg, "Mass") * Check.nonNegative(accelMps2, "Acceleration") + travelResistanceN(massKg, rolling);
        return force * Check.nonNegative(speedMps, "Speed") / Check.share(efficiency, "Efficiency");
    }

    /** The hook's swing period (s) on a rope length (m, suspension point to the load's centre of mass). */
    public static double swayPeriodS(double ropeM) {
        return 2 * Math.PI * Math.sqrt(Check.positive(ropeM, "Rope length") / Atmosphere.GRAVITY_MPS2);
    }

    /**
     * The acceleration (m/s^2) that reaches a speed (m/s) in exactly a whole number of swing periods, the fewest whose
     * acceleration is no more than a limit: travel that leaves the hook still.
     */
    public static double swayFreeAccelMps2(double speedMps, double ropeM, double maxAccelMps2) {
        Check.positive(speedMps, "Speed"); Check.positive(maxAccelMps2, "Acceleration");
        double period = swayPeriodS(ropeM);
        int n = Math.max(1, (int) Math.ceil(speedMps / (maxAccelMps2 * period) - 1e-12));
        return speedMps / (n * period);
    }
}
