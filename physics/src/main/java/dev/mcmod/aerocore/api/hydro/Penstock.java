package dev.mcmod.aerocore.api.hydro;

import dev.mcmod.aerocore.api.power.PipeFlow;

/**
 * A penstock (0.48): its friction loss (PipeFlow's Darcy–Weisbach), the diameter that keeps the loss to a head, the
 * pressure wave's speed in water in an elastic pipe a = √((K/ρ) / (1 + K D / (E e))) (Korteweg), the water hammer of a
 * sudden closure Δh = a Δv / g (Joukowsky) and of a slow one 2 L v / (g T) (Michaud), and the hoop stress
 * ρ g h D / 2e (Wylie and Streeter, Fluid Transients in Systems, 1993, ch. 2–3).
 */
public final class Penstock {
    private Penstock() {}

    public static final double WATER_DENSITY = 1000, WATER_VISCOSITY_PA_S = 1.0e-3, WATER_BULK_PA = 2.2e9, G = OpenChannel.G;
    /** Pipe walls: steel's modulus (Pa); new welded steel's roughness (m). */
    public static final double STEEL_E_PA = 2.1e11, STEEL_ROUGHNESS_M = PipeFlow.STEEL_ROUGHNESS_M;

    /** Its friction and fittings' head loss (m) at a flow. */
    public static double headLossM(double flowM3s, double diameterM, double lengthM, double roughnessM, double fittingsK) {
        return PipeFlow.pressureDropPa(flowM3s, diameterM, lengthM, roughnessM, WATER_DENSITY, WATER_VISCOSITY_PA_S, fittingsK) / (WATER_DENSITY * G);
    }

    /** The smallest diameter (m) whose friction loss at a flow is no more than a head (bisection; the loss falls as it widens). */
    public static double diameterForLossM(double flowM3s, double lengthM, double headLossM, double roughnessM) {
        double lo = 0.02, hi = 30;
        if (headLossM(flowM3s, hi, lengthM, roughnessM, 0) > headLossM) { return hi; }
        for (int i = 0; i < 200 && hi - lo > 1e-9; i++) {
            double mid = 0.5 * (lo + hi);
            if (headLossM(flowM3s, mid, lengthM, roughnessM, 0) > headLossM) { lo = mid; } else { hi = mid; }
        }
        return hi;
    }

    /** The pressure wave's speed (m/s) in a pipe of a diameter, wall and wall modulus. */
    public static double waveSpeedMs(double diameterM, double wallM, double wallModulusPa) {
        return Math.sqrt(WATER_BULK_PA / WATER_DENSITY / (1 + WATER_BULK_PA * diameterM / (wallModulusPa * wallM)));
    }

    /** Joukowsky's head rise (m) of a velocity change (m/s) at a wave speed. */
    public static double joukowskyM(double waveSpeedMs, double velocityChangeMs) { return waveSpeedMs * velocityChangeMs / G; }

    /** The surge (m) of stopping a velocity over a closure time (s): Joukowsky's within the wave's round trip 2L/a, Michaud's beyond. */
    public static double surgeM(double waveSpeedMs, double lengthM, double velocityMs, double closureS) {
        double trip = 2 * lengthM / waveSpeedMs;
        return closureS <= trip ? joukowskyM(waveSpeedMs, velocityMs) : 2 * lengthM * velocityMs / (G * closureS);
    }

    /** The hoop stress (Pa) of a head (m) in a pipe. */
    public static double hoopStressPa(double headM, double diameterM, double wallM) { return WATER_DENSITY * G * headM * diameterM / (2 * wallM); }

    /** The wall (m) that holds a head (m) at an allowed stress (Pa). */
    public static double wallForM(double headM, double diameterM, double allowedPa) { return WATER_DENSITY * G * headM * diameterM / (2 * allowedPa); }
}
