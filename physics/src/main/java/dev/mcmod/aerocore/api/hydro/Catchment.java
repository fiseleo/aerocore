package dev.mcmod.aerocore.api.hydro;

/**
 * A catchment's runoff (0.48): the rational method's peak Q = C i A / 3.6, the SCS curve number's runoff depth
 * Q = (P − 0.2 S)² / (P + 0.8 S), S = 25400 / CN − 254 mm (USDA NRCS, National Engineering Handbook part 630 ch. 10),
 * Kirpich's time of concentration, and a linear reservoir's response dQ/dt = (I − Q) / k (Chow, Maidment and Mays,
 * Applied Hydrology, 1988, §5.6, §15.1).
 */
public final class Catchment {
    private Catchment() {}

    /** Rational runoff coefficients: forest, grass, farmland, a town, bare rock. */
    public static final double C_FOREST = 0.15, C_GRASS = 0.3, C_FARMLAND = 0.4, C_TOWN = 0.75, C_ROCK = 0.9;
    /** Curve numbers (hydrologic soil group B, average wetness): forest, grass, farmland, a town, bare rock, snow. */
    public static final double CN_FOREST = 60, CN_GRASS = 69, CN_FARMLAND = 78, CN_TOWN = 85, CN_ROCK = 95, CN_SNOW = 90;

    /** The rational method's peak flow (m³/s) from a runoff coefficient, a rain's intensity (mm/h) and an area (km²). */
    public static double rationalPeakM3s(double runoffC, double intensityMmH, double areaKm2) { return runoffC * intensityMmH * areaKm2 / 3.6; }

    /** The SCS potential retention S (mm) of a curve number. */
    public static double retentionMm(double curveNumber) { return 25400 / Math.max(1, Math.min(100, curveNumber)) - 254; }

    /** The SCS runoff depth (mm) of a storm's rain so far (mm). */
    public static double scsRunoffMm(double rainMm, double curveNumber) {
        double s = retentionMm(curveNumber), ia = 0.2 * s;
        return rainMm <= ia ? 0 : (rainMm - ia) * (rainMm - ia) / (rainMm - ia + s);
    }

    /** The runoff (mm) a step's rain adds, the storm having rained some already (mm). */
    public static double scsRunoffStepMm(double rainBeforeMm, double rainStepMm, double curveNumber) {
        return scsRunoffMm(rainBeforeMm + rainStepMm, curveNumber) - scsRunoffMm(rainBeforeMm, curveNumber);
    }

    /** Kirpich's time of concentration (min): 0.0195 L^0.77 S^−0.385, L the longest flow path (m), S its slope. */
    public static double kirpichMinutes(double lengthM, double slope) { return 0.0195 * Math.pow(lengthM, 0.77) * Math.pow(Math.max(slope, 1e-5), -0.385); }

    /** A linear reservoir's outflow after a step dt (s) with a steady inflow, k its storage constant (s): I + (Q − I) e^(−dt/k). */
    public static double linearReservoir(double outflowM3s, double inflowM3s, double kSeconds, double dt) {
        return inflowM3s + (outflowM3s - inflowM3s) * Math.exp(-dt / Math.max(kSeconds, 1e-9));
    }

    /** A dry-weather base flow (m³/s) from an area (km²) at a yield (L/s a km²; 2–20 temperate, under 1 arid). */
    public static double baseFlowM3s(double areaKm2, double litresPerSecondKm2) { return areaKm2 * litresPerSecondKm2 / 1000; }
}
