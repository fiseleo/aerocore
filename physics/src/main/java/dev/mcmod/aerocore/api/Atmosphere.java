package dev.mcmod.aerocore.api;

/**
 * Dry standard atmosphere (U.S. Standard Atmosphere 1976 / ISA), geopotential altitude -500..120,000 m
 * (0.28: 20-32 km; 0.45 M7: extended to 120 km thermosphere for near-space & rocket flight, bit-identical <= 32 km).
 * Includes inverse-square planetary gravity and configurable Minecraft-Y to geopotential-altitude scaling.
 */
public final class Atmosphere {
    public static final double GRAVITY_MPS2 = 9.80665;
    /** Mean Earth radius used for inverse-square gravity attenuation, m. */
    public static final double EARTH_RADIUS_M = 6_371_000.0;
    /** Highest supported geopotential altitude (m): lower thermosphere above the 100 km Kármán line. */
    public static final double MAX_ALTITUDE_M = 120_000.0;
    /** Kármán line boundary of outer space, m. */
    public static final double KARMAN_LINE_M = 100_000.0;
    /** Default game-world Y heights above sea level for stratosphere (blue->indigo) and Kármán line (black sky). */
    public static final double DEFAULT_STRATOSPHERE_GAME_Y = 1_200.0;
    public static final double DEFAULT_KARMAN_GAME_Y = 2_400.0;

    private static final double GAS_CONSTANT = 287.05287;
    private static final double LAPSE = -0.0065, UPPER_LAPSE = 0.001;
    // Upper US76 layers above 32 km: (baseAltM, topAltM, lapseKPerM)
    private static final double[][] UPPER_LAYERS = {
            {32_000, 47_000, 0.0028},   // upper stratosphere -> stratopause (270.65 K)
            {47_000, 51_000, 0.0},      // stratopause isothermal
            {51_000, 71_000, -0.0028},  // lower mesosphere (214.65 K)
            {71_000, 86_000, -0.0020},  // upper mesosphere -> mesopause (184.65 K)
            {86_000, 120_000, 0.0040}   // lower thermosphere transition
    };

    private Atmosphere() {}

    public record Sample(double temperatureKelvin, double pressurePa, FluidState fluid) {}

    public static Sample atAltitude(double geopotentialAltitudeM, Vec3d wind) {
        if (!Double.isFinite(geopotentialAltitudeM) || geopotentialAltitudeM < -500 || geopotentialAltitudeM > MAX_ALTITUDE_M) {
            throw new IllegalArgumentException("Geopotential altitude must be in [-500, 120000] m");
        }
        double h = Math.min(geopotentialAltitudeM, 11000);
        double temperature = 288.15 + LAPSE * h;
        double pressure = 101325 * Math.pow(temperature / 288.15, -GRAVITY_MPS2 / (GAS_CONSTANT * LAPSE));
        if (geopotentialAltitudeM > 11000) {
            pressure *= Math.exp(-GRAVITY_MPS2 * (Math.min(geopotentialAltitudeM, 20000) - 11000) / (GAS_CONSTANT * temperature));
        }
        if (geopotentialAltitudeM > 20000) {
            // 20-32 km lower stratosphere warms at 1 K/km (exact pre-0.45 math up to 32 km)
            double t20 = temperature;
            double h32 = Math.min(geopotentialAltitudeM, 32000);
            temperature = t20 + UPPER_LAPSE * (h32 - 20000);
            pressure *= Math.pow(temperature / t20, -GRAVITY_MPS2 / (GAS_CONSTANT * UPPER_LAPSE));
        }
        if (geopotentialAltitudeM > 32000) {
            for (double[] layer : UPPER_LAYERS) {
                double base = layer[0], top = layer[1], lapse = layer[2];
                if (geopotentialAltitudeM <= base) { break; }
                double segTop = Math.min(geopotentialAltitudeM, top);
                double dh = segTop - base;
                if (lapse == 0.0) {
                    pressure *= Math.exp(-GRAVITY_MPS2 * dh / (GAS_CONSTANT * temperature));
                } else {
                    double tBase = temperature;
                    temperature = tBase + lapse * dh;
                    pressure *= Math.pow(temperature / tBase, -GRAVITY_MPS2 / (GAS_CONSTANT * lapse));
                }
            }
        }
        double density = Math.max(1e-9, pressure / (GAS_CONSTANT * temperature));
        double viscosity = 1.458e-6 * Math.pow(temperature, 1.5) / (temperature + 110.4);
        return new Sample(temperature, pressure,
                new FluidState(density, viscosity, Math.sqrt(1.4 * GAS_CONSTANT * temperature), wind));
    }

    /** Inverse-square gravitational acceleration at geometric altitude above sea level (m), clamped safely below ground. */
    public static double gravityAt(double altitudeM) {
        double h = Math.max(0.0, altitudeM);
        double ratio = EARTH_RADIUS_M / (EARTH_RADIUS_M + h);
        return GRAVITY_MPS2 * ratio * ratio;
    }

    /**
     * Maps Minecraft altitude above sea level into effective geopotential altitude [m] for near-space flight:
     * 1:1 up to 300 m (normal aviation), smoothly accelerating above so {@code karmanGameY} (default 2,400 m)
     * reaches the 100 km Kármán line.
     */
    public static double gameAltitudeToGeoM(double gameAltAboveSeaM, double karmanGameY) {
        if (gameAltAboveSeaM <= 300.0) { return Math.clamp(gameAltAboveSeaM, -500.0, 300.0); }
        double span = Math.max(400.0, karmanGameY - 300.0);
        double u = Math.max(0.0, (gameAltAboveSeaM - 300.0) / span);
        // Smooth C1 ramp matching slope 1 at 300 m and hitting 100,000 m at u = 1.
        double geo = 300.0 + span * u + (KARMAN_LINE_M - 300.0 - span) * Math.pow(u, 2.2);
        return Math.clamp(geo, -500.0, MAX_ALTITUDE_M);
    }

    /** Sky blackness factor [0..1]: 0 below 600 m AGL, ramping through indigo stratosphere to 1 at the Kármán line. */
    public static double spaceSkyFactor(double gameAltAboveSeaM, double stratosphereGameY, double karmanGameY) {
        double start = Math.max(350.0, stratosphereGameY * 0.5);
        if (gameAltAboveSeaM <= start) { return 0.0; }
        double end = Math.max(start + 200.0, karmanGameY);
        double u = Math.clamp((gameAltAboveSeaM - start) / (end - start), 0.0, 1.0);
        return u * u * (3.0 - 2.0 * u);
    }
}
