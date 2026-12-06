package dev.mcmod.aerocore.api.rail;

/**
 * <b>Westinghouse automatic fail-safe air brake</b> pipe model with finite pressure-wave propagation along a train
 * consist (0.44, M6).
 * <ul>
 * <li>Normal running / released brake pipe: {@code 5.0 bar} (72.5 psi, UIC standard).</li>
 * <li>Full service reduction: {@code 3.5 bar} (ΔP = 1.5 bar → 3.8 bar brake cylinder pressure via 2.53:1 triple-valve ratio).</li>
 * <li>Emergency reduction (or break-in-two parted hose!): {@code 0.0 bar} → instant full auxiliary reservoir equalization
 *     ({@code 4.2 bar}, fail-safe automatic stop!).</li>
 * <li>Finite pneumatic wave propagation speed along consist brake pipe: {@code ~250 m/s} service, {@code ~280 m/s} emergency.</li>
 * </ul>
 */
public final class AirBrake {
    private AirBrake() {}

    public static final double RELEASE_BAR = 5.0;
    public static final double FULL_SERVICE_BAR = 3.5;
    public static final double MAX_CYLINDER_BAR = 4.2;
    public static final double TRIPLE_VALVE_RATIO = 2.53;
    public static final double WAVE_SPEED_MPS = 250.0;
    /** Control channel carrying brake-pipe pressure (bar) along coupled rail consists. */
    public static final String PIPE_CHANNEL = "brake_pipe_bar";

    /** Target locomotive brake-pipe pressure (bar) from normalized brake handle {@code handle01} (0 = release, 1 = full service) &amp; emergency flag. */
    public static double targetPipeBar(double handle01, boolean emergency) {
        if (emergency) { return 0.0; }
        double h = Math.clamp(handle01, 0.0, 1.0);
        return RELEASE_BAR - h * (RELEASE_BAR - FULL_SERVICE_BAR);
    }

    /** Triple-valve steady-state brake cylinder pressure (bar) from local pipe pressure &amp; auxiliary reservoir pressure. */
    public static double cylinderBar(double pipeBar, double auxReservoirBar) {
        double drop = Math.max(0.0, auxReservoirBar - Math.max(0.0, pipeBar));
        if (drop < 0.08) { return 0.0; } // UIC insensitivity deadband
        return Math.min(MAX_CYLINDER_BAR, Math.min(auxReservoirBar, drop * TRIPLE_VALVE_RATIO));
    }

    /** Normalized braking effort {@code [0, 1]} from brake cylinder pressure (bar). */
    public static double brakeFraction(double cylinderBar) {
        return Math.clamp(cylinderBar / MAX_CYLINDER_BAR, 0.0, 1.0);
    }

    /** Advances a discrete multi-car brake pipe array (bar) by {@code dt} s for car spacing {@code carLengthM}. */
    public static void stepConsistPipe(double[] pipeBar, double headTargetBar, double carLengthM, double dt) {
        if (pipeBar == null || pipeBar.length == 0 || !(dt > 0)) { return; }
        double tauHead = headTargetBar < 0.5 ? 0.35 : 0.90;
        pipeBar[0] += (headTargetBar - pipeBar[0]) * Math.min(1.0, dt / tauHead);
        double carDelay = Math.max(0.02, carLengthM / WAVE_SPEED_MPS);
        double alpha = Math.min(1.0, dt / (carDelay * 3.2));
        for (int i = 1; i < pipeBar.length; i++) {
            // Pressure propagates rearwards along the main trainline pipe
            pipeBar[i] += (pipeBar[i - 1] - pipeBar[i]) * alpha;
        }
    }
}
