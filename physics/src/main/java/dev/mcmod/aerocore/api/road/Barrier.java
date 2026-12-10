package dev.mcmod.aerocore.api.road;

/**
 * Road restraint systems by EN 1317-2 (0.48): the containment levels and their test impacts (a vehicle's mass, speed and
 * angle), the lateral impact energy ½ m (v sin θ)² a barrier is built to take, the acceleration severity index ASI of an
 * impact and its classes, and the working-width classes for how far a barrier deflects. A barrier takes an impact whose
 * lateral energy is within its level's; well past it the vehicle goes through.
 */
public final class Barrier {
    private Barrier() {}

    /** A test impact: the vehicle's mass (kg), speed (km/h) and angle to the barrier (degrees). */
    public record Impact(String name, double massKg, double speedKmh, double angleDeg) {
        /** Its lateral kinetic energy (J). */
        public double energyJ() { return lateralEnergyJ(massKg, speedKmh / 3.6, Math.toRadians(angleDeg)); }
    }

    /** The containment levels and the impact each is tested with (its heavier test; each also passes TB11 or TB21/22). */
    public enum Level {
        N1(new Impact("TB31", 1500, 80, 20)),
        N2(new Impact("TB32", 1500, 110, 20)),
        H1(new Impact("TB42", 10000, 70, 15)),
        H2(new Impact("TB51", 13000, 70, 20)),
        H3(new Impact("TB61", 16000, 80, 20)),
        H4A(new Impact("TB71", 30000, 65, 20)),
        H4B(new Impact("TB81", 38000, 65, 20));

        public final Impact test;

        Level(Impact test) { this.test = test; }

        /** The lateral energy it is built to contain (J). */
        public double containmentJ() { return test.energyJ(); }
    }

    /** Lateral kinetic energy ½ m (v sin θ)² (J) of a vehicle (kg, m/s) striking at an angle (rad). */
    public static double lateralEnergyJ(double massKg, double speedMs, double angleRad) {
        double vy = speedMs * Math.sin(angleRad);
        return 0.5 * massKg * vy * vy;
    }

    /** How much of a level's containment an impact uses (1: its test impact). */
    public static double usage(Level level, double massKg, double speedMs, double angleRad) {
        return lateralEnergyJ(massKg, speedMs, angleRad) / level.containmentJ();
    }

    /** The working-width classes' upper bounds W1 to W8 (m). */
    public static final double[] WORKING_WIDTH_M = {0.6, 0.8, 1.0, 1.3, 1.7, 2.1, 2.5, 3.5};

    /** The working-width class (1 to 8) of a deflection (m); 9 past W8. */
    public static int workingWidthClass(double workingWidthM) {
        for (int i = 0; i < WORKING_WIDTH_M.length; i++) { if (workingWidthM <= WORKING_WIDTH_M[i]) { return i + 1; } }
        return 9;
    }

    /** The ASI limits of the impact severity classes A, B, C. */
    public static final double ASI_A = 1.0, ASI_B = 1.4, ASI_C = 1.9;

    /**
     * The acceleration severity index of an impact: the largest over time of √((āx/12g)² + (āy/9g)² + (āz/10g)²), each
     * component averaged over a moving 50 ms window (accelerations in m/s², sampled every dt seconds at the vehicle's
     * centre of mass; x forward, y left, z up).
     */
    public static double asi(double[] ax, double[] ay, double[] az, double dtS) {
        int n = ax.length, w = Math.max(1, (int) Math.round(0.05 / dtS));
        if (ay.length != n || az.length != n) { throw new IllegalArgumentException("The three components pair up"); }
        if (n < w) { w = n; }
        double sx = 0, sy = 0, sz = 0, best = 0, g = 9.80665;
        for (int i = 0; i < n; i++) {
            sx += ax[i]; sy += ay[i]; sz += az[i];
            if (i >= w) { sx -= ax[i - w]; sy -= ay[i - w]; sz -= az[i - w]; }
            if (i >= w - 1) {
                double x = sx / w / (12 * g), y = sy / w / (9 * g), z = sz / w / (10 * g);
                best = Math.max(best, Math.sqrt(x * x + y * y + z * z));
            }
        }
        return best;
    }

    /** The impact severity class of an ASI: 'A', 'B', 'C', or '-' past C. */
    public static char severityClass(double asi) {
        return asi <= ASI_A ? 'A' : asi <= ASI_B ? 'B' : asi <= ASI_C ? 'C' : '-';
    }
}
