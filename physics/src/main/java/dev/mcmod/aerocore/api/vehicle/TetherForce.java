package dev.mcmod.aerocore.api.vehicle;

import dev.mcmod.aerocore.api.Vec3d;

/**
 * 0.45 M4/M5: Viscoelastic one-way tension tether solver (zero compression when slack) shared by
 * off-road self-recovery winches, submarine manipulator tow cables, and vehicle/wreck towing ropes.
 */
public final class TetherForce {
    private TetherForce() {}

    /** Computed tension (N) along the cable and force vector pulling anchor A toward anchor B. */
    public record Result(Vec3d forceOnA, double tensionN, double stretchM, boolean slack, boolean snapped) {
        public static final Result SLACK = new Result(Vec3d.ZERO, 0, 0, true, false);
    }

    /**
     * Evaluates a tension-only Kelvin-Voigt cable between world points {@code a} and {@code b}.
     *
     * @param a            moving attachment point on vehicle A (m)
     * @param velA         velocity of point A (m/s)
     * @param b            world anchor or attachment point on vehicle B (m)
     * @param velB         velocity of point B (m/s)
     * @param restLengthM  current spooled-out cable length (m)
     * @param stiffnessNPerM axial spring stiffness EA/L (N/m)
     * @param dampingNsPerM  axial damping coefficient (N s/m)
     * @param maxTensionN  safe operating tension cap (N)
     * @param breakTensionN ultimate snap threshold (N; {@code <= 0} disables snapping)
     */
    public static Result solve(Vec3d a, Vec3d velA, Vec3d b, Vec3d velB, double restLengthM,
                               double stiffnessNPerM, double dampingNsPerM,
                               double maxTensionN, double breakTensionN) {
        Vec3d delta = b.subtract(a);
        double dist = delta.length();
        double rest = Math.max(0.05, restLengthM);
        if (dist <= rest || dist < 1e-6) { return Result.SLACK; }
        Vec3d dir = delta.scale(1.0 / dist);
        double stretch = dist - rest;
        // Positive relSpeed means endpoints are separating faster.
        double relSpeed = velB.subtract(velA).dot(dir);
        double raw = Math.max(0.0, stiffnessNPerM * stretch + dampingNsPerM * relSpeed);
        boolean snapped = breakTensionN > 0 && raw > breakTensionN;
        double clamped = Math.min(raw, Math.max(0.0, maxTensionN));
        return new Result(dir.scale(clamped), clamped, stretch, clamped <= 1e-6, snapped);
    }
}
