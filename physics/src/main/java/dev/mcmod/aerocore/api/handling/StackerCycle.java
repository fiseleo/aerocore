package dev.mcmod.aerocore.api.handling;

/**
 * Cycle times of a high-bay warehouse's stacker crane (0.47), after FEM 9.851 (performance data of storage and
 * retrieval machines). The crane travels along the aisle and lifts at once, so a trip takes the longer of its travel
 * and lift profiles plus a positioning (fine-approach and settling) time. The input/output point is the aisle's front
 * at the bottom (0, 0).
 *
 * <ul>
 * <li>Single command cycle (store or retrieve one load): the mean of two round trips, to P1 = (L/5, 2H/3) and to
 *     P2 = (2L/3, H/5) and back, each with two load handlings: t = t(P1) + t(P2) + 2 t_fork.</li>
 * <li>Dual command cycle (store one load and retrieve another on one trip): I/O to P1, P1 to P2, P2 back to I/O, four
 *     load handlings: t = t(0, P1) + t(P1, P2) + t(P2, 0) + 4 t_fork.</li>
 * </ul>
 * L is the rack's length and H its height (the reach of the travel and the lift), t_fork one load handling (forks out,
 * lift or lower, forks in).
 */
public final class StackerCycle {
    private StackerCycle() {}

    /** A crane: its travel and lift axes, one load handling (s) and the positioning time added to every trip (s). */
    public record Crane(AxisMove.Axis travel, AxisMove.Axis lift, double forkS, double positioningS) {
        public Crane {
            Check.nonNegative(forkS, "Fork time"); Check.nonNegative(positioningS, "Positioning time");
        }
    }

    /** One trip from a point (along the aisle, up; m) to another: both axes at once, plus positioning, s. */
    public static double tripS(Crane crane, double fromX, double fromY, double toX, double toY) {
        double tx = crane.travel().profile(toX - fromX).durationS(), ty = crane.lift().profile(toY - fromY).durationS();
        return Math.max(tx, ty) + crane.positioningS();
    }

    /** FEM 9.851's single command cycle in a rack of a length and height (m), s. */
    public static double singleCommandS(Crane crane, double lengthM, double heightM) {
        Check.positive(lengthM, "Length"); Check.positive(heightM, "Height");
        double t1 = tripS(crane, 0, 0, lengthM / 5, 2 * heightM / 3), t2 = tripS(crane, 0, 0, 2 * lengthM / 3, heightM / 5);
        return t1 + t2 + 2 * crane.forkS();
    }

    /** FEM 9.851's dual command cycle in a rack of a length and height (m), s. */
    public static double dualCommandS(Crane crane, double lengthM, double heightM) {
        Check.positive(lengthM, "Length"); Check.positive(heightM, "Height");
        double x1 = lengthM / 5, y1 = 2 * heightM / 3, x2 = 2 * lengthM / 3, y2 = heightM / 5;
        return tripS(crane, 0, 0, x1, y1) + tripS(crane, x1, y1, x2, y2) + tripS(crane, x2, y2, 0, 0) + 4 * crane.forkS();
    }

    /** Cycles an hour at a cycle time (s). */
    public static double cyclesPerHour(double cycleS) { return 3600 / Check.positive(cycleS, "Cycle time"); }
}
