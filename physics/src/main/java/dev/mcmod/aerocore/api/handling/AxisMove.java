package dev.mcmod.aerocore.api.handling;

import java.util.Arrays;

/**
 * A synchronized move of several axes (0.47): each axis gets its own profile under its own limits, the slowest sets the
 * time, and the others are stretched to it so all start and stop together (what a robot's joints, a gantry's or a
 * stacker crane's travel and lift do). The path between the end points is not a straight line in general: each axis
 * keeps its own profile's shape.
 */
public final class AxisMove {
    /** One axis's limits: speed, acceleration and jerk (0 or infinity: none, a trapezoid), per second. */
    public record Axis(double maxSpeed, double maxAccel, double maxJerk) {
        public Axis {
            Check.positive(maxSpeed, "Speed"); Check.positive(maxAccel, "Acceleration");
            if (!(maxJerk >= 0)) { throw new IllegalArgumentException("Jerk must be non-negative"); }
        }

        /** An axis with no jerk limit. */
        public static Axis of(double maxSpeed, double maxAccel) { return new Axis(maxSpeed, maxAccel, 0); }

        /** This axis's own profile over a signed distance. */
        public MotionProfile profile(double distance) { return MotionProfile.sCurve(distance, maxSpeed, maxAccel, maxJerk); }
    }

    private final MotionProfile[] axes;
    private final double duration;

    private AxisMove(MotionProfile[] own) {
        double longest = 0;
        for (MotionProfile p : own) { longest = Math.max(longest, p.durationS()); }
        duration = longest;
        axes = new MotionProfile[own.length];
        for (int i = 0; i < own.length; i++) { axes[i] = longest > 0 ? own[i].stretchedTo(longest) : own[i]; }
    }

    /** All axes from their positions to others (the same count as the axes), together. */
    public static AxisMove between(double[] from, double[] to, Axis... axes) {
        if (from.length != axes.length || to.length != axes.length) { throw new IllegalArgumentException("One position per axis"); }
        double[] d = new double[axes.length];
        for (int i = 0; i < d.length; i++) { d[i] = Check.finite(to[i], "Position") - Check.finite(from[i], "Position"); }
        return of(d, axes);
    }

    /** All axes over their signed distances, together. */
    public static AxisMove of(double[] distances, Axis... axes) {
        if (distances.length != axes.length || axes.length == 0) { throw new IllegalArgumentException("One distance per axis"); }
        MotionProfile[] own = new MotionProfile[axes.length];
        for (int i = 0; i < axes.length; i++) { own[i] = axes[i].profile(distances[i]); }
        return new AxisMove(own);
    }

    /** How long the move takes, s. */
    public double durationS() { return duration; }

    public int axes() { return axes.length; }

    /** One axis's (stretched) profile. */
    public MotionProfile axis(int i) { return axes[i]; }

    /** One axis's offset from its start at a time. */
    public double position(int axis, double timeS) { return axes[axis].position(timeS); }

    /** Every axis's offset from its start at a time. */
    public double[] positions(double timeS) {
        double[] p = new double[axes.length];
        for (int i = 0; i < p.length; i++) { p[i] = axes[i].position(timeS); }
        return p;
    }

    @Override public String toString() { return "AxisMove[" + duration + " s, " + Arrays.toString(positions(duration)) + "]"; }
}
