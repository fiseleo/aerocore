package dev.mcmod.aerocore.api.handling;

/**
 * A rest-to-rest move of one axis (0.47): how long it takes and where the axis is at any moment, under a speed and an
 * acceleration limit (a trapezoidal speed profile) and optionally a jerk limit (an S-curve, seven segments of constant
 * jerk). What drives, robots, cranes, stacker cranes and AGVs do between two stops.
 *
 * <ul>
 * <li>Trapezoid: accelerate at a to v, cruise, brake at a. A move shorter than v^2 / a never reaches v: its peak is
 *     sqrt(d a) (a triangle).</li>
 * <li>S-curve: the acceleration itself ramps at the jerk j. Speeding up to v takes v / a + a / j when the ramp reaches
 *     a (v j &gt;= a^2), else 2 sqrt(v / j) with a peak acceleration of sqrt(v j); it covers v times half that time
 *     (the profile is symmetric). A short move lowers the peak speed until the two ramps meet: v^2 / a + v a / j = d,
 *     or v = (d sqrt(j) / 2)^(2/3) when the acceleration never reaches a.</li>
 * </ul>
 * Each segment has a constant jerk, so position, speed and acceleration are exact polynomials (no stepping). A profile
 * can be stretched in time (stretchedTo) so several axes start and stop together: positions follow p(t k), speeds scale
 * by k, accelerations by k^2, jerks by k^3, with k = the profile's own duration over the longer one, so no limit is
 * broken.
 */
public final class MotionProfile {
    private static final double[] NONE = new double[0];

    private final double distance, sign, own, scale, peak;
    /** Per segment (in the positive direction): its duration, the acceleration and jerk it starts with, the position and speed it starts at. */
    private final double[] duration, accel, jerk, startP, startV;

    private MotionProfile(double distance, double[] duration, double[] accel, double[] jerk, double scale) {
        this.distance = distance;
        this.sign = Math.signum(distance);
        this.duration = duration; this.accel = accel; this.jerk = jerk; this.scale = scale;
        int n = duration.length;
        startP = new double[n]; startV = new double[n];
        double p = 0, v = 0, total = 0, top = 0;
        for (int i = 0; i < n; i++) {
            startP[i] = p; startV[i] = v;
            double t = duration[i], a = accel[i], j = jerk[i];
            p += v * t + a * t * t / 2 + j * t * t * t / 6;
            v += a * t + j * t * t / 2;
            top = Math.max(top, v);
            total += t;
        }
        own = total;
        peak = top;
    }

    /** No move at all (a zero distance). */
    public static MotionProfile none() { return new MotionProfile(0, NONE, NONE, NONE, 1); }

    /** A trapezoidal move over a signed distance (m or rad) at most at a speed and an acceleration. */
    public static MotionProfile trapezoid(double distance, double maxSpeed, double maxAccel) {
        Check.finite(distance, "Distance"); Check.positive(maxSpeed, "Speed"); Check.positive(maxAccel, "Acceleration");
        double d = Math.abs(distance);
        if (d == 0) { return none(); }
        double v = maxSpeed;
        if (v * v / maxAccel > d) { v = Math.sqrt(d * maxAccel); }
        double ramp = v / maxAccel, cruise = Math.max(d - v * ramp, 0) / v;
        return new MotionProfile(distance, new double[]{ramp, cruise, ramp}, new double[]{maxAccel, 0, -maxAccel}, new double[]{0, 0, 0}, 1);
    }

    /**
     * An S-curve move over a signed distance at most at a speed, an acceleration and a jerk. A jerk of 0 or infinity
     * means none (the trapezoid).
     */
    public static MotionProfile sCurve(double distance, double maxSpeed, double maxAccel, double maxJerk) {
        if (maxJerk == 0 || maxJerk == Double.POSITIVE_INFINITY) { return trapezoid(distance, maxSpeed, maxAccel); }
        Check.finite(distance, "Distance"); Check.positive(maxSpeed, "Speed"); Check.positive(maxAccel, "Acceleration");
        Check.positive(maxJerk, "Jerk");
        double d = Math.abs(distance), a = maxAccel, j = maxJerk;
        if (d == 0) { return none(); }
        double v = maxSpeed;
        if (2 * rampDistance(v, a, j) > d) {
            // the ramps meet: the highest speed that just fits
            double r = a / j;
            v = a / 2 * (-r + Math.sqrt(r * r + 4 * d / a));
            if (v * j < a * a) { v = Math.pow(d * Math.sqrt(j) / 2, 2.0 / 3.0); }
        }
        double cruise = Math.max(d - 2 * rampDistance(v, a, j), 0) / v;
        double[] t, acc, jk;
        if (v * j >= a * a) {
            double tj = a / j, flat = Math.max(v / a - tj, 0);
            t = new double[]{tj, flat, tj, cruise, tj, flat, tj};
            acc = new double[]{0, a, a, 0, 0, -a, -a};
            jk = new double[]{j, 0, -j, 0, -j, 0, j};
        } else {
            double tj = Math.sqrt(v / j), top = j * tj;
            t = new double[]{tj, tj, cruise, tj, tj};
            acc = new double[]{0, top, 0, 0, -top};
            jk = new double[]{j, -j, 0, -j, j};
        }
        return new MotionProfile(distance, t, acc, jk, 1);
    }

    /** Distance covered speeding up from rest to a speed under an acceleration and jerk limit (half the speed times the time). */
    private static double rampDistance(double v, double a, double j) {
        double time = v * j >= a * a ? v / a + a / j : 2 * Math.sqrt(v / j);
        return v * time / 2;
    }

    /** The signed distance moved. */
    public double distance() { return distance; }

    /** How long the move takes, s. */
    public double durationS() { return own / scale; }

    /** The highest speed reached (positive), per second. */
    public double peakSpeed() { return peak * scale; }

    /**
     * The same move slowed down to take a longer time (s; not shorter than its own), the shape kept: what each axis of
     * a synchronized multi-axis move does.
     */
    public MotionProfile stretchedTo(double durationS) {
        if (own == 0) { return this; }
        Check.positive(durationS, "Duration");
        if (durationS < own * (1 - 1e-12)) { throw new IllegalArgumentException("A profile cannot be made faster than its limits allow"); }
        return new MotionProfile(distance, duration, accel, jerk, own / durationS);
    }

    /** Position (from the start, signed) at a time (s; before 0 the start, after the end the distance). */
    public double position(double timeS) {
        double t = timeS * scale;
        if (!(t > 0)) { return 0; }
        if (t >= own) { return distance; }
        int i = segment(t);
        double tau = t - start(i);
        double p = startP[i] + startV[i] * tau + accel[i] * tau * tau / 2 + jerk[i] * tau * tau * tau / 6;
        return sign * p;
    }

    /** Speed (signed) at a time. */
    public double velocity(double timeS) {
        double t = timeS * scale;
        if (!(t > 0) || t >= own) { return 0; }
        int i = segment(t);
        double tau = t - start(i);
        return sign * (startV[i] + accel[i] * tau + jerk[i] * tau * tau / 2) * scale;
    }

    /** Acceleration (signed) at a time. */
    public double acceleration(double timeS) {
        double t = timeS * scale;
        if (!(t > 0) || t >= own) { return 0; }
        int i = segment(t);
        double tau = t - start(i);
        return sign * (accel[i] + jerk[i] * tau) * scale * scale;
    }

    private int segment(double t) {
        double s = 0;
        for (int i = 0; i < duration.length; i++) {
            s += duration[i];
            if (t < s) { return i; }
        }
        return duration.length - 1;
    }

    private double start(int segment) {
        double s = 0;
        for (int i = 0; i < segment; i++) { s += duration[i]; }
        return s;
    }
}
