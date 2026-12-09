package dev.mcmod.aerocore.api.handling;

import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.Vec3d;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Optional;

/**
 * A six-axis industrial robot arm (0.47): the usual layout of a base turning about the vertical, a shoulder and an elbow
 * pitching in the arm's plane and a spherical wrist (three axes meeting at one point). Forward kinematics, the frames
 * of every link (to draw it), the analytic inverse kinematics with all its solutions, joint moves and the payload a
 * wrist can take off its flange.
 *
 * <p>The base frame: x forward (the arm's plane at joint 1 = 0), y up, z = x &times; y. Angles in radians.
 * <ul>
 * <li>Joint 1 turns the arm about y; the arm's plane holds its radial direction (cos q1, 0, -sin q1) and y.</li>
 * <li>The shoulder sits baseHeight up and shoulderOffset out along the radial direction. Joint 2 tilts the upper arm
 *     from the vertical, forward positive; the elbow is upperArm along it.</li>
 * <li>Joint 3 turns the forearm relative to the upper arm: at 0 the forearm points straight forward (horizontal when
 *     the upper arm is upright), positive tilting it down. From the elbow the wrist centre lies forearm along the
 *     forearm's axis and elbowOffset across it (towards the upper arm at 0; real arms often have it negative).</li>
 * <li>Joints 4, 5, 6: roll about the forearm's axis, pitch (positive down, as joint 3), roll about the tool axis. The
 *     flange is wrist from the wrist centre along the tool axis (the flange frame's x).</li>
 * </ul>
 * There is no lateral offset between the shoulder and the wrist (most arms have none).
 *
 * <p>Inverse kinematics: the wrist centre is the flange less wrist along the tool axis; joint 1 points the arm at it
 * (or away from it, reaching over the back: two solutions); the shoulder and elbow are a two-link chain of upperArm and
 * L = hypot(forearm, elbowOffset) (the law of cosines: elbow up or down, two more); the wrist's three angles come
 * from the rotation left over after the forearm's (an x-z-x decomposition, flipped or not: two more). Up to eight
 * solutions; at a wrist singularity (joint 5 = 0, the two rolls on one axis) the split between joints 4 and 6 is taken
 * from a hint.
 */
public final class SerialArm {
    public static final int JOINTS = 6;
    private static final double EPS = 1e-9;

    /** Lengths, m. */
    public record Geometry(double baseHeightM, double shoulderOffsetM, double upperArmM, double elbowOffsetM, double forearmM, double wristM) {
        public Geometry {
            Check.finite(baseHeightM, "Base height"); Check.finite(shoulderOffsetM, "Shoulder offset");
            Check.positive(upperArmM, "Upper arm"); Check.finite(elbowOffsetM, "Elbow offset");
            Check.positive(forearmM, "Forearm"); Check.nonNegative(wristM, "Wrist");
        }

        /** The straight line from the elbow to the wrist centre, m. */
        public double elbowToWristM() { return Math.hypot(forearmM, elbowOffsetM); }
    }

    /** Each joint's range (rad), most speed (rad/s) and acceleration (rad/s^2). */
    public record Limits(double[] minRad, double[] maxRad, double[] speedRadPerS, double[] accelRadPerS2) {
        public Limits {
            if (minRad.length != JOINTS || maxRad.length != JOINTS || speedRadPerS.length != JOINTS || accelRadPerS2.length != JOINTS) {
                throw new IllegalArgumentException("Six joints");
            }
            minRad = minRad.clone(); maxRad = maxRad.clone(); speedRadPerS = speedRadPerS.clone(); accelRadPerS2 = accelRadPerS2.clone();
            for (int i = 0; i < JOINTS; i++) {
                if (!(minRad[i] < maxRad[i])) { throw new IllegalArgumentException("Joint " + (i + 1) + " has no range"); }
                Check.positive(speedRadPerS[i], "Joint speed"); Check.positive(accelRadPerS2[i], "Joint acceleration");
            }
        }

        @Override public double[] minRad() { return minRad.clone(); }
        @Override public double[] maxRad() { return maxRad.clone(); }
        @Override public double[] speedRadPerS() { return speedRadPerS.clone(); }
        @Override public double[] accelRadPerS2() { return accelRadPerS2.clone(); }

        /** Ranges and speeds typical of a mid-sized arm in this class's angle convention (speeds 150-400 deg/s). */
        public static Limits typical() {
            double d = Math.PI / 180;
            return new Limits(new double[]{-180 * d, -90 * d, -150 * d, -360 * d, -125 * d, -360 * d},
                    new double[]{180 * d, 150 * d, 90 * d, 360 * d, 125 * d, 360 * d},
                    new double[]{150 * d, 150 * d, 150 * d, 300 * d, 300 * d, 400 * d},
                    new double[]{450 * d, 450 * d, 450 * d, 900 * d, 900 * d, 1200 * d});
        }

        boolean holds(int joint, double q) { return q >= minRad[joint] - EPS && q <= maxRad[joint] + EPS; }
    }

    /** A position and orientation in the base frame (the orientation maps the frame's axes to the base's). */
    public record Pose(Vec3d position, Orientation orientation) {
        /** The frame's x axis in the base frame (the flange's: the tool axis). */
        public Vec3d xAxis() { return orientation.rotate(Vec3d.X); }
    }

    private final Geometry g;
    private final Limits limits;

    public SerialArm(Geometry geometry, Limits limits) {
        this.g = geometry;
        this.limits = limits;
    }

    public Geometry geometry() { return g; }

    public Limits limits() { return limits; }

    /** The farthest the wrist centre reaches from the base's axis, m. */
    public double reachM() { return Math.abs(g.shoulderOffsetM()) + g.upperArmM() + g.elbowToWristM(); }

    /** The flange's pose at joint angles. */
    public Pose forward(double[] q) { return frames(q)[6]; }

    /**
     * The frame of each link at joint angles (to draw the arm): 0 the base, 1 the turret (joint 1, at the floor), 2 the
     * upper arm (at the shoulder, its axis y), 3 the forearm (at the elbow, its axis x), 4 the forearm's rolling part
     * (on the forearm's axis, abreast of the elbow), 5 the wrist (at the wrist centre), 6 the flange.
     */
    public Pose[] frames(double[] q) {
        check(q);
        double[] r1 = ry(q[0]);
        double[] r2 = mul(r1, rz(-q[1]));
        double[] r3 = mul(r1, rz(-(q[1] + q[2])));
        double[] r4 = mul(r3, rx(q[3]));
        double[] r5 = mul(r4, rz(-q[4]));
        double[] r6 = mul(r5, rx(q[5]));
        Vec3d shoulder = new Vec3d(0, g.baseHeightM(), 0).add(apply(r1, new Vec3d(g.shoulderOffsetM(), 0, 0)));
        Vec3d elbow = shoulder.add(apply(r2, new Vec3d(0, g.upperArmM(), 0)));
        Vec3d axis = elbow.add(apply(r3, new Vec3d(0, g.elbowOffsetM(), 0)));
        Vec3d wrist = elbow.add(apply(r3, new Vec3d(g.forearmM(), g.elbowOffsetM(), 0)));
        Vec3d flange = wrist.add(apply(r6, new Vec3d(g.wristM(), 0, 0)));
        return new Pose[]{new Pose(Vec3d.ZERO, Orientation.IDENTITY), new Pose(Vec3d.ZERO, quaternion(r1)), new Pose(shoulder, quaternion(r2)),
                new Pose(elbow, quaternion(r3)), new Pose(axis, quaternion(r4)), new Pose(wrist, quaternion(r5)), new Pose(flange, quaternion(r6))};
    }

    /** Every set of joint angles within the limits that puts the flange at a pose (none when out of reach). */
    public List<double[]> inverse(Pose flange) { return solve(flange, null); }

    /** The solution nearest (in joint space) to the current angles, which also settle a wrist singularity; empty when out of reach. */
    public Optional<double[]> nearest(Pose flange, double[] current) {
        check(current);
        double[] best = null;
        double bestCost = Double.POSITIVE_INFINITY;
        for (double[] s : solve(flange, current)) {
            double cost = 0;
            for (int i = 0; i < JOINTS; i++) { double d = s[i] - current[i]; cost += d * d / limits.speedRadPerS[i]; }
            if (cost < bestCost) { bestCost = cost; best = s; }
        }
        return Optional.ofNullable(best);
    }

    /** A synchronized joint move (each joint's trapezoid under its limits, the slowest setting the time). */
    public AxisMove move(double[] from, double[] to) {
        check(from); check(to);
        AxisMove.Axis[] axes = new AxisMove.Axis[JOINTS];
        for (int i = 0; i < JOINTS; i++) { axes[i] = AxisMove.Axis.of(limits.speedRadPerS[i], limits.accelRadPerS2[i]); }
        return AxisMove.between(from, to, axes);
    }

    /**
     * The payload (kg) a wrist rated for a mass at a centre-of-gravity offset from the flange takes at another offset:
     * the wrist's torque is the limit, so the rated mass times the rated offset over the actual (no more than rated).
     */
    public static double allowedPayloadKg(double ratedKg, double ratedOffsetM, double offsetM) {
        Check.positive(ratedKg, "Rated payload"); Check.positive(ratedOffsetM, "Rated offset"); Check.nonNegative(offsetM, "Offset");
        return offsetM <= ratedOffsetM ? ratedKg : ratedKg * ratedOffsetM / offsetM;
    }

    private List<double[]> solve(Pose flange, double[] hint) {
        double[] target = matrix(flange.orientation());
        Vec3d tool = apply(target, Vec3d.X);
        Vec3d w = flange.position().subtract(tool.scale(g.wristM()));
        double radial = Math.hypot(w.x(), w.z());
        double facing = radial < EPS ? (hint != null ? hint[0] : 0) : Math.atan2(-w.z(), w.x());
        double l = g.elbowToWristM(), c2 = g.upperArmM(), lean = Math.atan2(g.forearmM(), g.elbowOffsetM());
        List<double[]> out = new ArrayList<>();
        for (int back = 0; back < 2; back++) {
            double q1 = facing + back * Math.PI, r = back == 0 ? radial : -radial;
            double dr = r - g.shoulderOffsetM(), dh = w.y() - g.baseHeightM();
            double cos = (dr * dr + dh * dh - c2 * c2 - l * l) / (2 * c2 * l);
            if (cos > 1 + 1e-9 || cos < -1 - 1e-9) { continue; }
            double delta0 = Math.acos(Math.max(-1, Math.min(1, cos)));
            for (int elbow = 0; elbow < 2; elbow++) {
                double delta = elbow == 0 ? delta0 : -delta0;
                if (elbow == 1 && delta0 < 1e-12) { continue; }
                double q2 = Math.atan2(dr, dh) - Math.atan2(l * Math.sin(delta), c2 + l * Math.cos(delta));
                double q3 = delta - lean;
                double[] r3 = mul(ry(q1), rz(-(q2 + q3)));
                double[] m = mul(transpose(r3), target);
                for (double[] wrist : wrist(m, hint)) { add(out, new double[]{q1, q2, q3, wrist[0], wrist[1], wrist[2]}, hint); }
            }
        }
        return out;
    }

    /** The wrist's angles (roll, pitch, roll) for the rotation left over: M = Rx(a) Rz(-b) Rx(c), both flips. */
    private static List<double[]> wrist(double[] m, double[] hint) {
        double s = Math.hypot(m[3], m[6]);
        if (s > 1e-9) {
            double b = Math.atan2(s, m[0]), a = Math.atan2(-m[6], -m[3]), c = Math.atan2(-m[2], m[1]);
            return List.of(new double[]{a, b, c}, new double[]{a + Math.PI, -b, c + Math.PI});
        }
        double a = hint != null ? hint[3] : 0;
        if (m[0] > 0) { return List.of(new double[]{a, 0, Math.atan2(m[7], m[4]) - a}); }
        return List.of(new double[]{a, Math.PI, Math.atan2(m[7], -m[4]) + a});
    }

    /** Fits each angle into its joint's range (turning it by whole turns, nearest the hint) and keeps the set if all fit. */
    private void add(List<double[]> out, double[] q, double[] hint) {
        double[] fitted = new double[JOINTS];
        for (int i = 0; i < JOINTS; i++) {
            double base = Math.IEEEremainder(q[i], 2 * Math.PI), prefer = hint != null ? hint[i] : 0, best = Double.NaN;
            for (int k = -2; k <= 2; k++) {
                double c = base + k * 2 * Math.PI;
                if (limits.holds(i, c) && (Double.isNaN(best) || Math.abs(c - prefer) < Math.abs(best - prefer))) { best = c; }
            }
            if (Double.isNaN(best)) { return; }
            fitted[i] = Math.max(limits.minRad[i], Math.min(limits.maxRad[i], best));
        }
        for (double[] o : out) { if (same(o, fitted)) { return; } }
        out.add(fitted);
    }

    private static boolean same(double[] a, double[] b) {
        for (int i = 0; i < JOINTS; i++) { if (Math.abs(a[i] - b[i]) > 1e-9) { return false; } }
        return true;
    }

    private static void check(double[] q) {
        if (q == null || q.length != JOINTS) { throw new IllegalArgumentException("Six joint angles"); }
        for (double v : q) { Check.finite(v, "Joint angle"); }
    }

    // 3 x 3 rotation matrices, row-major

    static double[] rx(double t) { double c = Math.cos(t), s = Math.sin(t); return new double[]{1, 0, 0, 0, c, -s, 0, s, c}; }

    static double[] ry(double t) { double c = Math.cos(t), s = Math.sin(t); return new double[]{c, 0, s, 0, 1, 0, -s, 0, c}; }

    static double[] rz(double t) { double c = Math.cos(t), s = Math.sin(t); return new double[]{c, -s, 0, s, c, 0, 0, 0, 1}; }

    static double[] mul(double[] a, double[] b) {
        double[] r = new double[9];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) { r[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j]; }
        }
        return r;
    }

    static double[] transpose(double[] a) { return new double[]{a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]}; }

    static Vec3d apply(double[] m, Vec3d v) {
        return new Vec3d(m[0] * v.x() + m[1] * v.y() + m[2] * v.z(), m[3] * v.x() + m[4] * v.y() + m[5] * v.z(), m[6] * v.x() + m[7] * v.y() + m[8] * v.z());
    }

    static double[] matrix(Orientation q) {
        double w = q.w(), x = q.x(), y = q.y(), z = q.z();
        return new double[]{1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
                2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
                2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)};
    }

    static Orientation quaternion(double[] m) {
        double tr = m[0] + m[4] + m[8];
        if (tr > 0) {
            double s = Math.sqrt(tr + 1) * 2;
            return new Orientation(s / 4, (m[7] - m[5]) / s, (m[2] - m[6]) / s, (m[3] - m[1]) / s);
        }
        if (m[0] > m[4] && m[0] > m[8]) {
            double s = Math.sqrt(1 + m[0] - m[4] - m[8]) * 2;
            return new Orientation((m[7] - m[5]) / s, s / 4, (m[1] + m[3]) / s, (m[2] + m[6]) / s);
        }
        if (m[4] > m[8]) {
            double s = Math.sqrt(1 + m[4] - m[0] - m[8]) * 2;
            return new Orientation((m[2] - m[6]) / s, (m[1] + m[3]) / s, s / 4, (m[5] + m[7]) / s);
        }
        double s = Math.sqrt(1 + m[8] - m[0] - m[4]) * 2;
        return new Orientation((m[3] - m[1]) / s, (m[2] + m[6]) / s, (m[5] + m[7]) / s, s / 4);
    }

    @Override public String toString() { return "SerialArm[" + g + ", reach " + reachM() + " m, limits " + Arrays.toString(limits.maxRad) + "]"; }
}
