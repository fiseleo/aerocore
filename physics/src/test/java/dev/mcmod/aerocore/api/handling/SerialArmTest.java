package dev.mcmod.aerocore.api.handling;

import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.Vec3d;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Random;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** The arm's forward and inverse kinematics agree, its frames have its lengths, and its moves and payloads follow their rules. */
class SerialArmTest {
    /** A 20 kg / 1.65 m class arm (the dimensions of a common one, in this class's conventions). */
    private static final SerialArm.Geometry MID = new SerialArm.Geometry(0.445, 0.15, 0.7, -0.115, 0.795, 0.085);
    private static final SerialArm ARM = new SerialArm(MID, SerialArm.Limits.typical());

    @Test void theHomePoseStandsTheUpperArmUpAndTheForearmForward() {
        SerialArm.Pose home = ARM.forward(new double[6]);
        assertClose(new Vec3d(0.15 + 0.795 + 0.085, 0.445 + 0.7 - 0.115, 0), home.position(), 1e-12);
        assertClose(Vec3d.X, home.xAxis(), 1e-12);
        // joint 1 turns it about the vertical: 90 degrees points it along -z
        SerialArm.Pose turned = ARM.forward(new double[]{Math.PI / 2, 0, 0, 0, 0, 0});
        assertClose(new Vec3d(0, 1.03, -1.03), turned.position(), 1e-12);
        // joint 2 forward and joint 3 down lower the flange
        assertTrue(ARM.forward(new double[]{0, 0.3, 0.4, 0, 0, 0}).position().y() < home.position().y());
    }

    @Test void theFramesHaveTheArmsLengths() {
        double[] q = {0.4, 0.5, -0.3, 1.0, 0.7, -2.0};
        SerialArm.Pose[] f = ARM.frames(q);
        assertEquals(7, f.length);
        assertEquals(0.7, f[3].position().subtract(f[2].position()).length(), 1e-12);
        assertEquals(MID.elbowToWristM(), f[5].position().subtract(f[3].position()).length(), 1e-12);
        assertEquals(0.085, f[6].position().subtract(f[5].position()).length(), 1e-12);
        // the forearm's rolling part lies on the forearm's axis through the wrist centre
        Vec3d axis = f[3].orientation().rotate(Vec3d.X);
        assertClose(f[5].position(), f[4].position().add(axis.scale(0.795)), 1e-12);
        assertClose(f[6].orientation().rotate(Vec3d.X), ARM.forward(q).xAxis(), 1e-12);
    }

    @Test void everyInverseSolutionReachesThePoseAndOneIsTheOriginal() {
        Random random = new Random(47);
        double[] min = ARM.limits().minRad(), max = ARM.limits().maxRad();
        int checked = 0;
        for (int n = 0; n < 2000; n++) {
            double[] q = new double[6];
            for (int i = 0; i < 6; i++) { q[i] = min[i] + random.nextDouble() * (max[i] - min[i]); }
            if (Math.abs(q[4]) < 0.05) { continue; }   // the wrist singularity is tested on its own
            SerialArm.Pose target = ARM.forward(q);
            List<double[]> all = ARM.inverse(target);
            assertFalse(all.isEmpty(), "no solution for a pose the arm reached");
            assertTrue(all.size() <= 8);
            boolean found = false;
            for (double[] s : all) {
                assertPose(target, ARM.forward(s));
                found |= sameAngles(q, s);
            }
            assertTrue(found, "the original angles are among the solutions");
            assertTrue(sameAngles(q, ARM.nearest(target, q).orElseThrow()), "the nearest solution to the original is the original");
            checked++;
        }
        assertTrue(checked > 1500);
    }

    @Test void theWristSingularityTakesTheSplitFromTheHint() {
        double[] q = {0.3, 0.2, -0.4, 1.1, 0, -0.6};
        SerialArm.Pose target = ARM.forward(q);
        double[] s = ARM.nearest(target, q).orElseThrow();
        assertPose(target, ARM.forward(s));
        assertEquals(1.1, s[3], 1e-9);
        assertEquals(-0.6, s[5], 1e-9);
    }

    @Test void outOfReachHasNoSolution() {
        SerialArm.Pose far = new SerialArm.Pose(new Vec3d(3, 1, 0), Orientation.IDENTITY);
        assertTrue(ARM.inverse(far).isEmpty());
        assertTrue(ARM.nearest(far, new double[6]).isEmpty());
        assertEquals(0.15 + 0.7 + MID.elbowToWristM(), ARM.reachM(), 1e-12);
    }

    @Test void jointMovesAndPayloads() {
        double[] from = new double[6], to = {Math.PI / 2, 0.2, 0, 0, 0, 0};
        AxisMove m = ARM.move(from, to);
        double own = MotionProfile.trapezoid(Math.PI / 2, ARM.limits().speedRadPerS()[0], ARM.limits().accelRadPerS2()[0]).durationS();
        assertEquals(own, m.durationS(), 1e-12);
        assertEquals(0.2, m.position(1, m.durationS()), 0);
        assertEquals(20, SerialArm.allowedPayloadKg(20, 0.1, 0.05), 0);
        assertEquals(10, SerialArm.allowedPayloadKg(20, 0.1, 0.2), 1e-12);
    }

    private static boolean sameAngles(double[] a, double[] b) {
        for (int i = 0; i < 6; i++) { if (Math.abs(Math.IEEEremainder(a[i] - b[i], 2 * Math.PI)) > 1e-7) { return false; } }
        return true;
    }

    private static void assertPose(SerialArm.Pose expected, SerialArm.Pose actual) {
        assertClose(expected.position(), actual.position(), 1e-9);
        for (Vec3d axis : new Vec3d[]{Vec3d.X, Vec3d.Y, Vec3d.Z}) {
            assertClose(expected.orientation().rotate(axis), actual.orientation().rotate(axis), 1e-9);
        }
    }

    private static void assertClose(Vec3d expected, Vec3d actual, double tolerance) {
        assertTrue(expected.subtract(actual).length() <= tolerance, "expected " + expected + " but was " + actual);
    }
}
