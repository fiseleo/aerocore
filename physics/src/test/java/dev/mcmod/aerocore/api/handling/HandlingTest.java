package dev.mcmod.aerocore.api.handling;

import dev.mcmod.aerocore.api.Atmosphere;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** Motion profiles, synchronized moves, stacker crane cycles, belt drives and crane drives against hand calculations. */
class HandlingTest {
    private static final double G = Atmosphere.GRAVITY_MPS2;

    @Test void aTrapezoidAcceleratesCruisesAndBrakes() {
        MotionProfile p = MotionProfile.trapezoid(10, 2, 1);
        // 2 s up to 2 m/s (2 m), 3 s cruising (6 m), 2 s down (2 m)
        assertEquals(7, p.durationS(), 1e-12);
        assertEquals(2, p.position(2), 1e-12);
        assertEquals(8, p.position(5), 1e-12);
        assertEquals(10, p.position(7), 0);
        assertEquals(10, p.position(100), 0);
        assertEquals(0, p.position(-1), 0);
        assertEquals(2, p.velocity(3), 1e-12);
        assertEquals(1, p.acceleration(1), 1e-12);
        assertEquals(-1, p.acceleration(6), 1e-12);
        assertEquals(2, p.peakSpeed(), 1e-12);
        // backwards: the mirror image
        MotionProfile back = MotionProfile.trapezoid(-10, 2, 1);
        assertEquals(-8, back.position(5), 1e-12);
        assertEquals(-2, back.velocity(3), 1e-12);
    }

    @Test void aShortMoveIsATriangle() {
        MotionProfile p = MotionProfile.trapezoid(1, 2, 1);
        assertEquals(2, p.durationS(), 1e-12);
        assertEquals(1, p.peakSpeed(), 1e-12);
        assertEquals(0.5, p.position(1), 1e-12);
        assertEquals(0, MotionProfile.trapezoid(0, 1, 1).durationS(), 0);
        assertThrows(IllegalArgumentException.class, () -> MotionProfile.trapezoid(1, 0, 1));
        assertThrows(IllegalArgumentException.class, () -> MotionProfile.trapezoid(Double.NaN, 1, 1));
    }

    @Test void anSCurveKeepsItsLimitsAndIsSmooth() {
        // v j >= a^2: 0.5 s ramps of the acceleration, 2.5 s to speed (2.5 m), 2.5 s cruising
        MotionProfile p = MotionProfile.sCurve(10, 2, 1, 2);
        assertEquals(7.5, p.durationS(), 1e-12);
        assertEquals(2.5, p.position(2.5), 1e-12);
        assertEquals(5, p.position(3.75), 1e-12);
        assertSmooth(p, 2, 1, 2);
        // shorter and shorter: the ramps meet (first with the acceleration reaching a, then not)
        for (double d : new double[]{4, 2, 1, 0.3, 0.05}) {
            MotionProfile q = MotionProfile.sCurve(d, 2, 1, 2);
            assertSmooth(q, 2, 1, 2);
            assertTrue(q.peakSpeed() < 2, "peak " + q.peakSpeed() + " over " + d);
        }
        // no jerk limit is the trapezoid
        assertEquals(MotionProfile.trapezoid(10, 2, 1).durationS(), MotionProfile.sCurve(10, 2, 1, 0).durationS(), 0);
        // a jerk limit only ever lengthens a move
        assertTrue(MotionProfile.sCurve(3, 2, 1, 5).durationS() > MotionProfile.trapezoid(3, 2, 1).durationS());
    }

    /** Ends at rest exactly at the distance; speed, acceleration and jerk (by differences) within the limits; position continuous. */
    private static void assertSmooth(MotionProfile p, double v, double a, double j) {
        double end = p.durationS(), dt = end / 4000;
        assertEquals(p.distance(), p.position(end), 0);
        assertEquals(p.distance(), p.position(end * (1 - 1e-12)), 1e-9);
        assertEquals(0, p.velocity(end * (1 - 1e-12)), 1e-6);
        double last = 0, lastA = 0;
        for (int i = 1; i <= 4000; i++) {
            double t = i * dt, x = p.position(t), vel = p.velocity(t), acc = p.acceleration(t);
            assertTrue(Math.abs(vel) <= v + 1e-9, "speed " + vel);
            assertTrue(Math.abs(acc) <= a + 1e-9, "acceleration " + acc);
            assertEquals((x - last) / dt, p.velocity(t - dt / 2), 1e-3 * Math.max(1, v));
            if (i > 1 && i < 4000) { assertTrue(Math.abs(acc - lastA) / dt <= j * (1 + 1e-6) + 1e-6, "jerk at " + t); }
            last = x;
            lastA = acc;
        }
    }

    @Test void aStretchedProfileKeepsItsShapeAndEnd() {
        MotionProfile p = MotionProfile.trapezoid(6, 2, 1), slow = p.stretchedTo(10);
        assertEquals(10, slow.durationS(), 1e-12);
        assertEquals(6, slow.position(10), 0);
        assertEquals(p.position(2.5), slow.position(2.5 * 10 / p.durationS()), 1e-12);
        assertEquals(p.peakSpeed() * p.durationS() / 10, slow.peakSpeed(), 1e-12);
        assertThrows(IllegalArgumentException.class, () -> p.stretchedTo(1));
    }

    @Test void axesMoveTogether() {
        AxisMove m = AxisMove.of(new double[]{10, 1, 0}, AxisMove.Axis.of(2, 1), AxisMove.Axis.of(1, 1), AxisMove.Axis.of(1, 1));
        assertEquals(7, m.durationS(), 1e-12);
        double[] end = m.positions(7);
        assertEquals(10, end[0], 0);
        assertEquals(1, end[1], 0);
        assertEquals(0, end[2], 0);
        // the short axis is stretched to the long one: still moving half way through
        assertTrue(m.position(1, 3.5) > 0.4 && m.position(1, 3.5) < 0.6);
        AxisMove between = AxisMove.between(new double[]{1, 1}, new double[]{-1, 4}, AxisMove.Axis.of(1, 1), AxisMove.Axis.of(1, 1));
        assertEquals(MotionProfile.trapezoid(3, 1, 1).durationS(), between.durationS(), 1e-12);
        assertEquals(-2, between.position(0, between.durationS()), 0);
    }

    @Test void stackerCraneCyclesFollowFem9851() {
        StackerCycle.Crane crane = new StackerCycle.Crane(AxisMove.Axis.of(3, 0.5), AxisMove.Axis.of(1, 0.5), 5, 2);
        // P1 (20, 13.33): travel 6 s + 2/3 s + 6 s = 12.67 s, lift 2 + 11.33 + 2 = 15.33 s -> 17.33 s with positioning
        // P2 (66.67, 4): travel 12 + 16.22 = 28.22 s, lift 6 s -> 30.22 s
        double t1 = 2 + 2 + (40.0 / 3 - 2), t2 = 12 + (200.0 / 3 - 18) / 3;
        assertEquals(t1 + 2 + t2 + 2 + 10, StackerCycle.singleCommandS(crane, 100, 20), 1e-9);
        double dual = StackerCycle.dualCommandS(crane, 100, 20);
        assertTrue(dual > StackerCycle.singleCommandS(crane, 100, 20), "a dual cycle is longer than a single one");
        assertTrue(dual < 2 * StackerCycle.singleCommandS(crane, 100, 20), "but shorter than two");
        assertEquals(60, StackerCycle.cyclesPerHour(60), 1e-12);
    }

    @Test void beltDrivesFollowDin22101() {
        assertEquals(9.0, BeltConveyor.lengthCoefficient(1), 0);
        assertEquals(1.92, BeltConveyor.lengthCoefficient(80), 1e-12);
        assertEquals(1.09, BeltConveyor.lengthCoefficient(1000), 1e-12);
        double last = 10;
        for (double l = 2; l < 6000; l *= 1.1) {
            double c = BeltConveyor.lengthCoefficient(l);
            assertTrue(c <= last && c >= 1, "C " + c + " at " + l);
            last = c;
        }
        // 50 m level, 20 kg/m of load, 10 kg/m of belt, 15 kg/m of idlers
        double f = BeltConveyor.peripheralForceN(50, 0, 20, 10, 15, BeltConveyor.FRICTION_NORMAL);
        assertEquals(2.2 * 0.02 * 50 * G * (15 + 40), f, 1e-9);
        // lifting 5 m adds the load's weight up the slope
        double up = BeltConveyor.peripheralForceN(50, 5, 20, 10, 15, BeltConveyor.FRICTION_NORMAL);
        double cos = Math.sqrt(1 - 0.01);
        assertEquals(2.2 * 0.02 * 50 * G * (15 + 40 * cos) + 5 * G * 20, up, 1e-9);
        assertEquals(f * 1.5 / 0.9, BeltConveyor.drivePowerW(f, 1.5, 0.9), 1e-9);
        assertEquals(0, BeltConveyor.drivePowerW(-100, 1, 0.9), 0);
        assertEquals(20, BeltConveyor.loadKgPerM(30, 1.5), 1e-12);
        assertThrows(IllegalArgumentException.class, () -> BeltConveyor.peripheralForceN(5, 6, 1, 1, 1, 0.02));
    }

    @Test void craneDrivesAndSway() {
        // 5 t at 8 m/min through 85 %: 7.7 kW (5 t chain and rope hoists carry 7.5-9 kW motors)
        double p = OverheadCrane.hoistPowerW(5000, 8.0 / 60, 0.85);
        assertEquals(5000 * G * 8.0 / 60 / 0.85, p, 1e-9);
        assertTrue(p > 7e3 && p < 9e3);
        assertEquals(8.0 / 60, OverheadCrane.hoistSpeedMps(p, 5000, 0.85), 1e-12);
        assertEquals(20000 * 0.3 + 20000 * G * 0.006, OverheadCrane.travelPowerW(20000, 1, 0.3, 0.006, 1), 1e-9);
        assertEquals(2 * Math.PI, OverheadCrane.swayPeriodS(G), 1e-12);
        // accelerating over exactly one period leaves the hook still: integrate the linear pendulum
        double rope = 4, a = OverheadCrane.swayFreeAccelMps2(1, rope, 0.5), period = OverheadCrane.swayPeriodS(rope);
        assertEquals(1 / period, a, 1e-12);
        double theta = 0, omega = 0, dt = 1e-5, peak = 0;
        for (double t = 0; t < 3 * period; t += dt) {
            double push = t < period ? a : 0;
            omega += (-G / rope * theta - push / rope) * dt;
            theta += omega * dt;
            if (t < period) { peak = Math.max(peak, Math.abs(theta)); } else { assertTrue(Math.abs(theta) < 0.01 * peak, "residual sway " + theta); }
        }
        // a high speed under a low limit needs two periods
        assertEquals(2 / (2 * period), OverheadCrane.swayFreeAccelMps2(2, rope, 0.3), 1e-12);
    }
}
