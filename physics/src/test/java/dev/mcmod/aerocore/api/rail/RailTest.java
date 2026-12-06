package dev.mcmod.aerocore.api.rail;

import dev.mcmod.aerocore.api.Atmosphere;
import dev.mcmod.aerocore.api.FluidState;
import dev.mcmod.aerocore.api.GroundContact;
import dev.mcmod.aerocore.api.InertiaTensor;
import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.RigidBodyState;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.acoustics.RailNoise;
import dev.mcmod.aerocore.api.acoustics.Voice;
import dev.mcmod.aerocore.api.ground.Ground;
import dev.mcmod.aerocore.api.vehicle.Binding;
import dev.mcmod.aerocore.api.vehicle.Coupling;
import dev.mcmod.aerocore.api.vehicle.DesignIssue;
import dev.mcmod.aerocore.api.vehicle.MassProperties;
import dev.mcmod.aerocore.api.vehicle.Mount;
import dev.mcmod.aerocore.api.vehicle.Part;
import dev.mcmod.aerocore.api.vehicle.PartDesign;
import dev.mcmod.aerocore.api.vehicle.Vehicle;
import dev.mcmod.aerocore.api.vehicle.VehicleBlueprint;
import dev.mcmod.aerocore.api.vehicle.VehicleDynamics;
import dev.mcmod.aerocore.api.vehicle.VehicleEnvironment;
import dev.mcmod.aerocore.api.vehicle.VehicleState;
import dev.mcmod.aerocore.api.vehicle.part.BogiePart;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** 0.44 (M6): TrackCurve spline/cant/switches, Polach-Kalker creep &amp; Nadal L/V, Davis, Westinghouse air brake &amp; BogiePart. */
class RailTest {
    @Test void trackCurveSplineCantSwitchAndMultiGauge() {
        TrackCurve curve = new TrackCurve(
                new Vec3d(0, 0, 0), new Vec3d(40, 0, 0),
                new Vec3d(40, 2, 40), new Vec3d(0, 0, 40),
                Math.toRadians(6.0), TrackCurve.Gauge.STANDARD_1435);
        assertTrue(curve.lengthM() > 55.0 && curve.lengthM() < 75.0);
        var mid = curve.sample(0.5);
        assertTrue(mid.curvaturePerM() > 0.01, "right-hand curve has positive curvature: " + mid.curvaturePerM());
        assertTrue(mid.cantRad() > 0.02, "mid-curve superelevation ramped in: " + mid.cantRad());
        assertTrue(mid.gradeRatio() > 0.01, "climbing 2 m over ~60 m has positive grade");
        assertEquals(0.0, curve.sample(0.0).cantRad(), 1e-9, "clothoid entry cant is zero");
        assertTrue(TrackCurve.equilibriumCantRad(30.0, 400.0) > 0.15);

        var proj = curve.closest(mid.position().add(mid.right().scale(0.2)));
        assertEquals(0.5, proj.u(), 0.03);

        var straight = TrackCurve.straight(Vec3d.ZERO, new Vec3d(50, 0, 0), TrackCurve.Gauge.CAPE_1067);
        var sw = new TrackCurve.Switch(straight, curve);
        assertEquals(TrackCurve.Gauge.CAPE_1067, sw.active(false).gauge());
        assertEquals(TrackCurve.Gauge.STANDARD_1435, sw.active(true).gauge());
    }

    @Test void wheelRailPolachCreepNadalAndDavisResistance() {
        double nadalDry = WheelRail.nadalLimit(68.0, WheelRail.DRY_ADHESION);
        double nadalWet = WheelRail.nadalLimit(68.0, WheelRail.WET_ADHESION);
        assertTrue(nadalDry > 1.0 && nadalWet > nadalDry, "lower flange friction allows higher L/V: " + nadalDry + " vs " + nadalWet);
        assertTrue(WheelRail.klingelWavelengthM(0.46, 1.435, 0.05) > 14.0);

        var cf = WheelRail.forces(100_000, 10.2, 10.0, 0.0, 0.0, WheelRail.DRY_ADHESION, 68, 8e6, 5e4);
        assertTrue(cf.longitudinalN() > 25_000 && cf.longitudinalN() <= 35_001, "Polach traction saturates cleanly: " + cf.longitudinalN());
        assertFalse(cf.derailRisk());

        var flange = WheelRail.forces(100_000, 10.0, 10.0, 0.0, 0.025, WheelRail.DRY_ADHESION, 68, 8e6, 5e4);
        assertTrue(flange.flangeN() < -50_000, "flange pushes back toward rail centreline: " + flange.flangeN());

        double rLow = TrainResistance.davisN(TrainResistance.StockType.LOCOMOTIVE, 80_000, 5.0);
        double rHigh = TrainResistance.davisN(TrainResistance.StockType.LOCOMOTIVE, 80_000, 35.0);
        assertTrue(rHigh > rLow * 2.4, "Davis resistance grows sharply with speed: " + rLow + " -> " + rHigh);
        assertTrue(TrainResistance.gradeN(80_000, 0.02) > 15_000);
        assertTrue(TrainResistance.curveN(80_000, 100.0, 1.435) > 500);
    }

    @Test void westinghouseAirBrakePropagatesAndIsFailSafe() {
        double[] pipe = {5.0, 5.0, 5.0, 5.0, 5.0};
        // Apply emergency dump at head end (0 bar)
        for (int i = 0; i < 6; i++) {
            AirBrake.stepConsistPipe(pipe, AirBrake.targetPipeBar(1.0, true), 20.0, 0.05);
        }
        assertTrue(pipe[0] < pipe[2] && pipe[2] < pipe[4],
                "pressure drop propagates head-to-tail: " + pipe[0] + " < " + pipe[2] + " < " + pipe[4]);
        // Full service reduction -> high cylinder pressure; parted hose (0 bar) -> full emergency pressure
        assertEquals(0.0, AirBrake.cylinderBar(5.0, 5.0), 1e-6);
        assertTrue(AirBrake.cylinderBar(3.5, 5.0) > 3.5);
        assertEquals(AirBrake.MAX_CYLINDER_BAR, AirBrake.cylinderBar(0.0, 5.0), 1e-6);

        // RailNoise procedural voice produces rolling clack & 3-chime horn
        RailNoise rn = new RailNoise();
        rn.set(25.0, 0.8, 0.4);
        float[] pcm = Voice.render(rn, 0.15);
        double peak = 0;
        for (float s : pcm) { peak = Math.max(peak, Math.abs(s)); }
        assertTrue(peak > 0.3 && peak <= 1.0);
    }

    @Test void bogiePartSupportsDeceleratesWithAirBrakeAndCouplerRoundTrips() {
        PartDesign bogieD = new PartDesign() {
            @Override public String type() { return "test:bogie"; }
            @Override public String name() { return "bogie"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() {
                MassProperties m = MassProperties.of(20_000, Vec3d.ZERO, InertiaTensor.box(20_000, new Vec3d(4, 1.5, 2.2)));
                return new BogiePart(this, TrackCurve.Gauge.STANDARD_1435, 2, 0.46, 2.5, true,
                        2_400_000, 120_000, 48_000, 18.0, TrainResistance.StockType.LOCOMOTIVE, m, List.of(), List.of());
            }
        };
        Vehicle v = new VehicleBlueprint("loco", List.of(
                new VehicleBlueprint.Entry("b1", bogieD, Mount.at(new Vec3d(3, 0, 0)), List.of(Binding.of("brake", "brake"))),
                new VehicleBlueprint.Entry("b2", bogieD, Mount.at(new Vec3d(-3, 0, 0)), List.of(Binding.of("brake", "brake")))
        ), List.of()).compile();
        FluidState air = Atmosphere.atAltitude(0, Vec3d.ZERO).fluid();
        VehicleEnvironment env = VehicleEnvironment.land(Ground.flat(0, GroundContact.Surface.TARMAC), air);
        VehicleState st = v.newState(new Vec3d(0, 0.56, 0), Orientation.IDENTITY, 0.01);
        st.setBody(new RigidBodyState(st.body().position(), new Vec3d(12.0, 0, 0), Orientation.IDENTITY, Vec3d.ZERO));
        st.setTrainSpeed(0, 12.0 / 0.46);
        st.setTrainSpeed(1, 12.0 / 0.46);
        for (int i = 0; i < 120; i++) {
            VehicleDynamics.step(v, st, env, Map.of("brake", 1.0), Vec3d.Y.scale(-9.80665), List.of(), null, i * 0.01, 0.01);
        }
        assertTrue(st.body().velocity().x() < 10.5, "Westinghouse air brake slowed 40 t loco: " + st.body().velocity().x());
        assertTrue(st.diagnostics().get("b1").get("brakeCylinderBar") > 2.0);

        Coupling rc = Coupling.railCoupler(new Vec3d(-6, 0.85, 0), new Vec3d(6, 0.85, 0), Math.toRadians(22));
        Coupling back = Coupling.parse(rc.write());
        assertEquals(Coupling.Kind.RAIL_COUPLER, back.kind());
        assertTrue(back.forwarded().contains(AirBrake.PIPE_CHANNEL));
    }
}
