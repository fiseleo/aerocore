package dev.mcmod.aerocore.api.avionics;

import dev.mcmod.aerocore.api.Atmosphere;
import dev.mcmod.aerocore.api.FluidState;
import dev.mcmod.aerocore.api.GroundContact;
import dev.mcmod.aerocore.api.InertiaTensor;
import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.acoustics.Voice;
import dev.mcmod.aerocore.api.ground.Ground;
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
import dev.mcmod.aerocore.api.vehicle.part.AvionicsPart;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** 0.44 (M5): ILS/VOR/DME radio nav, FlightPlan L1 leg sequencing, Autopilot (fixed-wing &amp; heli hover) &amp; GPWS/stall alerts. */
class AvionicsTest {
    @Test void ilsLocalizerGlideslopeAndVorFollowIcaoSensitivities() {
        Vec3d threshold = new Vec3d(0, 64, 0);
        Vec3d inbound = new Vec3d(1, 0, 0); // runway 09 heading east (+X)
        double rwyLen = 800, tdOff = 200;

        // Exactly on 3.0 deg glideslope & centreline 1000 m before touchdown (x = -800)
        double onGsY = 64 + 1000.0 * Math.tan(Math.toRadians(3.0));
        var onBeam = RadioNav.ils(new Vec3d(-800, onGsY, 0), threshold, inbound, rwyLen, tdOff, 3.0, 20_000);
        assertTrue(onBeam.locAlive() && onBeam.gsAlive());
        assertEquals(0.0, onBeam.locDeflection(), 1e-4);
        assertEquals(0.0, onBeam.gsDeflection(), 1e-4);

        // Left of centreline (-Z when heading +X): positive fly-right LOC deflection
        var leftLow = RadioNav.ils(new Vec3d(-800, onGsY - 12.0, -40.0), threshold, inbound, rwyLen, tdOff, 3.0, 20_000);
        assertTrue(leftLow.locDeflection() > 0.3, "left of line commands fly right: " + leftLow.locDeflection());
        assertTrue(leftLow.gsDeflection() > 0.5, "below 3 deg path commands fly up: " + leftLow.gsDeflection());

        // VOR due west of station (-X) on OBS 090 -> radial 270, bearing TO 090, flag TO, centered CDI
        var vor = RadioNav.vor(new Vec3d(-1852, 500, 0), new Vec3d(0, 500, 0), 90.0, 50_000);
        assertTrue(vor.alive());
        assertEquals(RadioNav.Flag.TO, vor.flag());
        assertEquals(270.0, vor.radialDeg(), 0.2);
        assertEquals(0.0, vor.cdiDeflection(), 1e-2);
        assertEquals(1.0, vor.dmeNm(), 1e-3);
    }

    @Test void flightPlanSequencesWaypointsAndRoundTripsJson() {
        FlightPlan fp = new FlightPlan(List.of(
                new FlightPlan.Waypoint("DEP", 0, 0, 120, 45),
                new FlightPlan.Waypoint("ALPHA", 1000, 0, 200, 55),
                new FlightPlan.Waypoint("BRAVO", 1000, 1000, 180, 50)
        ));
        var g0 = fp.update(new Vec3d(10, 120, 0), 45, 50);
        assertEquals("ALPHA", g0.active().name(), "DEP captured -> advanced to ALPHA");
        var gOff = fp.update(new Vec3d(500, 180, 60), 50, 50);
        assertEquals(60.0, gOff.crossTrackErrorM(), 1e-3, "south (+Z) of eastbound leg is +60 m right XTE");
        assertTrue(FlightPlan.windCorrectionDeg(90.0, 50.0, new Vec3d(0, 0, 10)) < -10.0, "crosswind from north needs left/north WCA");

        FlightPlan back = FlightPlan.parse(fp.write());
        assertEquals(3, back.waypoints().size());
        assertEquals(fp.activeIndex(), back.activeIndex());
        assertEquals("BRAVO", back.waypoints().get(2).name());
    }

    @Test void autopilotClosedLoopConvergesFixedWingAndHelicopterHover() {
        Autopilot ap = new Autopilot();
        assertFalse(ap.isEngaged());
        assertTrue(Double.isNaN(ap.step(null, 0.02).roll()), "zero work when disengaged");

        // Fixed-wing L1 lateral convergence toward eastbound leg from +120 m right offset
        FlightPlan fp = new FlightPlan(List.of(
                new FlightPlan.Waypoint("W0", 0, 0, 200, 50),
                new FlightPlan.Waypoint("W1", 4000, 0, 200, 50)
        ));
        fp.update(Vec3d.ZERO, 50, 50); // advance to W1
        ap.setLateral(Autopilot.LateralMode.NAV);
        ap.setVertical(Autopilot.VerticalMode.ALT);
        ap.setAutoThrottle(true);
        ap.setTargetAltitudeM(200.0);
        ap.setTargetSpeedMps(50.0);
        assertEquals("NAV | ALT | AT", ap.fmaText());

        double x = 200, z = 120, y = 170, hdg = 90, roll = 0, pitch = 0, spd = 42, vs = 0;
        double dt = 0.05;
        for (int i = 0; i < 600; i++) {
            double hr = Math.toRadians(hdg);
            Vec3d vel = new Vec3d(spd * Math.sin(hr), vs, -spd * Math.cos(hr));
            var g = fp.update(new Vec3d(x, y, z), spd, 40);
            var out = ap.step(new Autopilot.State(new Vec3d(x, y, z), vel, hdg, pitch, roll, spd, vs, 0, g, null), dt);
            roll = Math.clamp(roll + out.roll() * 1.4 * dt, Math.toRadians(-35), Math.toRadians(35));
            pitch = Math.clamp(pitch + out.pitch() * 0.8 * dt, Math.toRadians(-20), Math.toRadians(20));
            hdg = RadioNav.wrapCompassDeg(hdg + Math.toDegrees(9.80665 * Math.tan(roll) / Math.max(20, spd)) * dt);
            vs = spd * Math.sin(pitch);
            spd = Math.clamp(spd + (out.throttle() - 0.45) * 8.0 * dt, 25, 80);
            x += vel.x() * dt; z += vel.z() * dt; y += vs * dt;
        }
        assertTrue(Math.abs(z) < 6.0, "L1 autopilot tracked centreline within 6 m: z=" + z);
        assertTrue(Math.abs(y - 200.0) < 3.0, "ALT hold converged within 3 m: y=" + y);
        assertTrue(Math.abs(spd - 50.0) < 2.5, "autothrottle held IAS near 50 m/s: spd=" + spd);

        // Helicopter 4-axis hover hold holds anchor
        Autopilot heli = new Autopilot();
        heli.setHoverHold(true, new Vec3d(0, 80, 0), 180.0);
        assertEquals("HVR", heli.fmaText());
        var hout = heli.step(new Autopilot.State(new Vec3d(0, 74, -5), new Vec3d(0, -1.5, 0), 170.0, 0, 0, 0, -1.5, 0, null, null), dt);
        assertTrue(hout.collective() > 0.65, "below anchor commands high collective: " + hout.collective());
        assertTrue(hout.yaw() > 0.1, "left of target heading commands right yaw: " + hout.yaw());
    }

    @Test void gpwsAlertsWarningVoiceAndAvionicsPartDiagnostics() {
        assertEquals(Alerts.Code.PULL_UP, Alerts.evaluate(true, 40, -12, 55, 22, 4, 15, 5, 60));
        assertEquals(Alerts.Code.STALL, Alerts.evaluate(true, 180, -2, 21, 22, 14.5, 15, 5, 60));
        assertEquals(Alerts.Code.SINK_RATE, Alerts.evaluate(true, 90, -9, 55, 22, 4, 15, 5, 60));
        assertEquals(Alerts.Code.MINIMUMS, Alerts.evaluate(true, 61, -2.5, 42, 22, 5, 15, 2, 60));
        assertEquals(Alerts.Code.NONE, Alerts.evaluate(false, 1, -8, 10, 22, 0, 15, 0, 60));

        Alerts.WarningVoice voice = new Alerts.WarningVoice();
        voice.setAlert(Alerts.Code.PULL_UP);
        float[] pcm = Voice.render(voice, 0.2);
        double peak = 0;
        for (float s : pcm) { peak = Math.max(peak, Math.abs(s)); }
        assertTrue(peak > 0.35, "GPWS whoop voice produces audible output: " + peak);

        PartDesign avD = new PartDesign() {
            @Override public String type() { return "test:avionics"; }
            @Override public String name() { return "efis"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() {
                MassProperties m = MassProperties.of(12, Vec3d.ZERO, InertiaTensor.box(12, new Vec3d(0.4, 0.25, 0.5)));
                return new AvionicsPart(this, 800, 120, "aux", true, true, false, m, List.of(), List.of());
            }
        };
        Vehicle v = new VehicleBlueprint("av", List.of(new VehicleBlueprint.Entry("av", avD, Mount.ORIGIN)), List.of()).compile();
        FluidState air = Atmosphere.atAltitude(0, Vec3d.ZERO).fluid();
        VehicleState st = v.newState(new Vec3d(0, 75, 0), Orientation.IDENTITY, 0.02);
        VehicleDynamics.step(v, st, VehicleEnvironment.land(Ground.flat(0, GroundContact.Surface.TARMAC), air),
                Map.of(), Vec3d.ZERO, List.of(), null, 0, 0.02);
        assertEquals(75.0, st.diagnostics().get("av").get("radarAglM"), 1e-3);
    }
}
