package dev.mcmod.aerocore.api.vehicle;

import dev.mcmod.aerocore.api.Atmosphere;
import dev.mcmod.aerocore.api.FluidState;
import dev.mcmod.aerocore.api.HullModel;
import dev.mcmod.aerocore.api.HullSection;
import dev.mcmod.aerocore.api.InertiaTensor;
import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.SlenderHull;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.acoustics.Sonar;
import dev.mcmod.aerocore.api.acoustics.Voice;
import dev.mcmod.aerocore.api.damage.PressureHull;
import dev.mcmod.aerocore.api.vehicle.part.BallastTankPart;
import dev.mcmod.aerocore.api.vehicle.part.HullPart;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** 0.44 (M4): pressure-hull buckling/yield ratings, Thorp active/passive sonar acoustics, &amp; submarine ballast dive/blow. */
class SubmarineTest {
    private static final FluidState AIR = Atmosphere.atAltitude(0, Vec3d.ZERO).fluid();
    private static final FluidState SEA = FluidState.FRESH_WATER_20C;
    private static final Vec3d GRAVITY = Vec3d.Y.scale(-9.80665);
    private static final double DT = 0.02;

    private static SlenderHull teardrop(double lengthM, double radiusM) {
        List<HullSection> secs = new ArrayList<>();
        int n = 13;
        for (int i = 0; i < n; i++) {
            double u = (double) i / (n - 1); // 0 stern .. 1 bow
            double x = (u - 0.5) * lengthM;
            double r = Math.max(0.05, radiusM * Math.pow(Math.sin(Math.PI * Math.clamp(u, 0.002, 0.998)), 0.72));
            secs.add(HullSection.ellipse(x, r, 0.0, r, 16));
        }
        return new SlenderHull(secs);
    }

    @Test void pressureHullRatingAndFloodingFollowHydrostatics() {
        var mild = PressureHull.rate(4.0, 0.025, 0.8, PressureHull.Alloy.MILD_STEEL, PressureHull.SEAWATER_DENSITY);
        var hy80 = PressureHull.rate(4.0, 0.032, 0.65, PressureHull.Alloy.HY_80, PressureHull.SEAWATER_DENSITY);
        var ti   = PressureHull.rate(4.0, 0.045, 0.60, PressureHull.Alloy.TITANIUM_6AL4V, PressureHull.SEAWATER_DENSITY);

        assertTrue(hy80.crushDepthM() > mild.crushDepthM() * 1.8, "HY-80 out-rates mild steel");
        assertTrue(ti.crushDepthM() > hy80.crushDepthM(), "Ti-6Al-4V thick hull dives deepest: " + ti.crushDepthM());
        assertEquals(hy80.crushDepthM() / 1.50, hy80.testDepthM(), 1e-6);
        assertEquals(hy80.crushDepthM() / 1.80, hy80.operatingDepthM(), 1e-6);
        assertTrue(PressureHull.safetyFactor(hy80, hy80.operatingDepthM(), PressureHull.SEAWATER_DENSITY) >= 1.79);

        // Orifice flooding scales with sqrt(depth)
        double q10 = PressureHull.floodingFlowM3PerS(0.01, 10.0, 0, PressureHull.SEAWATER_DENSITY, PressureHull.DEFAULT_CD);
        double q40 = PressureHull.floodingFlowM3PerS(0.01, 40.0, 0, PressureHull.SEAWATER_DENSITY, PressureHull.DEFAULT_CD);
        assertEquals(2.0, q40 / q10, 1e-6, "Torricelli flooding flow doubles at 4x depth");
        assertEquals(0.0, PressureHull.floodingFlowM3PerS(0.01, 0.0, 0, PressureHull.SEAWATER_DENSITY, PressureHull.DEFAULT_CD));
    }

    @Test void sonarThorpAttenuationDopplerAndPingVoice() {
        // Thorp absorption grows steeply with frequency
        double a1 = Sonar.thorpDbPerKm(1.0);
        double a10 = Sonar.thorpDbPerKm(10.0);
        double a50 = Sonar.thorpDbPerKm(50.0);
        assertTrue(a1 > 0.05 && a10 > a1 * 8 && a50 > a10 * 10, "Thorp: " + a1 + ", " + a10 + ", " + a50);

        double seNear = Sonar.activeSignalExcessDb(210, 15, 65, 18, 8, 80, 12, 250);
        double seFar  = Sonar.activeSignalExcessDb(210, 15, 65, 18, 8, 800, 12, 250);
        assertTrue(seNear > 0 && seNear > seFar + 25, "closer target gives much higher active echo excess");

        var contact = Sonar.evaluateActive("vessel", Vec3d.ZERO, new Vec3d(4, 0, 0), Vec3d.X, Vec3d.Z,
                new Vec3d(100, -15, 100), Vec3d.ZERO, 0.0, 210, 15, 65, 18, 12);
        assertEquals(Math.PI / 4.0, contact.bearingRad(), 1e-4, "starboard 45 deg bearing");
        assertTrue(contact.radialSpeedMps() > 2.5, "approaching target has positive closing speed");
        assertTrue(Sonar.dopplerRatio(5.0) > 1.005);

        Sonar.PingVoice voice = new Sonar.PingVoice(3_200);
        voice.trigger(60, 0.5);
        float[] pcm = Voice.render(voice, 0.25);
        double peak = 0;
        for (float s : pcm) { peak = Math.max(peak, Math.abs(s)); }
        assertTrue(peak > 0.2 && peak <= 1.0, "ping voice emits audible windowed pulse: " + peak);
    }

    @Test void ballastTankDivesSubmarineAndEmergencyBlowSurfacesWithBoylesAirUse() {
        SlenderHull hull = teardrop(12.0, 1.35);
        double fullVol = hull.particulars(10.0).volumeM3();
        double dryKg = fullVol * SEA.densityKgPerM3() * 0.84; // 16 % reserve buoyancy when ballast empty
        double ballastM3 = fullVol * 0.26; // full ballast gives negative buoyancy (-10 %)

        PartDesign hullD = new PartDesign() {
            @Override public String type() { return "test:sub_hull"; }
            @Override public String name() { return "sub hull"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() {
                MassProperties m = MassProperties.of(dryKg, new Vec3d(0, -0.25, 0), InertiaTensor.box(dryKg, new Vec3d(10, 2.4, 2.4)));
                return new HullPart(this, hull, HullModel.Type.SUBMERGED, dryKg, 0, 4, m, List.of());
            }
        };
        PartDesign tankD = new PartDesign() {
            @Override public String type() { return "test:ballast"; }
            @Override public String name() { return "main ballast"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() {
                MassProperties m = MassProperties.of(400, Vec3d.ZERO, InertiaTensor.box(400, new Vec3d(2, 1, 1)));
                return new BallastTankPart(this, ballastM3, ballastM3 / 2.0, ballastM3 / 2.0,
                        ballastM3 * 12.0, 2.0, 0.0, m, List.of(), List.of());
            }
        };

        Vehicle sub = new VehicleBlueprint("test-sub", List.of(
                new VehicleBlueprint.Entry("hull", hullD, Mount.ORIGIN),
                new VehicleBlueprint.Entry("tank", tankD, Mount.ORIGIN, List.of(
                        Binding.of("target_fill", "ballast"), Binding.of("blow", "blow")))
        ), List.of()).compile();

        VehicleEnvironment env = VehicleEnvironment.calm(0.0, SEA, AIR);
        VehicleState st = sub.newState(new Vec3d(0, -1.5, 0), Orientation.IDENTITY, DT);

        // Flood to 100 % -> sub dives significantly
        for (int i = 0; i < 300; i++) {
            VehicleDynamics.step(sub, st, env, Map.of("ballast", 1.0, "blow", 0.0), GRAVITY, List.of(), null, i * DT, DT);
        }
        double deepY = st.body().position().y();
        assertTrue(deepY < -5.0, "flooded ballast sub dives below -5 m: " + deepY);
        assertTrue(st.diagnostics().get("hull").get("depthM") > 5.0);
        assertTrue(st.diagnostics().get("hull").get("hydrostaticPressurePa") > 50_000);

        // Emergency air blow -> expels water, consumes HP air per Boyle's law, arrests sink & rises back up
        for (int i = 0; i < 600; i++) {
            VehicleDynamics.step(sub, st, env, Map.of("ballast", 0.0, "blow", 1.0), GRAVITY, List.of(), null, (300 + i) * DT, DT);
        }
        assertTrue(st.body().position().y() > deepY + 2.0, "emergency air blow ascends sub: " + st.body().position().y() + " from " + deepY);
        assertTrue(st.diagnostics().get("tank").get("fill") < 0.05, "tank blown nearly dry");
        assertTrue(st.diagnostics().get("tank").get("airFraction") < 0.92, "HP compressed air reserve spent during blow");
    }
}
