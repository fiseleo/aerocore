package dev.mcmod.aerocore.api.vehicle;

import dev.mcmod.aerocore.api.Atmosphere;
import dev.mcmod.aerocore.api.FluidState;
import dev.mcmod.aerocore.api.GroundContact;
import dev.mcmod.aerocore.api.InertiaTensor;
import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.RigidBodyState;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.earthmoving.Forestry;
import dev.mcmod.aerocore.api.earthmoving.Tillage;
import dev.mcmod.aerocore.api.ground.Ground;
import dev.mcmod.aerocore.api.vehicle.part.AgriToolPart;
import dev.mcmod.aerocore.api.vehicle.part.MassPart;
import dev.mcmod.aerocore.api.vehicle.part.PtoShaftPart;
import org.junit.jupiter.api.Test;

import java.util.HashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** 0.44 (M3): ASABE D497.7 tillage draft, Kivimaa/Koch forestry cutting/chipping, 3-point coupling and cross-coupling PTO. */
class AgricultureTest {
    private static final FluidState AIR = Atmosphere.atAltitude(0, Vec3d.ZERO).fluid();
    private static final double DT = 0.01;

    private static MassProperties box(double kg) {
        return MassProperties.of(kg, Vec3d.ZERO, InertiaTensor.box(kg, new Vec3d(1.5, 0.8, 1.5)));
    }

    @Test void asabeD497TillageDraftAndSoilTextureOrdering() {
        // 3 m moldboard plow at 20 cm depth, 7.2 km/h (2.0 m/s)
        var clay = Tillage.draft(Tillage.Implement.MOLDBOARD_PLOW, Tillage.SoilTexture.FINE, 3.0, 0.20, 2.0);
        var loam = Tillage.draft(Tillage.Implement.MOLDBOARD_PLOW, Tillage.SoilTexture.MEDIUM, 3.0, 0.20, 2.0);
        var sand = Tillage.draft(Tillage.Implement.MOLDBOARD_PLOW, Tillage.SoilTexture.COARSE, 3.0, 0.20, 2.0);
        // Exact D497.7: D = 1.0 * (652 + 5.1 * 7.2^2) * 3.0 * 20 = 54,983.04 N
        double expectedClay = (652.0 + 5.1 * 7.2 * 7.2) * 3.0 * 20.0;
        assertEquals(expectedClay, clay.draftN(), 1e-3);
        assertEquals(expectedClay * 0.70, loam.draftN(), 1e-3);
        assertEquals(expectedClay * 0.45, sand.draftN(), 1e-3);
        assertTrue(clay.verticalDownN() > 0, "moldboard plow has positive downward soil suction");

        var disc = Tillage.draft(Tillage.Implement.DISC_HARROW, Tillage.SoilTexture.MEDIUM, 4.0, 0.12, 2.5);
        assertTrue(disc.draftN() > 5_000 && disc.verticalDownN() < 0, "disc harrow pushes upward (requires frame weight)");
        assertEquals(disc.draftN() * 2.5, disc.drawbarPowerW(), 1e-6);

        // Zero speed or lifted => zero draft
        assertEquals(0.0, Tillage.draft(Tillage.Implement.MOLDBOARD_PLOW, Tillage.SoilTexture.FINE, 3.0, 0.0, 2.0).draftN());
        assertEquals(0.0, Tillage.draft(Tillage.Implement.MOLDBOARD_PLOW, Tillage.SoilTexture.FINE, 3.0, 0.2, 0.0).draftN());

        // Rotary PTO helpers increase with throughput
        assertTrue(Tillage.combinePowerW(6.0, 2.0, 0.9) > Tillage.combinePowerW(6.0, 0.0, 0.9));
        assertTrue(Tillage.balerPowerW(4.0, 200) > Tillage.balerPowerW(1.0, 200));
        assertTrue(Tillage.sprayerPowerW(12.0, 3.0, 250, 3.0e5, 0.75) > 100);
    }

    @Test void forestryCuttingAndChipperPhysics() {
        var soft = Forestry.chainsaw(Forestry.Wood.SOFTWOOD, 0.010, 0.45, 38.0, 0.20, 0.06);
        var hard = Forestry.chainsaw(Forestry.Wood.HARDWOOD, 0.010, 0.45, 38.0, 0.20, 0.06);
        assertTrue(hard.powerW() > soft.powerW() * 1.5, "hardwood needs higher cutting power");
        assertEquals(hard.tangentialForceN() * 38.0, hard.powerW(), 1e-4);
        assertTrue(Forestry.severTimeS(Forestry.Wood.HARDWOOD, 0.50, 0.010, 35_000) > 0.1);
        assertTrue(Forestry.fellingDisc(Forestry.Wood.DENSE_TROPICAL, 0.65, 0.018, 0.40, 120.0, 0.30).torqueNm() > 20);
        var chip = Forestry.chipper(Forestry.Wood.HARDWOOD, 2.0, 100.0);
        assertEquals(chip.torqueNm() * 100.0, chip.powerW(), 1e-4);
        assertEquals((2.0 / Forestry.Wood.HARDWOOD.densityKgM3) * Forestry.CHIP_SWELL, chip.looseChipM3PerS(), 1e-9);
        assertTrue(Forestry.stumpGrinder(Forestry.Wood.HARDWOOD, 0.08, 0.15, 0.20, 110.0).powerW() > 50_000);
    }

    @Test void ptoTransfersPowerAcrossCoupledVehiclesWithLoadReaction() {
        // Leader: spinning flywheel (I = 25 kg m^2) coupled to 540-rpm PTO OUTPUT (gear ratio 4.0 from 2160 rpm)
        PartDesign ptoOutD = new PartDesign() {
            @Override public String type() { return "test:pto_out"; }
            @Override public String name() { return "pto out"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() { return new PtoShaftPart(this, PtoShaftPart.Role.OUTPUT, 4.0, 1800, 0.92, 25.0, Vec3d.X, box(2000), List.of(), List.of()); }
        };
        PartDesign ptoInD = new PartDesign() {
            @Override public String type() { return "test:pto_in"; }
            @Override public String name() { return "pto in"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() { return new PtoShaftPart(this, PtoShaftPart.Role.INPUT, 1.0, 1800, 0.96, 2.0, Vec3d.X, box(400), List.of(), List.of()); }
        };
        PartDesign chipD = new PartDesign() {
            @Override public String type() { return "test:chipper"; }
            @Override public String name() { return "chipper"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() {
                return new AgriToolPart(this, AgriToolPart.Mode.WOOD_CHIPPER, null, 1.2, 0, 2.5, 4.0, box(350), List.of(), List.of());
            }
        };

        Vehicle tractor = new VehicleBlueprint("tractor", List.of(
                new VehicleBlueprint.Entry("pto", ptoOutD, Mount.ORIGIN, List.of(
                        Binding.of("engage", "pto_engage"), Binding.of(Coupling.PTO_LOAD_CHANNEL, Coupling.PTO_LOAD_CHANNEL)))
        ), List.of()).compile();
        Vehicle chipper = new VehicleBlueprint("chipper", List.of(
                new VehicleBlueprint.Entry("pto_in", ptoInD, Mount.ORIGIN, List.of(
                        Binding.of("engage", "pto_engage"), Binding.of(Coupling.PTO_SPEED_CHANNEL, Coupling.PTO_SPEED_CHANNEL))),
                new VehicleBlueprint.Entry("tool", chipD, Mount.ORIGIN, List.of(
                        Binding.of("active", "active"), Binding.of("cut_load", "cut_load")))
        ), List.of(Connection.Shaft.ports("pto_in", "output", "tool", "pto", 1.0, 0.98))).compile();

        VehicleState ts = tractor.newState(Vec3d.ZERO, Orientation.IDENTITY, DT);
        VehicleState cs = chipper.newState(new Vec3d(-2.5, 0, 0), Orientation.IDENTITY, DT);
        ts.setTrainSpeed(0, 226.2); // 2160 rpm -> ~540 rpm (56.55 rad/s) on PTO
        Map<String, Double> tc = new HashMap<>(Map.of("pto_engage", 1.0));
        Map<String, Double> cc = new HashMap<>(Map.of("pto_engage", 1.0, "active", 1.0, "cut_load", 0.6));
        VehicleEnvironment env = VehicleEnvironment.land(Ground.NONE, AIR);

        double keLeader0 = 0.5 * 25.0 * 226.2 * 226.2;
        for (int i = 0; i < 150; i++) {
            Coupling.exchangePto(ts, tc, cs, cc);
            VehicleDynamics.step(tractor, ts, env, tc, Vec3d.ZERO, List.of(), null, i * DT, DT);
            VehicleDynamics.step(chipper, cs, env, cc, Vec3d.ZERO, List.of(), null, i * DT, DT);
        }
        double wChip = cs.rotorSpeed(0);
        double wLead = ts.rotorSpeed(0);
        assertTrue(wChip > 30.0, "chipper drum spun up by tractor PTO: " + wChip + " rad/s");
        assertTrue(wLead < 220.0, "tractor flywheel slowed under reflected chipper load: " + wLead + " rad/s");
        assertTrue(0.5 * 6.0 * wChip * wChip < keLeader0 - 0.5 * 25.0 * wLead * wLead, "power transfer obeys 2nd law");

        // Three-point hitch round-trip through JSON
        Coupling threePt = Coupling.threePoint(new Vec3d(-1.8, 0.6, 0), new Vec3d(0.5, 0.6, 0), Math.toRadians(28));
        Coupling back = Coupling.parse(threePt.write());
        assertEquals(Coupling.Kind.THREE_POINT, back.kind());
        assertTrue(back.forwarded().contains("pto_engage"));
    }

    @Test void loweredPlowExertsDraftForceAndLiftedPlowDoesNot() {
        PartDesign plowD = new PartDesign() {
            @Override public String type() { return "test:plow"; }
            @Override public String name() { return "plow"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() {
                return new AgriToolPart(this, AgriToolPart.Mode.TILLAGE, Tillage.Implement.MOLDBOARD_PLOW, 2.5, 0.22, 0, 0, box(600), List.of(), List.of());
            }
        };
        PartDesign frameD = new PartDesign() {
            @Override public String type() { return "test:frame"; }
            @Override public String name() { return "frame"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() { return new MassPart(this, box(4000), List.of()); }
        };
        Vehicle v = new VehicleBlueprint("plow-rig", List.of(
                new VehicleBlueprint.Entry("frame", frameD, Mount.ORIGIN),
                new VehicleBlueprint.Entry("plow", plowD, Mount.ORIGIN, List.of(Binding.of("lower", "lower")))
        ), List.of()).compile();
        VehicleEnvironment env = VehicleEnvironment.land(Ground.flat(0, GroundContact.Surface.SOIL), AIR);

        VehicleState low = v.newState(new Vec3d(0, 0.4, 0), Orientation.IDENTITY, DT);
        low.setBody(new RigidBodyState(low.body().position(), new Vec3d(3.0, 0, 0), Orientation.IDENTITY, Vec3d.ZERO));
        VehicleDynamics.step(v, low, env, Map.of("lower", 1.0), Vec3d.ZERO, List.of(), null, 0, DT);
        assertTrue(low.diagnostics().get("plow").get("draftN") > 20_000, "lowered plow draws real draft");
        assertTrue(low.body().velocity().x() < 2.95, "plow draft decelerates rig");

        VehicleState up = v.newState(new Vec3d(0, 0.4, 0), Orientation.IDENTITY, DT);
        up.setBody(new RigidBodyState(up.body().position(), new Vec3d(3.0, 0, 0), Orientation.IDENTITY, Vec3d.ZERO));
        VehicleDynamics.step(v, up, env, Map.of("lower", 0.0), Vec3d.ZERO, List.of(), null, 0, DT);
        assertEquals(0.0, up.diagnostics().get("plow").get("draftN"), 1e-9, "lifted plow draws zero draft");
    }
}
