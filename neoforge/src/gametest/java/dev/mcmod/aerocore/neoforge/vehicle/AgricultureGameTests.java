package dev.mcmod.aerocore.neoforge.vehicle;

import dev.mcmod.aerocore.api.InertiaTensor;
import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.vehicle.Binding;
import dev.mcmod.aerocore.api.vehicle.Coupling;
import dev.mcmod.aerocore.api.vehicle.DesignIssue;
import dev.mcmod.aerocore.api.vehicle.Fields;
import dev.mcmod.aerocore.api.vehicle.MassProperties;
import dev.mcmod.aerocore.api.vehicle.Mount;
import dev.mcmod.aerocore.api.vehicle.Part;
import dev.mcmod.aerocore.api.vehicle.PartDesign;
import dev.mcmod.aerocore.api.vehicle.PartTypes;
import dev.mcmod.aerocore.api.vehicle.VehicleBlueprint;
import dev.mcmod.aerocore.api.vehicle.part.PtoShaftPart;
import dev.mcmod.aerocore.neoforge.AeroCore;
import net.minecraft.core.BlockPos;
import net.minecraft.gametest.framework.GameTest;
import net.minecraft.gametest.framework.GameTestHelper;
import net.minecraft.world.level.block.Blocks;
import net.neoforged.neoforge.gametest.PrefixGameTestTemplate;

import java.util.List;
import java.util.Map;

/** 0.44 (M3): three-point hitch coupling &amp; cross-coupling PTO speed/torque transfer on PartVehicle entities. */
@PrefixGameTestTemplate(false)
public final class AgricultureGameTests {
    private static boolean registered;

    private static synchronized void ensureRegistered() {
        if (registered) { return; }
        PartTypes.register("aerocore:test_pto", f -> new TestPto(f.bool("out", true)));
        registered = true;
    }

    private record TestPto(boolean out) implements PartDesign {
        @Override public String type() { return "aerocore:test_pto"; }
        @Override public String name() { return out ? "pto out" : "pto in"; }
        @Override public List<DesignIssue> check() { return List.of(); }
        @Override public Map<String, Object> parameters() { return Fields.object("out", out); }
        @Override public Part compile() {
            double kg = out ? 1200 : 300;
            MassProperties m = MassProperties.of(kg, Vec3d.ZERO, InertiaTensor.box(kg, new Vec3d(1.2, 0.8, 1.2)));
            return new PtoShaftPart(this, out ? PtoShaftPart.Role.OUTPUT : PtoShaftPart.Role.INPUT,
                    out ? 2.0 : 1.0, 1200, 0.94, out ? 20.0 : 2.0, Vec3d.X, m, List.of(), List.of());
        }
    }

    @GameTest(templateNamespace = AeroCore.MOD_ID, template = "probe_empty", timeoutTicks = 80, batch = "aerocore_agri")
    public static void threePointHitchForwardsPtoAcrossVehicles(GameTestHelper h) {
        ensureRegistered();
        for (int x = 0; x < 7; x++) for (int z = 0; z < 5; z++) { h.setBlock(new BlockPos(x, 0, z), Blocks.STONE); }
        BlockPos o = h.absolutePos(new BlockPos(4, 2, 2));
        VehicleBlueprint leadBp = new VehicleBlueprint("test-tractor", List.of(
                new VehicleBlueprint.Entry("pto", new TestPto(true), Mount.ORIGIN, List.of(
                        Binding.of("engage", "pto_engage"), Binding.of(Coupling.PTO_LOAD_CHANNEL, Coupling.PTO_LOAD_CHANNEL)))
        ), List.of());
        VehicleBlueprint folBp = new VehicleBlueprint("test-implement", List.of(
                new VehicleBlueprint.Entry("pto_in", new TestPto(false), Mount.ORIGIN, List.of(
                        Binding.of("engage", "pto_engage"), Binding.of(Coupling.PTO_SPEED_CHANNEL, Coupling.PTO_SPEED_CHANNEL)))
        ), List.of());

        PartVehicle lead = VehicleRegistry.PART_VEHICLE.get().create(h.getLevel());
        PartVehicle fol = VehicleRegistry.PART_VEHICLE.get().create(h.getLevel());
        h.assertTrue(lead != null && fol != null, "created vehicles");
        lead.setBlueprint(leadBp, new Vec3d(o.getX() + 0.5, o.getY(), o.getZ() + 0.5), Orientation.IDENTITY);
        fol.setBlueprint(folBp, new Vec3d(o.getX() - 1.5, o.getY(), o.getZ() + 0.5), Orientation.IDENTITY);
        h.getLevel().addFreshEntity(lead);
        h.getLevel().addFreshEntity(fol);

        Coupling hitch = Coupling.threePoint(new Vec3d(-1.0, 0, 0), new Vec3d(1.0, 0, 0), Math.toRadians(25));
        Couplings.Result r = lead.couple(fol, hitch);
        h.assertTrue(r == Couplings.Result.OK, "three-point hitch coupled: " + r);
        lead.vehicleState().setTrainSpeed(0, 120.0);
        lead.setControl("pto_engage", 1.0);

        h.runAfterDelay(12, () -> {
            double impRad = fol.rotorSpeed(0);
            h.assertTrue(impRad > 25.0, "follower PTO shaft spun up via three-point coupling: " + impRad);
            fol.discard();
            lead.discard();
            h.succeed();
        });
    }
}
