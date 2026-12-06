package dev.mcmod.aerocore.neoforge.vehicle;

import dev.mcmod.aerocore.api.InertiaTensor;
import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.vehicle.DesignIssue;
import dev.mcmod.aerocore.api.vehicle.Fields;
import dev.mcmod.aerocore.api.vehicle.MassProperties;
import dev.mcmod.aerocore.api.vehicle.Mount;
import dev.mcmod.aerocore.api.vehicle.Part;
import dev.mcmod.aerocore.api.vehicle.PartDesign;
import dev.mcmod.aerocore.api.vehicle.PartTypes;
import dev.mcmod.aerocore.api.vehicle.VehicleBlueprint;
import dev.mcmod.aerocore.api.vehicle.part.AvionicsPart;
import dev.mcmod.aerocore.neoforge.AeroCore;
import net.minecraft.core.BlockPos;
import net.minecraft.gametest.framework.GameTest;
import net.minecraft.gametest.framework.GameTestHelper;
import net.minecraft.world.level.block.Blocks;
import net.neoforged.neoforge.gametest.PrefixGameTestTemplate;

import java.util.List;
import java.util.Map;

/** 0.44 (M5): AvionicsPart radar altimeter live ground-ray readout on a PartVehicle entity. */
@PrefixGameTestTemplate(false)
public final class AvionicsGameTests {
    private static boolean registered;

    private static synchronized void ensureRegistered() {
        if (registered) { return; }
        PartTypes.register("aerocore:test_avionics", f -> new TestAvionics());
        registered = true;
    }

    private record TestAvionics() implements PartDesign {
        @Override public String type() { return "aerocore:test_avionics"; }
        @Override public String name() { return "test efis"; }
        @Override public List<DesignIssue> check() { return List.of(); }
        @Override public Map<String, Object> parameters() { return Fields.object(); }
        @Override public Part compile() {
            return new AvionicsPart(this, 300, 0, "", true, true, true,
                    MassProperties.of(25, Vec3d.ZERO, InertiaTensor.box(25, new Vec3d(0.6, 0.4, 0.6))), List.of(), List.of());
        }
    }

    @GameTest(templateNamespace = AeroCore.MOD_ID, template = "probe_empty", timeoutTicks = 60, batch = "aerocore_avionics")
    public static void avionicsPartMeasuresRadarAglAboveStonePad(GameTestHelper h) {
        ensureRegistered();
        for (int x = 0; x < 7; x++) for (int z = 0; z < 5; z++) { h.setBlock(new BlockPos(x, 0, z), Blocks.STONE); }
        BlockPos p = h.absolutePos(new BlockPos(3, 5, 2));
        VehicleBlueprint bp = new VehicleBlueprint("av-probe",
                List.of(new VehicleBlueprint.Entry("av", new TestAvionics(), Mount.ORIGIN)), List.of());
        PartVehicle pv = VehicleRegistry.PART_VEHICLE.get().create(h.getLevel());
        h.assertTrue(pv != null, "created vehicle");
        pv.setBlueprint(bp, new Vec3d(p.getX() + 0.5, p.getY(), p.getZ() + 0.5), Orientation.IDENTITY);
        h.getLevel().addFreshEntity(pv);

        h.runAfterDelay(3, () -> {
            double agl = pv.vehicleState().diagnostics().get("av").getOrDefault("radarAglM", -1.0);
            h.assertTrue(agl > 1.5 && agl < 6.0, "radar altimeter reports live AGL over stone pad: " + agl);
            pv.discard();
            h.succeed();
        });
    }
}
