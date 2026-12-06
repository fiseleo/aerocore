package dev.mcmod.aerocore.neoforge.vehicle;

import dev.mcmod.aerocore.api.HullModel;
import dev.mcmod.aerocore.api.HullSection;
import dev.mcmod.aerocore.api.InertiaTensor;
import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.SlenderHull;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.vehicle.Binding;
import dev.mcmod.aerocore.api.vehicle.DesignIssue;
import dev.mcmod.aerocore.api.vehicle.Fields;
import dev.mcmod.aerocore.api.vehicle.MassProperties;
import dev.mcmod.aerocore.api.vehicle.Mount;
import dev.mcmod.aerocore.api.vehicle.Part;
import dev.mcmod.aerocore.api.vehicle.PartDesign;
import dev.mcmod.aerocore.api.vehicle.PartTypes;
import dev.mcmod.aerocore.api.vehicle.VehicleBlueprint;
import dev.mcmod.aerocore.api.vehicle.part.BallastTankPart;
import dev.mcmod.aerocore.api.vehicle.part.HullPart;
import dev.mcmod.aerocore.neoforge.AeroCore;
import net.minecraft.core.BlockPos;
import net.minecraft.gametest.framework.GameTest;
import net.minecraft.gametest.framework.GameTestHelper;
import net.neoforged.neoforge.gametest.PrefixGameTestTemplate;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/** 0.44 (M4): submerged HullPart + BallastTankPart dive test in a live Minecraft water pool. */
@PrefixGameTestTemplate(false)
public final class SubmarineGameTests {
    private static boolean registered;

    private static synchronized void ensureRegistered() {
        if (registered) { return; }
        PartTypes.register("aerocore:test_sub_hull", f -> new TestSubHull());
        PartTypes.register("aerocore:test_ballast", f -> new TestBallast());
        registered = true;
    }

    private static SlenderHull miniSubHull() {
        List<HullSection> secs = new ArrayList<>();
        for (int i = 0; i < 9; i++) {
            double u = i / 8.0;
            double x = (u - 0.5) * 4.2;
            double r = Math.max(0.04, 0.65 * Math.pow(Math.sin(Math.PI * Math.clamp(u, 0.01, 0.99)), 0.72));
            secs.add(HullSection.ellipse(x, r, 0.0, r, 12));
        }
        return new SlenderHull(secs);
    }

    private record TestSubHull() implements PartDesign {
        @Override public String type() { return "aerocore:test_sub_hull"; }
        @Override public String name() { return "mini sub hull"; }
        @Override public List<DesignIssue> check() { return List.of(); }
        @Override public Map<String, Object> parameters() { return Fields.object(); }
        @Override public Part compile() {
            SlenderHull h = miniSubHull();
            double vol = h.particulars(5.0).volumeM3();
            double kg = vol * 1000.0 * 0.85;
            return new HullPart(this, h, HullModel.Type.SUBMERGED, kg, 0, 3,
                    MassProperties.of(kg, new Vec3d(0, -0.15, 0), InertiaTensor.box(kg, new Vec3d(3.8, 1.2, 1.2))), List.of());
        }
    }

    private record TestBallast() implements PartDesign {
        @Override public String type() { return "aerocore:test_ballast"; }
        @Override public String name() { return "mini ballast"; }
        @Override public List<DesignIssue> check() { return List.of(); }
        @Override public Map<String, Object> parameters() { return Fields.object(); }
        @Override public Part compile() {
            return new BallastTankPart(this, 1.6, 2.0, 2.0, 20.0, 2.0, 0.0,
                    MassProperties.of(80, Vec3d.ZERO, InertiaTensor.box(80, new Vec3d(0.8, 0.6, 0.6))), List.of(), List.of());
        }
    }

    @GameTest(templateNamespace = AeroCore.MOD_ID, template = "hull_pool", timeoutTicks = 120, batch = "aerocore_sub")
    public static void submarineFloodsBallastAndDivesInPool(GameTestHelper h) {
        ensureRegistered();
        // Guarantee a deep 6-block water basin regardless of hull_pool's default surface height
        for (int x = 2; x <= 14; x++) {
            for (int z = 2; z <= 14; z++) {
                h.setBlock(new BlockPos(x, 0, z), net.minecraft.world.level.block.Blocks.STONE);
                boolean wall = x == 2 || x == 14 || z == 2 || z == 14;
                for (int y = 1; y <= 6; y++) {
                    h.setBlock(new BlockPos(x, y, z), wall
                            ? net.minecraft.world.level.block.Blocks.STONE
                            : net.minecraft.world.level.block.Blocks.WATER);
                }
            }
        }
        BlockPos c = h.absolutePos(new BlockPos(8, 5, 8));
        VehicleBlueprint bp = new VehicleBlueprint("mini-sub", List.of(
                new VehicleBlueprint.Entry("hull", new TestSubHull(), Mount.ORIGIN),
                new VehicleBlueprint.Entry("ballast", new TestBallast(), Mount.ORIGIN, List.of(Binding.of("target_fill", "ballast")))
        ), List.of());
        PartVehicle sub = VehicleRegistry.PART_VEHICLE.get().create(h.getLevel());
        h.assertTrue(sub != null, "sub created");
        sub.setBlueprint(bp, new Vec3d(c.getX() + 0.5, c.getY() + 0.2, c.getZ() + 0.5), Orientation.IDENTITY);
        sub.setControl("ballast", 1.0);
        h.getLevel().addFreshEntity(sub);
        double y0 = sub.getY();

        h.runAfterDelay(35, () -> {
            double fill = sub.vehicleState().diagnostics().get("ballast").getOrDefault("fill", 0.0);
            h.assertTrue(fill > 0.5, "ballast tank flooded in pool: " + fill);
            h.assertTrue(sub.getY() < y0 - 0.6, "sub sank below initial waterline: " + sub.getY() + " vs " + y0);
            sub.discard();
            h.succeed();
        });
    }
}
