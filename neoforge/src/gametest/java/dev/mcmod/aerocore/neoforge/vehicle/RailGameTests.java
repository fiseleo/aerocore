package dev.mcmod.aerocore.neoforge.vehicle;

import dev.mcmod.aerocore.api.InertiaTensor;
import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.rail.AirBrake;
import dev.mcmod.aerocore.api.rail.TrackCurve;
import dev.mcmod.aerocore.api.rail.TrainResistance;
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
import dev.mcmod.aerocore.api.vehicle.part.BogiePart;
import dev.mcmod.aerocore.neoforge.AeroCore;
import net.minecraft.core.BlockPos;
import net.minecraft.gametest.framework.GameTest;
import net.minecraft.gametest.framework.GameTestHelper;
import net.minecraft.world.level.block.Blocks;
import net.neoforged.neoforge.gametest.PrefixGameTestTemplate;

import java.util.List;
import java.util.Map;

/** 0.44 (M6): RAIL_COUPLER forwarding Westinghouse air-brake pipe pressure across coupled rail vehicles. */
@PrefixGameTestTemplate(false)
public final class RailGameTests {
    private static boolean registered;

    private static synchronized void ensureRegistered() {
        if (registered) { return; }
        PartTypes.register("aerocore:test_bogie", f -> new TestBogie());
        registered = true;
    }

    private record TestBogie() implements PartDesign {
        @Override public String type() { return "aerocore:test_bogie"; }
        @Override public String name() { return "test bogie"; }
        @Override public List<DesignIssue> check() { return List.of(); }
        @Override public Map<String, Object> parameters() { return Fields.object(); }
        @Override public Part compile() {
            MassProperties m = MassProperties.of(6000, Vec3d.ZERO, InertiaTensor.box(6000, new Vec3d(2.4, 1.0, 1.8)));
            return new BogiePart(this, TrackCurve.Gauge.STANDARD_1435, 2, 0.45, 2.2, true,
                    900_000, 60_000, 28_000, 10.0, TrainResistance.StockType.PASSENGER_COACH, m, List.of(), List.of());
        }
    }

    @GameTest(templateNamespace = AeroCore.MOD_ID, template = "probe_empty", timeoutTicks = 80, batch = "aerocore_rail")
    public static void railCouplerForwardsBrakePipeAcrossConsist(GameTestHelper h) {
        ensureRegistered();
        for (int x = 0; x < 7; x++) for (int z = 0; z < 5; z++) { h.setBlock(new BlockPos(x, 0, z), Blocks.STONE); }
        BlockPos o = h.absolutePos(new BlockPos(4, 2, 2));
        VehicleBlueprint carBp = new VehicleBlueprint("rail-car", List.of(
                new VehicleBlueprint.Entry("b", new TestBogie(), Mount.ORIGIN,
                        List.of(Binding.of(AirBrake.PIPE_CHANNEL, AirBrake.PIPE_CHANNEL)))
        ), List.of());
        PartVehicle loco = VehicleRegistry.PART_VEHICLE.get().create(h.getLevel());
        PartVehicle coach = VehicleRegistry.PART_VEHICLE.get().create(h.getLevel());
        h.assertTrue(loco != null && coach != null, "created rail cars");
        loco.setBlueprint(carBp, new Vec3d(o.getX() + 0.5, o.getY(), o.getZ() + 0.5), Orientation.IDENTITY);
        coach.setBlueprint(carBp, new Vec3d(o.getX() - 1.5, o.getY(), o.getZ() + 0.5), Orientation.IDENTITY);
        h.getLevel().addFreshEntity(loco);
        h.getLevel().addFreshEntity(coach);

        Couplings.Result r = loco.couple(coach, Coupling.railCoupler(new Vec3d(-1, 0, 0), new Vec3d(1, 0, 0), Math.toRadians(20)));
        h.assertTrue(r == Couplings.Result.OK, "rail coupler joined: " + r);
        loco.setControl(AirBrake.PIPE_CHANNEL, 3.5); // full service brake reduction

        h.runAfterDelay(15, () -> {
            double cyl = coach.vehicleState().diagnostics().get("b").getOrDefault("brakeCylinderBar", 0.0);
            h.assertTrue(cyl > 1.5, "trailing coach air-brake cylinder applied via trainline pipe: " + cyl);
            coach.discard();
            loco.discard();
            h.succeed();
        });
    }
}
