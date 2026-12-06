package dev.mcmod.aerocore.neoforge.vehicle;

import dev.mcmod.aerocore.api.InertiaTensor;
import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.power.TractionBattery;
import dev.mcmod.aerocore.api.vehicle.DesignIssue;
import dev.mcmod.aerocore.api.vehicle.Fields;
import dev.mcmod.aerocore.api.vehicle.MassProperties;
import dev.mcmod.aerocore.api.vehicle.Mount;
import dev.mcmod.aerocore.api.vehicle.Part;
import dev.mcmod.aerocore.api.vehicle.PartDesign;
import dev.mcmod.aerocore.api.vehicle.PartTypes;
import dev.mcmod.aerocore.api.vehicle.VehicleBlueprint;
import dev.mcmod.aerocore.api.vehicle.part.BatteryPart;
import dev.mcmod.aerocore.neoforge.AeroCore;
import net.minecraft.core.BlockPos;
import net.minecraft.gametest.framework.GameTest;
import net.minecraft.gametest.framework.GameTestHelper;
import net.minecraft.nbt.CompoundTag;
import net.minecraft.world.level.block.Blocks;
import net.neoforged.neoforge.gametest.PrefixGameTestTemplate;

import java.util.List;
import java.util.Map;

/** 0.44 (M2): PartVehicle battery API, external charging and NBT save/load round-trip. */
@PrefixGameTestTemplate(false)
public final class ElectricGameTests {
    private static final String TEST_BAT_TYPE = "aerocore:test_battery";
    private static boolean registered;

    private static synchronized void ensureRegistered() {
        if (registered) { return; }
        PartTypes.register(TEST_BAT_TYPE, f -> new TestBat(f.number("kwh", 20), f.number("init", 0.4)));
        registered = true;
    }

    private record TestBat(double kwh, double init) implements PartDesign {
        @Override public String type() { return TEST_BAT_TYPE; }
        @Override public String name() { return "test battery"; }
        @Override public List<DesignIssue> check() { return List.of(); }
        @Override public Map<String, Object> parameters() { return Fields.object("kwh", kwh, "init", init); }
        @Override public Part compile() {
            TractionBattery pack = TractionBattery.of(TractionBattery.Chemistry.LFP, kwh, 400);
            MassProperties m = MassProperties.of(pack.packMassKg(), Vec3d.ZERO, InertiaTensor.box(pack.packMassKg(), new Vec3d(1.2, 0.4, 1.0)));
            return new BatteryPart(this, pack, "hv", init, 0, m, List.of(), List.of(), true);
        }
    }

    @GameTest(templateNamespace = AeroCore.MOD_ID, template = "probe_empty", batch = "aerocore_electric")
    public static void vehicleBatteryChargesAndSurvivesNbtRoundTrip(GameTestHelper h) {
        ensureRegistered();
        for (int x = 0; x < 5; x++) for (int z = 0; z < 5; z++) { h.setBlock(new BlockPos(x, 0, z), Blocks.STONE); }
        BlockPos o = h.absolutePos(new BlockPos(2, 2, 2));
        VehicleBlueprint bp = new VehicleBlueprint("test-ev",
                List.of(new VehicleBlueprint.Entry("bat", new TestBat(20.0, 0.25), Mount.ORIGIN)), List.of());
        PartVehicle v = VehicleRegistry.PART_VEHICLE.get().create(h.getLevel());
        if (v == null) { throw new AssertionError("no PartVehicle"); }
        v.setBlueprint(bp, new Vec3d(o.getX() + 0.5, o.getY(), o.getZ() + 0.5), Orientation.IDENTITY);
        h.getLevel().addFreshEntity(v);
        h.assertTrue(v.batteryCount() == 1, "one battery store");
        double cap = 20.0 * TractionBattery.J_PER_KWH;
        h.assertTrue(Math.abs(v.batterySoc(0) - 0.25) < 1e-6, "initial SoC 0.25");
        double added = v.chargeBatteries(5.0 * TractionBattery.J_PER_KWH);
        h.assertTrue(Math.abs(added - 5.0 * TractionBattery.J_PER_KWH) < 1.0, "charged 5 kWh");
        h.assertTrue(Math.abs(v.totalBatteryJ() - 10.0 * TractionBattery.J_PER_KWH) < 1.0, "now at 10 kWh");
        // Overcharging clamps to capacity
        double over = v.chargeBatteries(cap * 2.0);
        h.assertTrue(Math.abs(over - 10.0 * TractionBattery.J_PER_KWH) < 1.0, "clamped at full capacity");
        h.assertTrue(Math.abs(v.totalBatterySoc() - 1.0) < 1e-6, "100 % SoC");
        // Discharge back to 65 % and round-trip through NBT
        v.chargeBatteries(-7.0 * TractionBattery.J_PER_KWH);
        double expected = v.batteryJ(0);
        CompoundTag tag = new CompoundTag();
        v.addAdditionalSaveData(tag);
        PartVehicle copy = VehicleRegistry.PART_VEHICLE.get().create(h.getLevel());
        if (copy == null) { throw new AssertionError("no copy"); }
        copy.readAdditionalSaveData(tag);
        h.assertTrue(Math.abs(copy.batteryJ(0) - expected) < 1.0, "NBT restored exact charge: " + copy.batteryJ(0) + " vs " + expected);
        v.discard();
        h.succeed();
    }
}
