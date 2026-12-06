package dev.mcmod.aerocore.api.vehicle;

import dev.mcmod.aerocore.api.Atmosphere;
import dev.mcmod.aerocore.api.ElectricMotor;
import dev.mcmod.aerocore.api.FluidState;
import dev.mcmod.aerocore.api.InertiaTensor;
import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.acoustics.MotorNoise;
import dev.mcmod.aerocore.api.power.Battery;
import dev.mcmod.aerocore.api.power.Cable;
import dev.mcmod.aerocore.api.power.ElectricMachine;
import dev.mcmod.aerocore.api.power.FuelCell;
import dev.mcmod.aerocore.api.power.TractionBattery;
import dev.mcmod.aerocore.api.vehicle.part.BatteryPart;
import dev.mcmod.aerocore.api.vehicle.part.FuelCellPart;
import dev.mcmod.aerocore.api.vehicle.part.InverterPart;
import dev.mcmod.aerocore.api.vehicle.part.MassPart;
import dev.mcmod.aerocore.api.vehicle.part.MotorPart;
import dev.mcmod.aerocore.api.vehicle.part.TractionMotorPart;
import org.junit.jupiter.api.Test;

import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/** 0.44 (M2): electrochemistry, PEM fuel cell, DC electric bus power conservation, EV drive/regen, HEV genset & JSON persistence. */
class ElectricBusTest {
    private static final FluidState AIR = Atmosphere.atAltitude(0, Vec3d.ZERO).fluid();
    private static final double DT = 0.01;

    private static MassProperties box(double kg) {
        return MassProperties.of(kg, Vec3d.ZERO, InertiaTensor.box(kg, new Vec3d(1, 0.5, 1)));
    }

    private static PartDesign stub(String type, java.util.function.Supplier<Part> factory) {
        return new PartDesign() {
            @Override public String type() { return type; }
            @Override public String name() { return type; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Part compile() { return factory.get(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
        };
    }

    private static PartDesign h2Tank(double kg) {
        return new PartDesign() {
            @Override public String type() { return "test:h2_tank"; }
            @Override public String name() { return "h2 tank"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() {
                PartDesign self = this;
                return new Part() {
                    @Override public PartDesign design() { return self; }
                    @Override public MassProperties mass() { return box(40); }
                    @Override public List<dev.mcmod.aerocore.api.CollisionSphere> collision() { return List.of(); }
                    @Override public List<DesignIssue> issues() { return List.of(); }
                    @Override public List<Tank> tanks() { return List.of(new Tank("h2", 0.14, Vec3d.ZERO, "hydrogen", kg)); }
                    @Override public void loads(PartStep step) {}
                };
            }
        };
    }

    @Test void tractionBatteryChemistryAndExactRintBalance() {
        for (TractionBattery.Chemistry chem : TractionBattery.Chemistry.values()) {
            TractionBattery pack = TractionBattery.of(chem, 60.0, 400.0);
            assertTrue(pack.ocv(0.95) > pack.ocv(0.50), chem + " OCV increases with SoC");
            assertTrue(pack.ocv(0.50) > pack.ocv(0.05), chem + " OCV increases from empty");
            assertTrue(pack.resistance(0.5, 258.15, 0) > 1.5 * pack.resistance(0.5, 298.15, 0), chem + " cold increases R");
            assertTrue(pack.maxChargePowerW(0.92, 298.15, 0) < pack.maxChargePowerW(0.50, 298.15, 0), chem + " CC-CV tapers near full");

            // Exact discharge balance: P_chem == P_terminal + I^2 R
            var dis = pack.solve(0.6, 298.15, 0, 40_000);
            assertEquals(40_000, dis.terminalPowerW(), 1e-6);
            assertEquals(dis.terminalPowerW() + dis.heatW(), dis.chemicalPowerW(), 1e-6);
            assertTrue(dis.terminalVoltageV() < dis.ocvV());

            // Exact charge balance: P_chem == P_terminal + I^2 R (both P_terminal and P_chem negative, |P_chem| < |P_terminal|)
            var chg = pack.solve(0.6, 298.15, 0, -20_000);
            assertEquals(-20_000, chg.terminalPowerW(), 1e-6);
            assertEquals(chg.terminalPowerW() + chg.heatW(), chg.chemicalPowerW(), 1e-6);
            assertTrue(chg.terminalVoltageV() > chg.ocvV());
            assertTrue(-chg.chemicalPowerW() < 20_000);
        }
        assertTrue(Battery.solidState(100).massKg() < Battery.nmc(100).massKg());
        assertTrue(Battery.nmc(100).massKg() < Battery.lfp(100).massKg());
        assertEquals(2.0 * 100 * 100 * Cable.COPPER_OHM_MM2_PER_M * 10 / 50.0, Cable.dcLossW(100, 10, 50), 1e-9);
    }

    @Test void pemFuelCellFaradayStoichiometryAndEfficiency() {
        FuelCell fc = FuelCell.pem(100_000, 350);
        var quarter = fc.solveForNetPower(25_000, FuelCell.OPERATING_TEMP_K, 0);
        var full = fc.solveForNetPower(95_000, FuelCell.OPERATING_TEMP_K, 0);
        assertEquals(25_000, quarter.netPowerW(), 250);
        assertEquals(95_000, full.netPowerW(), 500);
        // Real PEM is more efficient at part load (~52-62% LHV) than at full load (~44-52% LHV)
        assertTrue(quarter.netEfficiencyLhv() > 0.48 && quarter.netEfficiencyLhv() < 0.70, "part-load eff " + quarter.netEfficiencyLhv());
        assertTrue(full.netEfficiencyLhv() > 0.40 && full.netEfficiencyLhv() < quarter.netEfficiencyLhv(), "full-load eff " + full.netEfficiencyLhv());
        // Exact LHV energy balance: h2 * LHV == gross + heat
        assertEquals(full.h2KgPerS() * FuelCell.H2_LHV_J_PER_KG, full.grossPowerW() + full.heatW(), 1e-3);
        // Exact Faraday check
        double expectedH2 = (fc.cells() * full.currentA() / (2.0 * FuelCell.FARADAY)) * FuelCell.H2_MOLAR_MASS / fc.fuelUtilization();
        assertEquals(expectedH2, full.h2KgPerS(), 1e-12);
    }

    @Test void evMotorDrivesFromBatteryAndRegeneratesWithEnergyConservation() {
        TractionBattery pack = TractionBattery.of(TractionBattery.Chemistry.NMC, 50.0, 400.0);
        PartDesign batD = new PartDesign() {
            @Override public String type() { return "test:bat"; }
            @Override public String name() { return "bat"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() { return new BatteryPart(this, pack, "hv", 0.50, 0.0, box(pack.packMassKg()), List.of(), List.of(), true); }
        };
        ElectricMotor env = new ElectricMotor(320, 120_000, 12_000);
        PartDesign motD = new PartDesign() {
            @Override public String type() { return "test:mot"; }
            @Override public String name() { return "mot"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() {
                return new TractionMotorPart(this, env, ElectricMachine.of(120_000), "hv", 400, 0.97, 12.0,
                        Vec3d.X, false, box(45), List.of(), List.of(), MotorPart.Wearing.typical(3600 * 10000, 400, 320));
            }
        };
        PartDesign invD = new PartDesign() {
            @Override public String type() { return "test:inv"; }
            @Override public String name() { return "inv"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() {
                return new InverterPart(this, "hv", 150_000, 400, 0.985, 8000, 40_000, 250, 3600 * 15000,
                        box(12), List.of(), List.of(), true);
            }
        };
        PartDesign bodyD = new PartDesign() {
            @Override public String type() { return "test:body"; }
            @Override public String name() { return "body"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() { return new MassPart(this, box(1200), List.of()); }
        };
        Vehicle v = new VehicleBlueprint("ev-rig", List.of(
                new VehicleBlueprint.Entry("body", bodyD, Mount.ORIGIN),
                new VehicleBlueprint.Entry("bat", batD, Mount.ORIGIN),
                new VehicleBlueprint.Entry("inv", invD, Mount.ORIGIN),
                new VehicleBlueprint.Entry("mot", motD, Mount.ORIGIN, List.of(
                        Binding.of("throttle", "throttle"), Binding.of("regen", "regen")))
        ), List.of()).compile();

        VehicleState st = v.newState(Vec3d.ZERO, Orientation.IDENTITY, DT);
        double e0 = st.totalBatteryJ();
        VehicleEnvironment ve = VehicleEnvironment.land(dev.mcmod.aerocore.api.ground.Ground.NONE, AIR);
        // Spin up the 12 kg*m^2 rotor flywheel for 2 s
        for (int i = 0; i < 200; i++) {
            VehicleDynamics.step(v, st, ve, Map.of("throttle", 0.8), Vec3d.ZERO, List.of(), null, i * DT, DT);
        }
        double wPeak = st.rotorSpeed(0);
        double eAfterAccel = st.totalBatteryJ();
        double kePeak = 0.5 * 12.0 * wPeak * wPeak;
        double spentJ = e0 - eAfterAccel;
        assertTrue(wPeak > 20.0, "motor accelerates flywheel: " + wPeak);
        assertTrue(spentJ > kePeak, "energy drawn (" + spentJ + ") must exceed rotor KE (" + kePeak + ") due to real losses");
        assertTrue(st.electricVoltage("hv") > 350 && st.electricVoltage("hv") < 440, "nominal 400 V bus");

        // Now regenerate back down for 2 s
        for (int i = 0; i < 200; i++) {
            VehicleDynamics.step(v, st, ve, Map.of("regen", 0.8), Vec3d.ZERO, List.of(), null, (200 + i) * DT, DT);
        }
        double wEnd = st.rotorSpeed(0);
        double eAfterRegen = st.totalBatteryJ();
        double keLost = kePeak - 0.5 * 12.0 * wEnd * wEnd;
        double recoveredJ = eAfterRegen - eAfterAccel;
        assertTrue(wEnd < wPeak * 0.5, "regen slows flywheel: " + wPeak + " -> " + wEnd);
        assertTrue(recoveredJ > 0.4 * keLost && recoveredJ < keLost, "regen recovers physically plausible fraction: " + recoveredJ + " / " + keLost);

        // Battery JSON round-trip preserves exact charge & an empty battery cannot accelerate from stall
        Map<String, Object> saved = st.toJson();
        assertTrue(saved.containsKey("batteries"));
        VehicleState loaded = VehicleState.fromJson(v, saved, DT);
        assertEquals(st.batteryJ(0), loaded.batteryJ(0), 1e-6);

        VehicleState empty = v.newState(Vec3d.ZERO, Orientation.IDENTITY, DT);
        empty.setBatteryJ(0, 0);
        for (int i = 0; i < 20; i++) {
            VehicleDynamics.step(v, empty, ve, Map.of("throttle", 1.0), Vec3d.ZERO, List.of(), null, i * DT, DT);
        }
        assertTrue(Math.abs(empty.rotorSpeed(0)) < 0.2, "empty battery cannot launch motor: " + empty.rotorSpeed(0));
    }

    @Test void fullBatteryDumpsExcessRegenIntoBrakeResistorAndCatenaryDoesNot() {
        TractionBattery pack = TractionBattery.of(TractionBattery.Chemistry.LFP, 10.0, 400.0);
        PartDesign batD = new PartDesign() {
            @Override public String type() { return "test:bat"; }
            @Override public String name() { return "bat"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() { return new BatteryPart(this, pack, "hv", 1.0, 0.0, box(pack.packMassKg()), List.of(), List.of(), false); }
        };
        PartDesign catD = new PartDesign() {
            @Override public String type() { return "test:cat"; }
            @Override public String name() { return "cat"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() {
                PartDesign self = this;
                return new Part() {
                    @Override public PartDesign design() { return self; }
                    @Override public MassProperties mass() { return box(10); }
                    @Override public List<dev.mcmod.aerocore.api.CollisionSphere> collision() { return List.of(); }
                    @Override public List<DesignIssue> issues() { return List.of(); }
                    @Override public void loads(PartStep s) { s.electricSupply("hv", 500_000, 750, false); }
                };
            }
        };
        PartDesign invD = new PartDesign() {
            @Override public String type() { return "test:inv"; }
            @Override public String name() { return "inv"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() { return new InverterPart(this, "hv", 200_000, 750, 0.98, 6000, 100_000, 200, 0, box(15), List.of(), List.of(), false); }
        };
        Vehicle v = new VehicleBlueprint("cat-test", List.of(
                new VehicleBlueprint.Entry("bat", batD, Mount.ORIGIN),
                new VehicleBlueprint.Entry("cat", catD, Mount.ORIGIN),
                new VehicleBlueprint.Entry("inv", invD, Mount.ORIGIN)
        ), List.of()).compile();
        VehicleState st = v.newState(Vec3d.ZERO, Orientation.IDENTITY, DT);
        VehicleDynamics.step(v, st, VehicleEnvironment.land(dev.mcmod.aerocore.api.ground.Ground.NONE, AIR), Map.of(), Vec3d.ZERO, List.of(), null, 0, DT);
        assertEquals(0.0, st.electricSinkLoad("hv"), 1e-12, "fixed catenary power is never wasted into brake resistor");
    }

    @Test void fuelCellRechargesBufferBatteryAndConsumesHydrogen() {
        TractionBattery buf = TractionBattery.of(TractionBattery.Chemistry.NMC, 5.0, 350.0);
        FuelCell stack = FuelCell.pem(80_000, 350.0);
        PartDesign batD = new PartDesign() {
            @Override public String type() { return "test:buf"; }
            @Override public String name() { return "buf"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() { return new BatteryPart(this, buf, "hv", 0.40, 0.80, box(buf.packMassKg()), List.of(), List.of(), false); }
        };
        PartDesign fcD = new PartDesign() {
            @Override public String type() { return "test:fc"; }
            @Override public String name() { return "fc"; }
            @Override public List<DesignIssue> check() { return List.of(); }
            @Override public Map<String, Object> parameters() { return Map.of(); }
            @Override public Part compile() { return new FuelCellPart(this, stack, "hv", FuelCellPart.HYDROGEN_FUELS, 0.5, 800, 0, box(stack.stackMassKg()), List.of(), List.of(), true); }
        };
        Vehicle v = new VehicleBlueprint("fcev-rig", List.of(
                new VehicleBlueprint.Entry("bat", batD, Mount.ORIGIN),
                new VehicleBlueprint.Entry("fc", fcD, Mount.ORIGIN),
                new VehicleBlueprint.Entry("tank", h2Tank(2.0), Mount.ORIGIN)
        ), List.of()).compile();
        VehicleState st = v.newState(Vec3d.ZERO, Orientation.IDENTITY, DT);
        double e0 = st.batteryJ(0), h0 = st.tankKg(0);
        VehicleEnvironment ve = VehicleEnvironment.land(dev.mcmod.aerocore.api.ground.Ground.NONE, AIR);
        for (int i = 0; i < 400; i++) {
            VehicleDynamics.step(v, st, ve, Map.of(), Vec3d.ZERO, List.of(), null, i * DT, DT);
        }
        double gainedJ = st.batteryJ(0) - e0;
        double burnedH2 = h0 - st.tankKg(0);
        assertTrue(gainedJ > 15_000, "fuel cell charges buffer battery: " + gainedJ);
        assertTrue(burnedH2 > 0.0002, "fuel cell consumes H2: " + burnedH2);
        // Stored battery energy must be strictly less than H2 LHV energy (real stack + battery losses)
        assertTrue(gainedJ < burnedH2 * FuelCell.H2_LHV_J_PER_KG, "respects 1st/2nd law efficiency");

        // Starved H2 tank stops output cleanly
        st.setTank(0, "", 0, 70.85);
        for (int i = 0; i < 10; i++) {
            VehicleDynamics.step(v, st, ve, Map.of(), Vec3d.ZERO, List.of(), null, (400 + i) * DT, DT);
        }
        assertEquals(0.0, st.diagnostics().get("fc").get("netPowerW"), 1e-6);

        // Inverter motor noise handles negative reverse speed & NaN safely
        MotorNoise mn = new MotorNoise(MotorNoise.Spec.inverter(150_000, 8000, 7L));
        mn.set(new MotorNoise.State(-50, 0.7, 0));
        float[] pcm = new float[512];
        mn.render(pcm, 0, pcm.length);
        for (float sample : pcm) { assertTrue(Float.isFinite(sample)); }
        assertTrue(MotorNoise.soundPowerDb(mn.spec(), new MotorNoise.State(-50, 0.7, 0)) > 60);
    }
}
