package dev.mcmod.aerocore.api.vehicle.part;

import dev.mcmod.aerocore.api.CollisionSphere;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.damage.Wear;
import dev.mcmod.aerocore.api.power.FuelCell;
import dev.mcmod.aerocore.api.vehicle.DesignIssue;
import dev.mcmod.aerocore.api.vehicle.MassProperties;
import dev.mcmod.aerocore.api.vehicle.Part;
import dev.mcmod.aerocore.api.vehicle.PartAfter;
import dev.mcmod.aerocore.api.vehicle.PartDesign;
import dev.mcmod.aerocore.api.vehicle.PartStep;

import java.util.List;
import java.util.Objects;
import java.util.Set;

/**
 * PEM hydrogen fuel cell stack runtime part (0.44, M2): draws gaseous or liquid hydrogen via {@link PartStep#burn}
 * and supplies dispatchable DC electrical power onto a named bus ({@code bus}), following the polarization curve and
 * exact Faraday stoichiometry of {@link FuelCell}. Dynamic air-compressor ramp ({@code rampTimeS}) prevents unreal
 * instantaneous jumps; a small buffer battery absorbs transient spikes and regen.
 *
 * <p>Internal states: {@code [0]} temperature (K), {@code [1]} current net output power (W, ramped).
 */
public final class FuelCellPart implements Part {
    public static final String STACK = "stack";
    public static final Set<String> HYDROGEN_FUELS = Set.of("hydrogen", "liquid_hydrogen");

    private final PartDesign design;
    private final FuelCell stack;
    private final String bus;
    private final Set<String> fuels;
    private final double rampTimeS;
    private final double coolingWPerK;
    private final double lifeS;
    private final MassProperties mass;
    private final List<CollisionSphere> collision;
    private final List<DesignIssue> issues;
    private final boolean wears;

    private record Carry(double offeredW, double tempK, double ambientK, double used, double supplyFrac) {}

    public FuelCellPart(PartDesign design, FuelCell stack, String bus, Set<String> fuels, double rampTimeS,
                        double coolingWPerK, double lifeS, MassProperties mass, List<CollisionSphere> collision,
                        List<DesignIssue> issues, boolean wears) {
        this.design = Objects.requireNonNull(design, "design");
        this.stack = Objects.requireNonNull(stack, "stack");
        this.bus = Objects.requireNonNull(bus, "bus");
        this.fuels = Set.copyOf(fuels == null || fuels.isEmpty() ? HYDROGEN_FUELS : fuels);
        this.rampTimeS = Math.max(0.05, rampTimeS);
        this.coolingWPerK = Math.max(10.0, coolingWPerK);
        this.lifeS = lifeS > 0 ? lifeS : 3600.0 * 6000.0;
        this.mass = Objects.requireNonNull(mass, "mass");
        this.collision = List.copyOf(collision);
        this.issues = List.copyOf(issues);
        this.wears = wears;
    }

    public FuelCell stack() { return stack; }
    public String bus() { return bus; }
    public Set<String> fuels() { return fuels; }

    @Override public PartDesign design() { return design; }
    @Override public MassProperties mass() { return mass; }
    @Override public List<CollisionSphere> collision() { return collision; }
    @Override public List<DesignIssue> issues() { return issues; }
    @Override public List<String> inputs() { return List.of("enable"); }
    @Override public List<String> conditions() { return wears ? List.of(STACK) : List.of(); }
    @Override public int internalStates() { return 2; }
    @Override public double[] initialInternals() { return new double[]{FuelCell.OPERATING_TEMP_K, 0.0}; }

    @Override public void loads(PartStep step) {
        double aAir = step.environment().point(step.point(Vec3d.ZERO)).air().speedOfSoundMps();
        double ambientK = aAir < 600 ? Math.clamp(aAir * aAir / (1.4 * 287.05), 210.0, 340.0) : 288.15;
        double tempK = step.internal(0);
        if (!(tempK > 150)) { tempK = ambientK; }
        double prevPowerW = Math.max(0.0, step.internal(1));
        double used = wears ? step.used(0) : 0.0;
        boolean enabled = step.input("enable", 1.0) >= 0.5;
        double supplyFrac = step.fuelSupply();
        double peakW = enabled ? stack.maxNetPowerW(tempK, used) : 0.0;
        // Smooth air-compressor slew rate up to peakW (down is slightly faster).
        double maxStepUp = stack.ratedPowerW() * step.dt() / rampTimeS;
        double offerCapW = Math.min(peakW, prevPowerW + maxStepUp);
        // Gate offered power by last step's hydrogen supply so an empty tank drops to 0 cleanly.
        double offeredW = offerCapW * supplyFrac;
        double vNom = stack.cells() * 0.72;
        if (offeredW > 1.0) {
            step.electricSupply(bus, offeredW, vNom, true);
        }
        // Burn hydrogen corresponding to previous solved load; probe gently while starved so refuelling wakes it cleanly.
        double burnTargetW = enabled ? Math.max(prevPowerW, step.electricDemandW(bus) > 10.0 ? Math.min(offerCapW, 0.02 * stack.ratedPowerW()) : 0.0) : 0.0;
        if (burnTargetW > 1.0) {
            FuelCell.OperatingPoint op = stack.solveForNetPower(burnTargetW, tempK, used);
            if (op.h2KgPerS() > 0) { step.burn(fuels, op.h2KgPerS()); }
        } else if (enabled && supplyFrac < 0.5) {
            step.burn(fuels, 1e-6);
        }
        step.carry(new Carry(offeredW, tempK, ambientK, used, supplyFrac));
    }

    @Override public void after(PartAfter step) {
        if (!(step.carried() instanceof Carry c)) { return; }
        double genLoad = step.electricGenLoad(bus);
        double netW = c.offeredW() * genLoad;
        step.setInternal(1, netW);
        FuelCell.OperatingPoint op = netW > 1.0 ? stack.solveForNetPower(netW, c.tempK(), c.used()) : FuelCell.OperatingPoint.OFF;
        double nextTempK = stack.stepTemperatureK(c.tempK(), c.ambientK(), op.heatW(), coolingWPerK, step.dt());
        step.setInternal(0, nextTempK);
        if (wears && netW > 1.0) {
            double loadFrac = Math.min(1.5, netW / stack.ratedPowerW());
            step.wear(0, Wear.running(step.dt(), lifeS, 1.0, 0.0, loadFrac, 1.5));
        }
        step.diagnostic("netPowerW", op.netPowerW());
        step.diagnostic("grossPowerW", op.grossPowerW());
        step.diagnostic("parasiticW", op.parasiticW());
        step.diagnostic("stackVoltageV", op.stackVoltageV());
        step.diagnostic("currentA", op.currentA());
        step.diagnostic("h2KgPerS", op.h2KgPerS());
        step.diagnostic("efficiencyLhv", op.netEfficiencyLhv());
        step.diagnostic("heatW", op.heatW());
        step.diagnostic("tempC", nextTempK - 273.15);
        step.diagnostic("fuelSupply", c.supplyFrac());
        if (wears) { step.diagnostic("stackUsed", step.used(0)); }
    }
}
