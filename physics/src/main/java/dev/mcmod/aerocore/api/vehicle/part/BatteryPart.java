package dev.mcmod.aerocore.api.vehicle.part;

import dev.mcmod.aerocore.api.CollisionSphere;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.power.TractionBattery;
import dev.mcmod.aerocore.api.vehicle.DesignIssue;
import dev.mcmod.aerocore.api.vehicle.MassProperties;
import dev.mcmod.aerocore.api.vehicle.Part;
import dev.mcmod.aerocore.api.vehicle.PartAfter;
import dev.mcmod.aerocore.api.vehicle.PartDesign;
import dev.mcmod.aerocore.api.vehicle.PartStep;

import java.util.List;
import java.util.Objects;

/**
 * Onboard traction battery pack (0.44, M2): participates on a named DC electric bus ({@code bus}), persisting its
 * stored chemical energy (J) in {@link Part.EnergyStore} so charge survives refits, part reorderings and fault resets.
 * Internal state {@code [0]} is lumped pack temperature (K). Optional {@code charge_target} input (0..1; defaults to
 * {@code defaultChargeTargetSoc}) lets HEV/FCEV/submarine controllers request recharging from dispatchable generators
 * or fuel cells when SoC drops below target.
 */
public final class BatteryPart implements Part {
    public static final String BATTERY = "battery";

    private final PartDesign design;
    private final TractionBattery battery;
    private final String bus;
    private final double initialSoc;
    private final double defaultChargeTargetSoc;
    private final double chargeProportionalBand;
    private final MassProperties mass;
    private final List<CollisionSphere> collision;
    private final List<DesignIssue> issues;
    private final boolean wears;
    private final List<EnergyStore> stores;

    private record Carry(double maxDisW, double maxChgW, double soc, double tempK, double ambientK, double used) {}

    public BatteryPart(PartDesign design, TractionBattery battery, String bus, double initialSoc,
                       double defaultChargeTargetSoc, MassProperties mass, List<CollisionSphere> collision,
                       List<DesignIssue> issues, boolean wears) {
        this.design = Objects.requireNonNull(design, "design");
        this.battery = Objects.requireNonNull(battery, "battery");
        this.bus = Objects.requireNonNull(bus, "bus");
        this.initialSoc = Math.clamp(Double.isFinite(initialSoc) ? initialSoc : 0.8, 0.0, 1.0);
        this.defaultChargeTargetSoc = Math.clamp(Double.isFinite(defaultChargeTargetSoc) ? defaultChargeTargetSoc : 0.0, 0.0, 0.98);
        this.chargeProportionalBand = 0.15;
        this.mass = Objects.requireNonNull(mass, "mass");
        this.collision = List.copyOf(collision);
        this.issues = List.copyOf(issues);
        this.wears = wears;
        this.stores = List.of(new EnergyStore("pack", battery.nominalCapacityJ(), this.initialSoc * battery.nominalCapacityJ(), bus));
    }

    public TractionBattery battery() { return battery; }
    public String bus() { return bus; }

    @Override public PartDesign design() { return design; }
    @Override public MassProperties mass() { return mass; }
    @Override public List<CollisionSphere> collision() { return collision; }
    @Override public List<DesignIssue> issues() { return issues; }
    @Override public List<EnergyStore> energyStores() { return stores; }
    @Override public List<String> inputs() { return List.of("charge_target"); }
    @Override public List<String> conditions() { return wears ? List.of(BATTERY) : List.of(); }
    @Override public int internalStates() { return 1; }
    @Override public double[] initialInternals() { return new double[]{TractionBattery.REF_TEMP_K}; }

    @Override public void loads(PartStep step) {
        double used = wears ? step.used(0) : 0.0;
        double effCapJ = battery.effectiveCapacityJ(used);
        double energyJ = Math.min(step.batteryJ(0), effCapJ);
        double soc = effCapJ > 0 ? Math.clamp(energyJ / effCapJ, 0.0, 1.0) : 0.0;
        double aAir = step.environment().point(step.point(Vec3d.ZERO)).air().speedOfSoundMps();
        double ambientK = aAir < 600 ? Math.clamp(aAir * aAir / (1.4 * 287.05), 210.0, 340.0) : 288.15;
        double tempK = step.internal(0);
        if (!(tempK > 150)) { tempK = ambientK; }
        double maxDisW = battery.maxDischargePowerW(soc, tempK, used);
        double maxChgW = battery.maxChargePowerW(soc, tempK, used);
        // Limit to the energy available / headroom remaining in this substep so chemical energy never overshoots.
        double dt = step.dt();
        if (dt > 0) {
            maxDisW = Math.min(maxDisW, energyJ / dt);
            maxChgW = Math.min(maxChgW, Math.max(0.0, effCapJ - energyJ) / dt);
        }
        double targetSoc = Math.clamp(step.input("charge_target", defaultChargeTargetSoc), 0.0, 0.98);
        double chargeAskW = 0.0;
        if (targetSoc > soc + 1e-4 && maxChgW > 0) {
            double frac = Math.clamp((targetSoc - soc) / chargeProportionalBand, 0.0, 1.0);
            chargeAskW = maxChgW * frac;
        }
        double ocv = battery.ocv(soc);
        step.electricStore(bus, maxDisW, maxChgW, chargeAskW, ocv, energyJ, effCapJ);
        step.carry(new Carry(maxDisW, maxChgW, soc, tempK, ambientK, used));
    }

    @Override public void after(PartAfter step) {
        if (!(step.carried() instanceof Carry c)) { return; }
        double dispatch = step.electricBatteryDispatch(bus);
        double terminalW = dispatch >= 0 ? dispatch * c.maxDisW() : dispatch * c.maxChgW();
        TractionBattery.OperatingPoint op = battery.solve(c.soc(), c.tempK(), c.used(), terminalW);
        double dt = step.dt();
        double effCapJ = battery.effectiveCapacityJ(c.used());
        double energyJ = Math.clamp(step.batteryJ(0) - op.chemicalPowerW() * dt, 0.0, effCapJ);
        step.setBatteryJ(0, energyJ);
        double nextTempK = battery.stepTemperatureK(c.tempK(), c.ambientK(), op.heatW(), dt);
        step.setInternal(0, nextTempK);
        if (wears && Math.abs(op.chemicalPowerW()) > 1e-3) {
            step.wear(0, battery.cycleWear(Math.abs(op.chemicalPowerW()) * dt, c.tempK()));
        }
        double newSoc = effCapJ > 0 ? Math.clamp(energyJ / effCapJ, 0.0, 1.0) : 0.0;
        step.diagnostic("soc", newSoc);
        step.diagnostic("energyKwh", energyJ / TractionBattery.J_PER_KWH);
        step.diagnostic("voltageV", op.terminalVoltageV());
        step.diagnostic("currentA", op.currentA());
        step.diagnostic("powerW", op.terminalPowerW());
        step.diagnostic("heatW", op.heatW());
        step.diagnostic("tempC", nextTempK - 273.15);
        if (wears) { step.diagnostic("batteryUsed", step.used(0)); }
    }
}
