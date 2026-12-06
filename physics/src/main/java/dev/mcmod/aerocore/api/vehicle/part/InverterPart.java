package dev.mcmod.aerocore.api.vehicle.part;

import dev.mcmod.aerocore.api.CollisionSphere;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.damage.Wear;
import dev.mcmod.aerocore.api.vehicle.DesignIssue;
import dev.mcmod.aerocore.api.vehicle.MassProperties;
import dev.mcmod.aerocore.api.vehicle.Part;
import dev.mcmod.aerocore.api.vehicle.PartAfter;
import dev.mcmod.aerocore.api.vehicle.PartDesign;
import dev.mcmod.aerocore.api.vehicle.PartStep;

import java.util.List;
import java.util.Objects;

/**
 * Power-electronics DC/AC traction inverter &amp; optional rheostatic dynamic-brake chopper (0.44, M2).
 * Tracks switching + conduction heat losses on a named DC bus, dissipates excess regenerative braking power through
 * its brake resistor sink (when {@code brakeResistorW > 0}, crucial for downhill EVs at 100 % SoC and M6 rail
 * locomotives), exposes PWM carrier frequency for {@link dev.mcmod.aerocore.api.acoustics.MotorNoise} and wears gently
 * under thermal/power load.
 */
public final class InverterPart implements Part {
    public static final String INVERTER = "inverter";
    private static final double REF_TEMP_K = 298.15;
    private static final double SPECIFIC_HEAT = 880.0;   // aluminium heatsink + power module

    private final PartDesign design;
    private final String bus;
    private final double ratedPowerW;
    private final double nominalVoltageV;
    private final double peakEfficiency;
    private final double carrierHz;
    private final double brakeResistorW;
    private final double coolingWPerK;
    private final double lifeS;
    private final MassProperties mass;
    private final List<CollisionSphere> collision;
    private final List<DesignIssue> issues;
    private final boolean wears;

    private record Carry(double tempK, double ambientK, double standbyLossW, double used) {}

    public InverterPart(PartDesign design, String bus, double ratedPowerW, double nominalVoltageV,
                        double peakEfficiency, double carrierHz, double brakeResistorW, double coolingWPerK,
                        double lifeS, MassProperties mass, List<CollisionSphere> collision,
                        List<DesignIssue> issues, boolean wears) {
        this.design = Objects.requireNonNull(design, "design");
        this.bus = Objects.requireNonNull(bus, "bus");
        if (!(ratedPowerW > 0) || !(nominalVoltageV > 0) || !(peakEfficiency > 0.5 && peakEfficiency <= 0.999)
                || !(carrierHz >= 0) || !(brakeResistorW >= 0) || !(coolingWPerK >= 0)) {
            throw new IllegalArgumentException("Invalid inverter parameters");
        }
        this.ratedPowerW = ratedPowerW;
        this.nominalVoltageV = nominalVoltageV;
        this.peakEfficiency = peakEfficiency;
        this.carrierHz = carrierHz;
        this.brakeResistorW = brakeResistorW;
        this.coolingWPerK = coolingWPerK;
        this.lifeS = lifeS > 0 ? lifeS : 3600.0 * 15_000.0;
        this.mass = Objects.requireNonNull(mass, "mass");
        this.collision = List.copyOf(collision);
        this.issues = List.copyOf(issues);
        this.wears = wears;
    }

    public String bus() { return bus; }
    public double ratedPowerW() { return ratedPowerW; }
    public double nominalVoltageV() { return nominalVoltageV; }
    public double peakEfficiency() { return peakEfficiency; }
    public double carrierHz() { return carrierHz; }
    public double brakeResistorW() { return brakeResistorW; }

    @Override public PartDesign design() { return design; }
    @Override public MassProperties mass() { return mass; }
    @Override public List<CollisionSphere> collision() { return collision; }
    @Override public List<DesignIssue> issues() { return issues; }
    @Override public List<String> conditions() { return wears ? List.of(INVERTER) : List.of(); }
    @Override public int internalStates() { return 1; }
    @Override public double[] initialInternals() { return new double[]{REF_TEMP_K}; }

    @Override public void loads(PartStep step) {
        double aAir = step.environment().point(step.point(Vec3d.ZERO)).air().speedOfSoundMps();
        double ambientK = aAir < 600 ? Math.clamp(aAir * aAir / (1.4 * 287.05), 210.0, 340.0) : 288.15;
        double tempK = step.internal(0);
        if (!(tempK > 150)) { tempK = ambientK; }
        double used = wears ? step.used(0) : 0.0;
        if (brakeResistorW > 0) {
            step.electricSink(bus, brakeResistorW * Math.max(0.2, 1.0 - 0.5 * used));
        }
        // Conduction + switching loss scaled by previous bus demand (capped at ratedPowerW).
        double prevDemand = Math.min(ratedPowerW * 1.5, step.electricDemandW(bus));
        double eff = Math.max(0.75, peakEfficiency - 0.04 * used);
        double lossW = prevDemand > 10.0 ? prevDemand * (1.0 - eff) / eff : 0.0;
        if (lossW > 0) { step.electricDemand(bus, lossW); }
        step.carry(new Carry(tempK, ambientK, lossW, used));
    }

    @Override public void after(PartAfter step) {
        if (!(step.carried() instanceof Carry c)) { return; }
        double sinkW = brakeResistorW * step.electricSinkLoad(bus);
        double heatW = c.standbyLossW() * step.electricDemandShare(bus) + 0.15 * sinkW;
        double cTh = Math.max(1000.0, mass.massKg() * SPECIFIC_HEAT);
        double alpha = coolingWPerK * step.dt() / cTh;
        double nextTempK = Math.clamp((c.tempK() + heatW * step.dt() / cTh + alpha * c.ambientK()) / (1.0 + alpha), 223.15, 423.15);
        step.setInternal(0, nextTempK);
        if (wears && heatW > 5.0) {
            double loadRatio = Math.min(2.0, step.electricDemandW(bus) / ratedPowerW);
            double hot = nextTempK > 343.15 ? 2.5 : 1.0;
            step.wear(0, Wear.running(step.dt(), lifeS, 1.0, 0.0, loadRatio, 2.0) * hot);
        }
        step.diagnostic("lossW", c.standbyLossW());
        step.diagnostic("brakeSinkW", sinkW);
        step.diagnostic("carrierHz", carrierHz);
        step.diagnostic("tempC", nextTempK - 273.15);
        if (wears) { step.diagnostic("inverterUsed", step.used(0)); }
    }
}
