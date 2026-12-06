package dev.mcmod.aerocore.api.vehicle.part;

import dev.mcmod.aerocore.api.CollisionSphere;
import dev.mcmod.aerocore.api.ElectricMotor;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.damage.Wear;
import dev.mcmod.aerocore.api.power.ElectricMachine;
import dev.mcmod.aerocore.api.vehicle.DesignIssue;
import dev.mcmod.aerocore.api.vehicle.MassProperties;
import dev.mcmod.aerocore.api.vehicle.Part;
import dev.mcmod.aerocore.api.vehicle.PartDesign;
import dev.mcmod.aerocore.api.vehicle.PartStep;

import java.util.List;
import java.util.Objects;

/**
 * Four-quadrant electric traction motor / generator connected to a named DC electric bus (0.44, M2):
 * <ul>
 * <li><b>Motoring</b>: positive {@code throttle} drives forward (or reverse when {@code reverse > 0.5} or negative
 *     {@code throttle}), requesting electrical input via {@link ElectricMachine#inputForOutput} and scaling shaft
 *     torque by {@link PartStep#electricDemandShare}.</li>
 * <li><b>Regenerative braking</b>: {@code regen} (0..1) or opposing throttle absorbs shaft kinetic energy, offering
 *     recovered DC power ({@link ElectricMachine#outputForInput}) via {@link PartStep#electricRegen} and producing
 *     retarding torque proportional to {@link PartStep#electricRegenShare} (falls off automatically when batteries
 *     are full and no brake resistor sink is available).</li>
 * <li><b>Generator / range-extender</b>: when {@code generatorMode} is true (or {@code generate > 0}), offers
 *     dispatchable DC power via {@link PartStep#electricSupply} and resists the prime mover proportionally to
 *     {@link PartStep#electricGenLoad}.</li>
 * </ul>
 * Kept separate from {@link MotorPart} so existing pre-0.44 blueprints stay bit-for-bit identical.
 */
public final class TractionMotorPart implements Part {
    public static final String MOTOR = "motor";

    private final PartDesign design;
    private final ElectricMotor envelope;
    private final ElectricMachine machine;
    private final String bus;
    private final double nominalVoltageV;
    private final double driveEfficiency;
    private final double rotorInertiaKgM2;
    private final Vec3d axis;
    private final boolean generatorOnly;
    private final MassProperties mass;
    private final List<CollisionSphere> collision;
    private final List<DesignIssue> issues;
    private final MotorPart.Wearing wearing;

    public TractionMotorPart(PartDesign design, ElectricMotor envelope, ElectricMachine machine, String bus,
                             double nominalVoltageV, double driveEfficiency, double rotorInertiaKgM2, Vec3d axis,
                             boolean generatorOnly, MassProperties mass, List<CollisionSphere> collision,
                             List<DesignIssue> issues, MotorPart.Wearing wearing) {
        this.design = Objects.requireNonNull(design, "design");
        this.envelope = Objects.requireNonNull(envelope, "envelope");
        this.machine = Objects.requireNonNull(machine, "machine");
        this.bus = Objects.requireNonNull(bus, "bus");
        if (!(nominalVoltageV > 0) || !(driveEfficiency > 0 && driveEfficiency <= 1.0) || !(rotorInertiaKgM2 > 0)) {
            throw new IllegalArgumentException("nominalVoltageV, driveEfficiency (0..1] and rotorInertiaKgM2 must be valid");
        }
        this.nominalVoltageV = nominalVoltageV;
        this.driveEfficiency = driveEfficiency;
        this.rotorInertiaKgM2 = rotorInertiaKgM2;
        this.axis = Objects.requireNonNull(axis, "axis").normalized();
        this.generatorOnly = generatorOnly;
        this.mass = Objects.requireNonNull(mass, "mass");
        this.collision = List.copyOf(collision);
        this.issues = List.copyOf(issues);
        this.wearing = wearing;
    }

    public ElectricMotor envelope() { return envelope; }
    public ElectricMachine machine() { return machine; }
    public String bus() { return bus; }
    public boolean generatorOnly() { return generatorOnly; }

    @Override public PartDesign design() { return design; }
    @Override public MassProperties mass() { return mass; }
    @Override public List<CollisionSphere> collision() { return collision; }
    @Override public List<DesignIssue> issues() { return issues; }
    @Override public List<Rotor> rotors() { return List.of(new Rotor("shaft", axis, rotorInertiaKgM2, !generatorOnly)); }
    @Override public List<String> inputs() {
        return generatorOnly ? List.of("generate") : List.of("throttle", "regen", "reverse", "generate");
    }
    @Override public List<String> conditions() { return wearing == null ? List.of() : List.of(MOTOR); }

    @Override public void loads(PartStep step) {
        double w = step.rotorSpeed(0);
        double absW = Math.abs(w);
        double used = wearing == null ? 0.0 : step.used(0);
        double health = Math.max(0.0, 1.0 - Math.min(used, 1.0));
        double maxT = envelope.available(absW) * health;

        double genCmd = generatorOnly
                ? Math.clamp(step.input("generate", 1.0), 0.0, 1.0)
                : Math.clamp(step.input("generate", 0.0), 0.0, 1.0);

        double appliedTorque = 0.0;
        double appliedSlope = 0.0;
        double electricW = 0.0;   // + consumed from bus, - exported to bus

        if (generatorOnly || (genCmd > 0.05 && Math.abs(step.input("throttle", 0.0)) < 0.02 && step.input("regen", 0.0) < 0.02)) {
            if (absW > 0.5 && health > 0 && genCmd > 0) {
                double maxShaftInW = Math.min(envelope.maxPowerW() * health, maxT * absW) * genCmd;
                double maxElecOutW = machine.outputForInput(maxShaftInW) * driveEfficiency;
                if (maxElecOutW > 0) {
                    step.electricSupply(bus, maxElecOutW, nominalVoltageV, true);
                    double loadFrac = step.electricGenLoad(bus);
                    double elecOutW = maxElecOutW * loadFrac;
                    double shaftInW = maxShaftInW * loadFrac;
                    double dragT = shaftInW / Math.max(absW, 1.0);
                    double sign = Math.signum(w);
                    appliedTorque = -sign * dragT;
                    // Smooth linear viscous slope resists numerical oscillation at low speed.
                    appliedSlope = -dragT / Math.max(absW, 2.0);
                    electricW = -elecOutW;
                }
            }
        } else {
            double rawThrottle = Math.clamp(step.input("throttle", 0.0), -1.0, 1.0);
            if (step.input("reverse", 0.0) > 0.5 && rawThrottle > 0) { rawThrottle = -rawThrottle; }
            double regenCmd = Math.clamp(step.input("regen", 0.0), 0.0, 1.0);
            boolean brakingByThrottle = Math.abs(rawThrottle) > 1e-4 && absW > 0.25 && Math.signum(rawThrottle) != Math.signum(w);

            if ((regenCmd > 1e-4 && Math.abs(rawThrottle) < 0.02 && absW > 0.25) || brakingByThrottle) {
                double strength = brakingByThrottle ? Math.abs(rawThrottle) : regenCmd;
                // Smooth low-speed taper below 3 rad/s so regen never flips rotation sign.
                double lowSpeed = Math.min(1.0, absW / 3.0);
                double wantBrakeT = Math.min(envelope.maxTorqueNm(), envelope.maxPowerW() / Math.max(absW, 1.0)) * health * strength * lowSpeed;
                double shaftInW = wantBrakeT * absW;
                double offeredRegenW = machine.outputForInput(shaftInW) * driveEfficiency;
                if (offeredRegenW > 1.0) {
                    step.electricRegen(bus, offeredRegenW);
                    double share = step.electricRegenShare(bus);
                    double actualT = wantBrakeT * share;
                    appliedTorque = -Math.signum(w) * actualT;
                    appliedSlope = -actualT / Math.max(absW, 2.0);
                    electricW = -offeredRegenW * share;
                }
            } else if (Math.abs(rawThrottle) > 1e-4 && health > 0) {
                double rawT = envelope.torque(rawThrottle, w) * health;
                double delta = Math.max(1e-3, 1e-4 * absW);
                double rawSlope = (envelope.torque(rawThrottle, w + delta) - envelope.torque(rawThrottle, w - delta)) / (2.0 * delta) * health;
                double mechPowerW = Math.max(0.0, rawT * w);
                // Include locked-rotor copper/iron draw at stall so an empty battery cannot launch from 0 rpm!
                double stallFrac = Math.abs(rawT) / Math.max(1.0, envelope.maxTorqueNm());
                double stallLossW = machine.fixedLossW() * stallFrac + machine.copperLossW() * stallFrac * stallFrac;
                double demandW = Math.max(machine.inputForOutput(mechPowerW), stallLossW) / driveEfficiency;
                step.electricDemand(bus, demandW);
                double share = step.electricDemandShare(bus);
                appliedTorque = rawT * share;
                appliedSlope = rawSlope * share;
                electricW = demandW * share;
            }
        }

        if (appliedTorque != 0.0 || appliedSlope != 0.0) {
            step.rotorTorque(0, appliedTorque, appliedSlope, false);
        }
        if (wearing != null && Math.abs(appliedTorque) > 1e-3) {
            double worn = Wear.running(step.dt(), wearing.lifeS(), absW / wearing.ratedSpeedRadPerS(), wearing.speedExponent(),
                    Math.abs(appliedTorque) / wearing.ratedTorqueNm(), wearing.loadExponent());
            step.wear(0, worn);
        }
        double shaftW = appliedTorque * w;
        step.diagnostic("torqueNm", appliedTorque);
        step.diagnostic("speedRpm", w * 60.0 / (2.0 * Math.PI));
        step.diagnostic("shaftPowerW", shaftW);
        step.diagnostic("electricPowerW", electricW);
        step.diagnostic("busVoltageV", step.electricVoltage(bus));
        step.diagnostic("loadFrac", envelope.maxTorqueNm() > 0 ? Math.min(1.0, Math.abs(appliedTorque) / envelope.maxTorqueNm()) : 0.0);
        if (wearing != null) { step.diagnostic("motorUsed", used); }
    }
}
