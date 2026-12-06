package dev.mcmod.aerocore.api.vehicle.part;

import dev.mcmod.aerocore.api.CollisionSphere;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.vehicle.Coupling;
import dev.mcmod.aerocore.api.vehicle.DesignIssue;
import dev.mcmod.aerocore.api.vehicle.MassProperties;
import dev.mcmod.aerocore.api.vehicle.Part;
import dev.mcmod.aerocore.api.vehicle.PartStep;

import java.util.List;
import java.util.Objects;

/**
 * ISO 500 Power Take-Off (PTO) shaft coupling part (0.44, M3): transfers mechanical rotational power across
 * separate coupled vehicles (e.g. tractor -&gt; baler, wood chipper, rotary tiller, combine header, mower) via
 * {@link Coupling}'s speed/torque channels without breaking single-vehicle shaft-train determinism.
 * <ul>
 * <li>{@link Role#OUTPUT}: installed on the tractor/prime mover (gearbox/engine shaft connects to port {@code "input"}).
 *     When {@code pto_engage > 0.5}, reduces engine speed to 540 or 1000 rpm and resists the engine with the
 *     follower's demanded load torque ({@code pto_load_nm}) divided by {@code efficiency}, capped by the slip-clutch
 *     / shear-pin limit {@code maxTorqueNm}.</li>
 * <li>{@link Role#INPUT}: installed on the towed/mounted implement (port {@code "output"} drives cutter/chipper/baler).
 *     Tracks the leader's broadcast PTO speed ({@code pto_speed_rad}) through a stiff damped viscous coupling
 *     capped at {@code maxTorqueNm}, reporting its actual reaction torque in diagnostics {@code torqueNm} so the
 *     leader feels exact real mechanical load (conservation of power minus efficiency loss!).</li>
 * </ul>
 */
public final class PtoShaftPart implements Part {
    public enum Role { OUTPUT, INPUT }

    /** Standard ISO 500 PTO nominal speeds (rpm). */
    public static final double RPM_540 = 540.0;
    public static final double RPM_1000 = 1000.0;

    private final dev.mcmod.aerocore.api.vehicle.PartDesign design;
    private final Role role;
    private final double gearRatio;
    private final double maxTorqueNm;
    private final double efficiency;
    private final double rotorInertiaKgM2;
    private final Vec3d axis;
    private final MassProperties mass;
    private final List<CollisionSphere> collision;
    private final List<DesignIssue> issues;

    public PtoShaftPart(dev.mcmod.aerocore.api.vehicle.PartDesign design, Role role, double gearRatio,
                        double maxTorqueNm, double efficiency, double rotorInertiaKgM2, Vec3d axis,
                        MassProperties mass, List<CollisionSphere> collision, List<DesignIssue> issues) {
        this.design = Objects.requireNonNull(design, "design");
        this.role = Objects.requireNonNull(role, "role");
        if (!(gearRatio > 0) || !(maxTorqueNm > 0) || !(efficiency > 0 && efficiency <= 1.0) || !(rotorInertiaKgM2 > 0)) {
            throw new IllegalArgumentException("PTO ratio, maxTorque, efficiency (0..1] and inertia must be valid");
        }
        this.gearRatio = gearRatio;
        this.maxTorqueNm = maxTorqueNm;
        this.efficiency = efficiency;
        this.rotorInertiaKgM2 = rotorInertiaKgM2;
        this.axis = Objects.requireNonNull(axis, "axis").normalized();
        this.mass = Objects.requireNonNull(mass, "mass");
        this.collision = List.copyOf(collision);
        this.issues = List.copyOf(issues);
    }

    public Role role() { return role; }
    public double gearRatio() { return gearRatio; }
    public double maxTorqueNm() { return maxTorqueNm; }
    public double efficiency() { return efficiency; }

    @Override public dev.mcmod.aerocore.api.vehicle.PartDesign design() { return design; }
    @Override public MassProperties mass() { return mass; }
    @Override public List<CollisionSphere> collision() { return collision; }
    @Override public List<DesignIssue> issues() { return issues; }

    @Override public List<Rotor> rotors() {
        String port = role == Role.OUTPUT ? "input" : "output";
        return List.of(new Rotor(port, axis, rotorInertiaKgM2, role == Role.INPUT));
    }

    @Override public List<String> inputs() {
        return role == Role.OUTPUT
                ? List.of("engage", Coupling.PTO_LOAD_CHANNEL)
                : List.of("engage", Coupling.PTO_SPEED_CHANNEL);
    }

    @Override public void loads(PartStep step) {
        double w = step.rotorSpeed(0);
        boolean engaged = step.input("engage", 0.0) > 0.5;
        if (role == Role.OUTPUT) {
            double outSpeed = engaged ? w / gearRatio : 0.0;
            double loadOutNm = engaged ? Math.clamp(step.input(Coupling.PTO_LOAD_CHANNEL, 0.0), -maxTorqueNm, maxTorqueNm) : 0.0;
            double dragInNm = 0.0;
            if (engaged && Math.abs(loadOutNm) > 1e-6 && Math.abs(w) > 0.1) {
                dragInNm = (loadOutNm / gearRatio) / efficiency;
                double slope = -Math.abs(dragInNm) / Math.max(Math.abs(w), 2.0);
                step.rotorTorque(0, -Math.signum(w) * Math.abs(dragInNm), slope, false);
            }
            step.diagnostic("engaged", engaged ? 1.0 : 0.0);
            step.diagnostic("ptoSpeedRad", outSpeed);
            step.diagnostic("ptoRpm", outSpeed * 30.0 / Math.PI);
            step.diagnostic("torqueNm", loadOutNm);
            step.diagnostic("powerW", Math.abs(outSpeed * loadOutNm));
        } else {
            double targetRad = engaged ? step.input(Coupling.PTO_SPEED_CHANNEL, 0.0) * gearRatio : 0.0;
            double torqueNm = 0.0;
            if (engaged && Math.abs(targetRad) > 0.1) {
                // Stiff slip-clutch droop: reaches maxTorqueNm over 3 rad/s slip.
                double k = maxTorqueNm / 3.0;
                double raw = (targetRad - w) * k;
                torqueNm = Math.clamp(raw, -maxTorqueNm, maxTorqueNm);
                double slope = Math.abs(raw) < maxTorqueNm ? -k : 0.0;
                step.rotorTorque(0, torqueNm, slope, false);
            } else if (Math.abs(w) > 0.05) {
                // Disengaged implement overrun brake / bearing drag brings cutter gently to rest.
                double drag = -Math.min(Math.abs(w) * 4.0, 0.08 * maxTorqueNm) * Math.signum(w);
                step.rotorTorque(0, drag, -4.0, false);
            }
            double reflectedPtoNm = torqueNm * gearRatio;
            step.diagnostic("engaged", engaged ? 1.0 : 0.0);
            step.diagnostic("ptoSpeedRad", w / gearRatio);
            step.diagnostic("ptoRpm", w * 30.0 / Math.PI);
            step.diagnostic("torqueNm", reflectedPtoNm);
            step.diagnostic("powerW", Math.abs(w * torqueNm));
        }
    }
}
