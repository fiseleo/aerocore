package dev.mcmod.aerocore.api.vehicle.part;

import dev.mcmod.aerocore.api.CollisionSphere;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.earthmoving.Forestry;
import dev.mcmod.aerocore.api.earthmoving.Tillage;
import dev.mcmod.aerocore.api.vehicle.DesignIssue;
import dev.mcmod.aerocore.api.vehicle.MassProperties;
import dev.mcmod.aerocore.api.vehicle.Part;
import dev.mcmod.aerocore.api.vehicle.PartDesign;
import dev.mcmod.aerocore.api.vehicle.PartStep;

import java.util.List;
import java.util.Objects;

/**
 * Runtime physics part for agricultural and forestry working implements (0.44, M3):
 * <ul>
 * <li>Soil-engaging implements apply ASABE D497.7 draft and vertical suction ({@link Tillage}) when lowered into contact
 *     with terrain via the ground ray at the tool's working edge.</li>
 * <li>Rotary PTO implements (combine header, baler, wood chipper, stump grinder, feller-buncher disc, harvester saw)
 *     expose rotor port {@code "pto"} and apply physically accurate cutting/threshing/chipping resistive torque when active.</li>
 * <li>Optional bulk {@link Part.Hold} carries harvested grain, seed, fertilizer, bales or woodchips with real weight.</li>
 * </ul>
 */
public final class AgriToolPart implements Part {
    public enum Mode {
        TILLAGE,
        SPRAYER,
        HARVESTER_HEADER,
        BALER,
        FELLER_SAW,
        HARVESTER_HEAD,
        LOG_GRAPPLE,
        WOOD_CHIPPER,
        STUMP_GRINDER
    }

    private final PartDesign design;
    private final Mode mode;
    private final Tillage.Implement tillageKind;
    private final double widthM;
    private final double maxDepthM;
    private final double holdVolumeM3;
    private final double ptoInertiaKgM2;
    private final MassProperties mass;
    private final List<CollisionSphere> collision;
    private final List<DesignIssue> issues;

    public AgriToolPart(PartDesign design, Mode mode, Tillage.Implement tillageKind, double widthM, double maxDepthM,
                        double holdVolumeM3, double ptoInertiaKgM2, MassProperties mass,
                        List<CollisionSphere> collision, List<DesignIssue> issues) {
        this.design = Objects.requireNonNull(design, "design");
        this.mode = Objects.requireNonNull(mode, "mode");
        this.tillageKind = tillageKind;
        if (!(widthM > 0) || !(maxDepthM >= 0) || !(holdVolumeM3 >= 0)) {
            throw new IllegalArgumentException("AgriToolPart width must be positive and depth/hold nonnegative");
        }
        this.widthM = widthM;
        this.maxDepthM = maxDepthM;
        this.holdVolumeM3 = holdVolumeM3;
        this.ptoInertiaKgM2 = ptoInertiaKgM2;
        this.mass = Objects.requireNonNull(mass, "mass");
        this.collision = List.copyOf(collision);
        this.issues = List.copyOf(issues);
    }

    public Mode mode() { return mode; }
    public double widthM() { return widthM; }
    public double maxDepthM() { return maxDepthM; }
    public boolean hasPtoRotor() { return ptoInertiaKgM2 > 0; }

    @Override public PartDesign design() { return design; }
    @Override public MassProperties mass() { return mass; }
    @Override public List<CollisionSphere> collision() { return collision; }
    @Override public List<DesignIssue> issues() { return issues; }

    @Override public List<Hold> holds() {
        return holdVolumeM3 > 0 ? List.of(new Hold("hopper", holdVolumeM3, new Vec3d(0, 0.35, 0))) : List.of();
    }

    @Override public List<Rotor> rotors() {
        return ptoInertiaKgM2 > 0 ? List.of(new Rotor("pto", Vec3d.X, ptoInertiaKgM2, false)) : List.of();
    }

    @Override public List<String> inputs() {
        return List.of("lower", "active", "cut_load");
    }

    @Override public void loads(PartStep step) {
        double lowered = Math.clamp(step.input("lower", 0.0), 0.0, 1.0);
        boolean active = step.input("active", 0.0) > 0.5 || lowered > 0.5;
        double draftN = 0.0, vertDownN = 0.0, ptoPowerW = 0.0, ptoTorqueNm = 0.0;

        Vec3d originW = step.point(Vec3d.ZERO);
        Vec3d velW = step.velocity(Vec3d.ZERO);
        Vec3d fwdW = step.axis(Vec3d.X);
        double groundSpeed = velW.x() * fwdW.x() + velW.z() * fwdW.z();

        if (mode == Mode.TILLAGE && tillageKind != null && lowered > 0.05) {
            double depth = lowered * maxDepthM;
            // Verify ground is within reach below the tool so a lifted or airborne implement draws zero draft.
            var hit = step.environment().ground().cast(originW.add(new Vec3d(0, 0.45, 0)), Vec3d.Y.scale(-1), 1.35);
            if (hit != null && Math.abs(groundSpeed) > 0.02) {
                Tillage.SoilTexture tex = hit.surface().soil() == null ? Tillage.SoilTexture.MEDIUM
                        : hit.surface().soil().cohesionKpa() >= 20 ? Tillage.SoilTexture.FINE
                        : hit.surface().soil().cohesionKpa() <= 5 ? Tillage.SoilTexture.COARSE
                        : Tillage.SoilTexture.MEDIUM;
                Tillage.Result r = Tillage.draft(tillageKind, tex, widthM, depth, Math.abs(groundSpeed));
                draftN = r.draftN();
                vertDownN = r.verticalDownN();
                double dir = -Math.signum(groundSpeed);
                Vec3d hDir = new Vec3d(fwdW.x(), 0, fwdW.z());
                double hl = hDir.length();
                if (hl > 1e-6) {
                    Vec3d force = hDir.scale(dir * draftN / hl).add(new Vec3d(0, -vertDownN, 0));
                    step.force(new dev.mcmod.aerocore.api.AppliedForce(
                            dev.mcmod.aerocore.api.AppliedForce.Kind.DRAG,
                            step.offset(new Vec3d(0, -0.5 * depth, 0)), force));
                }
            }
        }

        if (hasPtoRotor()) {
            double w = step.rotorSpeed(0);
            double absW = Math.abs(w);
            double cutLoad = Math.clamp(step.input("cut_load", active ? 0.5 : 0.0), 0.0, 1.0);
            if (absW > 0.5 && (active || cutLoad > 0.01)) {
                // Feed rate scales down cleanly below ISO 500 540 rpm (56.55 rad/s) so rotary tools spin up
                // naturally without unphysical 1/w torque singularities near standstill.
                double speedRatio = Math.clamp(absW / 56.55, 0.0, 1.0);
                double effLoad = cutLoad * speedRatio * speedRatio;
                ptoPowerW = switch (mode) {
                    case HARVESTER_HEADER -> Tillage.combinePowerW(widthM, Math.abs(groundSpeed) * speedRatio, 0.85 * effLoad) * speedRatio;
                    case BALER -> Tillage.balerPowerW(2.2 * Math.max(0.2, Math.abs(groundSpeed)) * effLoad, 190.0) * speedRatio;
                    case WOOD_CHIPPER -> Forestry.chipper(Forestry.Wood.HARDWOOD, 1.8 * effLoad, absW).powerW();
                    case STUMP_GRINDER -> Forestry.stumpGrinder(Forestry.Wood.HARDWOOD, 0.08, 0.12, 0.18 * effLoad, absW).powerW();
                    case FELLER_SAW -> Forestry.fellingDisc(Forestry.Wood.HARDWOOD, 0.35 * widthM, 0.018, 0.45, absW, 0.25 * effLoad).powerW();
                    case HARVESTER_HEAD -> Forestry.chainsaw(Forestry.Wood.SOFTWOOD, 0.010, 0.40, Math.max(5.0, absW * 0.06), 0.22 * effLoad, 0.06).powerW();
                    case SPRAYER -> Tillage.sprayerPowerW(widthM, Math.abs(groundSpeed), 220.0 * speedRatio, 3.0e5 * speedRatio, 0.72);
                    default -> 0.0;
                };
                if (ptoPowerW > 1.0) {
                    ptoTorqueNm = ptoPowerW / absW;
                    step.rotorTorque(0, -Math.signum(w) * ptoTorqueNm, -ptoTorqueNm / Math.max(absW, 5.0), false);
                }
            }
        }

        step.diagnostic("lowered", lowered);
        step.diagnostic("active", active ? 1.0 : 0.0);
        step.diagnostic("draftN", draftN);
        step.diagnostic("verticalDownN", vertDownN);
        step.diagnostic("ptoPowerW", ptoPowerW);
        step.diagnostic("ptoTorqueNm", ptoTorqueNm);
    }
}
