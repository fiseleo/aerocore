package dev.mcmod.aerocore.api.vehicle.part;

import dev.mcmod.aerocore.api.AppliedForce;
import dev.mcmod.aerocore.api.CollisionSphere;
import dev.mcmod.aerocore.api.FluidState;
import dev.mcmod.aerocore.api.HullDynamics;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.damage.PressureHull;
import dev.mcmod.aerocore.api.vehicle.DesignIssue;
import dev.mcmod.aerocore.api.vehicle.MassProperties;
import dev.mcmod.aerocore.api.vehicle.Part;
import dev.mcmod.aerocore.api.vehicle.PartDesign;
import dev.mcmod.aerocore.api.vehicle.PartStep;

import java.util.List;
import java.util.Objects;

/**
 * Variable submarine / marine ballast &amp; trim tank part (0.44, M4).
 * <ul>
 * <li>Flooding (kingston/vent valve): admits ambient water up to {@code capacityM3} when submerged (or draws via pump
 *     in surface trim tanks), gated by hydrostatic head.</li>
 * <li>Blowing (HP compressed-air manifold): expels ballast water using an onboard high-pressure air reserve with
 *     <b>Boyle's law</b> depth air consumption ({@code P_abs / P_atm}). Near the surface ({@code depth < 1.0 m}) an
 *     air compressor automatically recharges the HP bank.</li>
 * <li>Applies the real variable water weight {@code m_water * g} at the tank's offset so main tanks control depth /
 *     neutral buoyancy while bow &amp; stern trim tanks generate authentic pitching moments.</li>
 * </ul>
 */
public final class BallastTankPart implements Part {
    private final PartDesign design;
    private final double capacityM3;
    private final double maxFloodM3PerS;
    private final double maxBlowM3PerS;
    private final double airBankStdM3;
    private final double airRechargeStdM3PerS;
    private final double initialFill;
    private final MassProperties dryMass;
    private final List<CollisionSphere> collision;
    private final List<DesignIssue> issues;

    public BallastTankPart(PartDesign design, double capacityM3, double maxFloodM3PerS, double maxBlowM3PerS,
                           double airBankStdM3, double airRechargeStdM3PerS, double initialFill,
                           MassProperties dryMass, List<CollisionSphere> collision, List<DesignIssue> issues) {
        this.design = Objects.requireNonNull(design, "design");
        if (!(capacityM3 > 0) || !(maxFloodM3PerS > 0) || !(maxBlowM3PerS > 0) || !(airBankStdM3 > 0)) {
            throw new IllegalArgumentException("Ballast tank capacity, flood/blow rates and air bank must be positive");
        }
        this.capacityM3 = capacityM3;
        this.maxFloodM3PerS = maxFloodM3PerS;
        this.maxBlowM3PerS = maxBlowM3PerS;
        this.airBankStdM3 = airBankStdM3;
        this.airRechargeStdM3PerS = Math.max(0.0, airRechargeStdM3PerS);
        this.initialFill = Math.clamp(initialFill, 0.0, 1.0);
        this.dryMass = Objects.requireNonNull(dryMass, "dryMass");
        this.collision = List.copyOf(collision);
        this.issues = List.copyOf(issues);
    }

    public double capacityM3() { return capacityM3; }
    public double initialFill() { return initialFill; }
    public double airBankStdM3() { return airBankStdM3; }

    @Override public PartDesign design() { return design; }
    @Override public MassProperties mass() { return dryMass; }
    @Override public List<CollisionSphere> collision() { return collision; }
    @Override public List<DesignIssue> issues() { return issues; }

    /**
     * internal[0] = fill - initialFill (so fresh 0 starts at {@code initialFill});
     * internal[1] = 1 - airFraction (so fresh 0 starts at 100 % charged HP air bank).
     */
    @Override public int internalStates() { return 2; }

    @Override public List<String> inputs() {
        return List.of("target_fill", "flood", "blow");
    }

    @Override public void loads(PartStep step) {
        double dt = step.dt();
        double fill = Math.clamp(initialFill + step.internal(0), 0.0, 1.0);
        double airFrac = Math.clamp(1.0 - step.internal(1), 0.0, 1.0);

        Vec3d posW = step.point(Vec3d.ZERO);
        HullDynamics.Water w = step.environment().point(posW);
        boolean hasWater = w.hasWater();
        double depthM = hasWater ? Math.max(0.0, w.surfaceY() - posW.y()) : 0.0;
        boolean wet = hasWater && posW.y() <= w.surfaceY() + 0.6;
        double rho = hasWater ? w.water().densityKgPerM3() : FluidState.FRESH_WATER_20C.densityKgPerM3();
        double pAbsAtm = PressureHull.absolutePressurePa(depthM, rho) / PressureHull.P_ATM_PA;

        // Recharge HP air bank near/at surface (snorkel depth <= 1.2 m)
        if (depthM <= 1.2 && airFrac < 1.0 && airRechargeStdM3PerS > 0) {
            airFrac = Math.min(1.0, airFrac + (airRechargeStdM3PerS * dt) / airBankStdM3);
        }

        double target = step.input("target_fill", Double.NaN);
        boolean emergBlow = step.input("blow", 0.0) > 0.5;
        double cmdFlood = Math.clamp(step.input("flood", 0.0), 0.0, 1.0);

        double dVolM3 = 0.0;
        if (emergBlow) {
            dVolM3 = -maxBlowM3PerS * 1.6 * dt;
        } else if (cmdFlood > 0.01) {
            if (wet) { dVolM3 = maxFloodM3PerS * cmdFlood * dt; }
        } else if (Double.isFinite(target)) {
            double clamped = Math.clamp(target, 0.0, 1.0);
            double errVol = (clamped - fill) * capacityM3;
            if (errVol > 1e-6 && wet) {
                double headFactor = Math.min(2.2, 0.75 + 0.25 * Math.sqrt(Math.max(0.0, depthM)));
                dVolM3 = Math.min(errVol, maxFloodM3PerS * headFactor * dt);
            } else if (errVol < -1e-6) {
                dVolM3 = -Math.min(-errVol, maxBlowM3PerS * dt);
            }
        }

        // Expelling water consumes compressed HP air scaled by Boyle's law (P_abs / P_atm)
        if (dVolM3 < 0) {
            double wantExpel = Math.min(-dVolM3, fill * capacityM3);
            double stdAirNeeded = wantExpel * pAbsAtm;
            double stdAirAvail = airFrac * airBankStdM3;
            double actualExpel = stdAirNeeded > 1e-9 ? wantExpel * Math.min(1.0, stdAirAvail / stdAirNeeded) : wantExpel;
            airFrac = Math.max(0.0, airFrac - (actualExpel * pAbsAtm) / airBankStdM3);
            fill = Math.max(0.0, fill - actualExpel / capacityM3);
        } else if (dVolM3 > 0) {
            fill = Math.min(1.0, fill + dVolM3 / capacityM3);
        }

        step.setInternal(0, fill - initialFill);
        step.setInternal(1, 1.0 - airFrac);

        double waterKg = fill * capacityM3 * rho;
        if (waterKg > 1e-6) {
            step.force(new AppliedForce(AppliedForce.Kind.WEIGHT, step.offset(Vec3d.ZERO), step.gravity().scale(waterKg)));
        }

        step.diagnostic("fill", fill);
        step.diagnostic("waterKg", waterKg);
        step.diagnostic("airFraction", airFrac);
        step.diagnostic("depthM", depthM);
        step.diagnostic("pressureBar", pAbsAtm * 1.01325);
    }
}
