package dev.mcmod.aerocore.api.vehicle.part;

import dev.mcmod.aerocore.api.AppliedForce;
import dev.mcmod.aerocore.api.CollisionSphere;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.rail.AirBrake;
import dev.mcmod.aerocore.api.rail.TrackCurve;
import dev.mcmod.aerocore.api.rail.TrainResistance;
import dev.mcmod.aerocore.api.rail.WheelRail;
import dev.mcmod.aerocore.api.vehicle.DesignIssue;
import dev.mcmod.aerocore.api.vehicle.MassProperties;
import dev.mcmod.aerocore.api.vehicle.Part;
import dev.mcmod.aerocore.api.vehicle.PartDesign;
import dev.mcmod.aerocore.api.vehicle.PartStep;

import java.util.List;
import java.util.Objects;

/**
 * Multi-axle railway bogie / truck part (0.44, M6) combining primary/secondary vertical spring-damper suspension,
 * optional traction rotor port {@code "input"} with Polach–Kalker wheel–rail creep traction, Westinghouse automatic
 * air-brake cylinder response ({@link AirBrake}), lateral flange guidance on curved track (via {@code rail_offset_m}
 * / {@code rail_cant_rad} channels injected by the game's track spline or offline test), Davis running resistance,
 * and Nadal {@code L/V} derailment diagnostics.
 */
public final class BogiePart implements Part {
    private final PartDesign design;
    private final TrackCurve.Gauge gauge;
    private final int axles;
    private final double wheelRadiusM;
    private final double wheelbaseM;
    private final boolean motorized;
    private final double springRateNPerM;
    private final double dampingNsPerM;
    private final double maxBrakeForceN;
    private final double rotorInertiaKgM2;
    private final TrainResistance.StockType stockType;
    private final MassProperties mass;
    private final List<CollisionSphere> collision;
    private final List<DesignIssue> issues;

    public BogiePart(PartDesign design, TrackCurve.Gauge gauge, int axles, double wheelRadiusM, double wheelbaseM,
                     boolean motorized, double springRateNPerM, double dampingNsPerM, double maxBrakeForceN,
                     double rotorInertiaKgM2, TrainResistance.StockType stockType,
                     MassProperties mass, List<CollisionSphere> collision, List<DesignIssue> issues) {
        this.design = Objects.requireNonNull(design, "design");
        this.gauge = Objects.requireNonNull(gauge, "gauge");
        if (axles < 1 || axles > 4 || !(wheelRadiusM > 0) || !(wheelbaseM > 0) || !(springRateNPerM > 0)) {
            throw new IllegalArgumentException("Bogie axles (1..4), wheelRadius, wheelbase and springRate must be valid");
        }
        this.axles = axles;
        this.wheelRadiusM = wheelRadiusM;
        this.wheelbaseM = wheelbaseM;
        this.motorized = motorized;
        this.springRateNPerM = springRateNPerM;
        this.dampingNsPerM = Math.max(0.0, dampingNsPerM);
        this.maxBrakeForceN = Math.max(0.0, maxBrakeForceN);
        this.rotorInertiaKgM2 = Math.max(0.5, rotorInertiaKgM2);
        this.stockType = stockType == null ? TrainResistance.StockType.FREIGHT_CAR : stockType;
        this.mass = Objects.requireNonNull(mass, "mass");
        this.collision = List.copyOf(collision);
        this.issues = List.copyOf(issues);
    }

    public TrackCurve.Gauge gauge() { return gauge; }
    public int axles() { return axles; }
    public double wheelRadiusM() { return wheelRadiusM; }
    public double wheelbaseM() { return wheelbaseM; }
    public boolean motorized() { return motorized; }

    @Override public PartDesign design() { return design; }
    @Override public MassProperties mass() { return mass; }
    @Override public List<CollisionSphere> collision() { return collision; }
    @Override public List<DesignIssue> issues() { return issues; }

    /** internal[0] = local Westinghouse brake pipe lag (offset from 5.0 bar so fresh 0 starts released at 5.0 bar). */
    @Override public int internalStates() { return 1; }

    @Override public List<Rotor> rotors() {
        return List.of(new Rotor("input", Vec3d.Z, rotorInertiaKgM2, false));
    }

    @Override public List<String> inputs() {
        return List.of("brake", "handbrake", "sand", AirBrake.PIPE_CHANNEL,
                "rail_offset_m", "rail_curve_radius_m", "rail_cant_rad", "rail_wet");
    }

    @Override public void loads(PartStep step) {
        double dt = step.dt();
        Vec3d originW = step.point(Vec3d.ZERO);
        Vec3d fwdW = step.axis(Vec3d.X);
        Vec3d rightW = step.axis(Vec3d.Z);
        Vec3d upW = step.axis(Vec3d.Y);
        Vec3d velW = step.velocity(Vec3d.ZERO);

        // Multi-wheel vertical ground / railhead suspension rays (2 rails x N axles) for realistic roll & pitch stability
        double travel = Math.min(0.28, 0.45 * wheelRadiusM);
        double rayLen = wheelRadiusM + travel + 0.15;
        double halfG = 0.5 * gauge.gaugeM;
        int wheelCount = 2 * axles;
        double kWheel = springRateNPerM / wheelCount;
        double cWheel = dampingNsPerM / wheelCount;
        double normalN = 0.0;
        for (int i = 0; i < axles; i++) {
            double ax = axles == 1 ? 0.0 : -0.5 * wheelbaseM + wheelbaseM * i / (axles - 1);
            for (double side : new double[]{-1.0, 1.0}) {
                Vec3d wheelLocal = new Vec3d(ax, 0.0, side * halfG);
                Vec3d wheelW = step.point(wheelLocal);
                var hit = step.environment().ground().cast(wheelW.add(upW.scale(0.15)), upW.scale(-1), rayLen);
                if (hit != null) {
                    double comp = rayLen - hit.distanceM();
                    if (comp > 0) {
                        double vUp = step.velocity(wheelLocal).dot(upW);
                        double fn = Math.max(0.0, comp * kWheel - vUp * cWheel);
                        if (fn > 0) {
                            normalN += fn;
                            step.force(new AppliedForce(AppliedForce.Kind.CONTACT,
                                    step.offset(new Vec3d(ax, -wheelRadiusM, side * halfG)), upW.scale(fn)));
                        }
                    }
                }
            }
        }

        // Westinghouse automatic air brake (pipe drops below 5.0 bar -> auxiliary reservoir fills brake cylinder)
        double localPipe = Math.clamp(AirBrake.RELEASE_BAR + step.internal(0), 0.0, AirBrake.RELEASE_BAR);
        double cmdBrake = Math.clamp(step.input("brake", 0.0), 0.0, 1.0);
        double handbrake = Math.clamp(step.input("handbrake", 0.0), 0.0, 1.0);
        double pipeCmd = step.input(AirBrake.PIPE_CHANNEL, AirBrake.targetPipeBar(cmdBrake, false));
        double tau = pipeCmd < localPipe ? 0.45 : 0.95;
        localPipe += (Math.clamp(pipeCmd, 0.0, AirBrake.RELEASE_BAR) - localPipe) * Math.min(1.0, dt / tau);
        step.setInternal(0, localPipe - AirBrake.RELEASE_BAR);

        double cylBar = AirBrake.cylinderBar(localPipe, AirBrake.RELEASE_BAR);
        double brakeFrac = Math.max(AirBrake.brakeFraction(cylBar), handbrake);

        double vLong = velW.dot(fwdW);
        double vLat = velW.dot(rightW);
        double omega = step.rotorSpeed(0);
        double wheelSpeed = omega * wheelRadiusM;

        boolean wet = step.input("rail_wet", 0.0) > 0.5;
        boolean sand = step.input("sand", 0.0) > 0.5;
        double mu = sand ? WheelRail.SANDED_ADHESION : (wet ? WheelRail.WET_ADHESION : WheelRail.DRY_ADHESION);
        double latOff = step.input("rail_offset_m", 0.0);
        double curveR = step.input("rail_curve_radius_m", 0.0);

        double fx = 0.0, fy = 0.0, lv = 0.0;
        double nadal = WheelRail.nadalLimit(WheelRail.DEFAULT_FLANGE_ANGLE_DEG, mu);
        boolean derail = false;

        if (normalN > 1.0) {
            WheelRail.ContactForces cf = WheelRail.forces(normalN, wheelSpeed, vLong, vLat, latOff, mu,
                    WheelRail.DEFAULT_FLANGE_ANGLE_DEG, springRateNPerM * 1.8, dampingNsPerM * 1.4);
            fx = cf.longitudinalN();
            fy = cf.lateralN();
            lv = cf.lvRatio();
            derail = cf.derailRisk();

            // Davis running resistance + curve flange resistance apportioned to this bogie's carried mass
            double carriedKg = normalN / 9.80665;
            double dragMag = TrainResistance.davisN(stockType, carriedKg, vLong);
            if (curveR > 1.0) { dragMag += TrainResistance.curveN(carriedKg, curveR, gauge.gaugeM); }
            double dragN = Math.abs(vLong) > 0.02 ? -Math.signum(vLong) * dragMag : 0.0;

            // Cap low-speed lateral flange centering force below static rollover threshold so off-centre spawns seat gently
            double appliedFy = Math.abs(vLong) < 1.5
                    ? Math.clamp(fy, -0.25 * normalN, 0.25 * normalN)
                    : Math.clamp(fy, -0.85 * normalN, 0.85 * normalN);
            Vec3d netW = fwdW.scale(fx + dragN).add(rightW.scale(appliedFy));
            step.force(new AppliedForce(AppliedForce.Kind.CONTACT,
                    step.offset(new Vec3d(0, -wheelRadiusM, 0)), netW));

            // Wheel–rail reaction torque back onto the wheelset rotor + disc/tread air brake torque
            double creepReactionNm = -fx * wheelRadiusM;
            double creepSlope = -Math.min(25_000.0, mu * normalN * wheelRadiusM * wheelRadiusM / Math.max(0.5, Math.abs(vLong)));
            step.rotorTorque(0, creepReactionNm, creepSlope, true);
        }

        if (brakeFrac > 0.005 && maxBrakeForceN > 0) {
            double brakeNm = brakeFrac * maxBrakeForceN * wheelRadiusM;
            if (Math.abs(omega) > 0.02) {
                step.rotorTorque(0, -Math.signum(omega) * brakeNm, -brakeNm / Math.max(Math.abs(omega), 0.8), false);
            } else if (normalN > 1.0 && Math.abs(vLong) > 0.005) {
                // Static holding brake at standstill
                double holdN = -Math.signum(vLong) * Math.min(brakeFrac * maxBrakeForceN, Math.abs(vLong) * normalN * 0.8);
                step.force(new AppliedForce(AppliedForce.Kind.CONTACT, step.offset(new Vec3d(0, -wheelRadiusM, 0)), fwdW.scale(holdN)));
            }
        }

        step.diagnostic("normalN", normalN);
        step.diagnostic("tractiveN", fx);
        step.diagnostic("lateralN", fy);
        step.diagnostic("lvRatio", lv);
        step.diagnostic("nadalLimit", nadal);
        step.diagnostic("derailRisk", derail ? 1.0 : 0.0);
        step.diagnostic("brakePipeBar", localPipe);
        step.diagnostic("brakeCylinderBar", cylBar);
        step.diagnostic("speedKmh", Math.abs(vLong) * 3.6);
    }
}
