package dev.mcmod.aerocore.api.vehicle.part;

import dev.mcmod.aerocore.api.AirData;
import dev.mcmod.aerocore.api.CollisionSphere;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.vehicle.DesignIssue;
import dev.mcmod.aerocore.api.vehicle.MassProperties;
import dev.mcmod.aerocore.api.vehicle.Part;
import dev.mcmod.aerocore.api.vehicle.PartDesign;
import dev.mcmod.aerocore.api.vehicle.PartStep;

import java.util.List;
import java.util.Objects;

/**
 * Lightweight mountable aircraft avionics computer / radar-altimeter / ILS-VOR receiver part (0.44, M5).
 * Publishes true airspeed, indicated airspeed, radar AGL (via downward ground ray up to {@code radarAltRangeM}),
 * vertical speed, pitch/roll/heading and optional DC bus electrical load draw (when {@code busPowerW > 0}).
 */
public final class AvionicsPart implements Part {
    private final PartDesign design;
    private final double radarAltRangeM;
    private final double busPowerW;
    private final String bus;
    private final boolean hasIls;
    private final boolean hasAutopilot;
    private final boolean hasHoverAfcs;
    private final MassProperties mass;
    private final List<CollisionSphere> collision;
    private final List<DesignIssue> issues;

    public AvionicsPart(PartDesign design, double radarAltRangeM, double busPowerW, String bus,
                        boolean hasIls, boolean hasAutopilot, boolean hasHoverAfcs,
                        MassProperties mass, List<CollisionSphere> collision, List<DesignIssue> issues) {
        this.design = Objects.requireNonNull(design, "design");
        this.radarAltRangeM = Math.max(0.0, radarAltRangeM);
        this.busPowerW = Math.max(0.0, busPowerW);
        this.bus = bus == null ? "" : bus;
        this.hasIls = hasIls;
        this.hasAutopilot = hasAutopilot;
        this.hasHoverAfcs = hasHoverAfcs;
        this.mass = Objects.requireNonNull(mass, "mass");
        this.collision = List.copyOf(collision);
        this.issues = List.copyOf(issues);
    }

    public double radarAltRangeM() { return radarAltRangeM; }
    public boolean hasIls() { return hasIls; }
    public boolean hasAutopilot() { return hasAutopilot; }
    public boolean hasHoverAfcs() { return hasHoverAfcs; }

    @Override public PartDesign design() { return design; }
    @Override public MassProperties mass() { return mass; }
    @Override public List<CollisionSphere> collision() { return collision; }
    @Override public List<DesignIssue> issues() { return issues; }

    @Override public void loads(PartStep step) {
        if (busPowerW > 0 && !bus.isEmpty()) {
            step.electricDemand(bus, busPowerW);
        }
        Vec3d posW = step.point(Vec3d.ZERO);
        Vec3d velW = step.velocity(Vec3d.ZERO);
        Vec3d fwdW = step.axis(Vec3d.X);
        Vec3d rightW = step.axis(Vec3d.Z);
        var air = step.environment().point(posW).air();
        Vec3d relAir = velW.subtract(air.velocity());
        double tas = relAir.length();
        double ias = tas * Math.sqrt(Math.max(0.0, air.densityKgPerM3()) / 1.225);
        double agl = Double.NaN;
        if (radarAltRangeM > 0) {
            var hit = step.environment().ground().cast(posW, Vec3d.Y.scale(-1), radarAltRangeM);
            if (hit != null) { agl = hit.distanceM(); }
        }
        double hdg = AirData.compassDeg(fwdW.x(), fwdW.z());
        double pitchDeg = Math.toDegrees(Math.asin(Math.clamp(fwdW.y(), -1.0, 1.0)));
        double rollDeg = Math.toDegrees(Math.asin(Math.clamp(-rightW.y(), -1.0, 1.0)));

        step.diagnostic("iasMps", ias);
        step.diagnostic("tasMps", tas);
        step.diagnostic("vsMps", velW.y());
        step.diagnostic("headingDeg", hdg);
        step.diagnostic("pitchDeg", pitchDeg);
        step.diagnostic("rollDeg", rollDeg);
        step.diagnostic("radarAglM", Double.isFinite(agl) ? agl : -1.0);
        step.diagnostic("busPowerW", busPowerW);
    }
}
