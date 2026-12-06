package dev.mcmod.aerocore.api.avionics;

import dev.mcmod.aerocore.api.AirData;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.vehicle.Fields;
import dev.mcmod.aerocore.api.vehicle.Json;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Objects;

/**
 * Ordered 3D aviation flight plan with active leg sequencing, cross-track error (XTE), wind-correction angle (WCA),
 * ETA computation and lossless JSON persistence (0.44, M5).
 */
public final class FlightPlan {
    public record Waypoint(String name, double x, double z, double altitudeM, double speedMps) {
        public Waypoint {
            Objects.requireNonNull(name, "name");
            if (!Double.isFinite(x) || !Double.isFinite(z) || !Double.isFinite(altitudeM) || !(speedMps >= 0)) {
                throw new IllegalArgumentException("Waypoint coordinates/altitude must be finite and speed nonnegative");
            }
        }
        public Vec3d position() { return new Vec3d(x, altitudeM, z); }
        public Map<String, Object> toJson() {
            return Fields.object("name", name, "x", x, "z", z, "altitudeM", altitudeM, "speedMps", speedMps);
        }
        public static Waypoint fromJson(Fields f) {
            return new Waypoint(f.string("name", "WPT"), f.number("x"), f.number("z"),
                    f.number("altitudeM", 120.0), f.number("speedMps", 0.0));
        }
    }

    /** Computed guidance geometry along the currently active leg. */
    public record Guidance(Waypoint active, double distanceToGoM, double desiredTrackDeg, double bearingToDeg,
                           double crossTrackErrorM, double etaSeconds, boolean completed) {}

    private final List<Waypoint> waypoints;
    private int activeIndex;
    private boolean completed;

    public FlightPlan(List<Waypoint> waypoints) {
        this.waypoints = new ArrayList<>(Objects.requireNonNull(waypoints, "waypoints"));
        this.activeIndex = 0;
        this.completed = this.waypoints.isEmpty();
    }

    public List<Waypoint> waypoints() { return List.copyOf(waypoints); }
    public int activeIndex() { return activeIndex; }
    public boolean isEmpty() { return waypoints.isEmpty(); }
    public boolean isCompleted() { return completed; }

    public Waypoint active() {
        return waypoints.isEmpty() ? null : waypoints.get(Math.clamp(activeIndex, 0, waypoints.size() - 1));
    }

    public void add(Waypoint w) {
        waypoints.add(Objects.requireNonNull(w));
        completed = false;
    }

    public void clear() {
        waypoints.clear();
        activeIndex = 0;
        completed = true;
    }

    /** Updates leg sequencing when within {@code captureRadiusM} horizontally and returns leg guidance. */
    public Guidance update(Vec3d pos, double groundSpeedMps, double captureRadiusM) {
        if (waypoints.isEmpty()) {
            completed = true;
            return new Guidance(null, 0, 0, 0, 0, Double.NaN, true);
        }
        double cap = Math.max(5.0, captureRadiusM);
        Waypoint to = waypoints.get(activeIndex);
        double dist = Math.hypot(to.x() - pos.x(), to.z() - pos.z());
        if (!completed && dist <= cap) {
            if (activeIndex + 1 < waypoints.size()) {
                activeIndex++;
                to = waypoints.get(activeIndex);
                dist = Math.hypot(to.x() - pos.x(), to.z() - pos.z());
            } else {
                completed = true;
            }
        }
        double bearingTo = RadioNav.wrapCompassDeg(AirData.compassDeg(to.x() - pos.x(), to.z() - pos.z()));
        double desiredTrack = bearingTo;
        double xte = 0.0;
        if (activeIndex > 0) {
            Waypoint from = waypoints.get(activeIndex - 1);
            double lx = to.x() - from.x(), lz = to.z() - from.z();
            double len = Math.hypot(lx, lz);
            if (len > 1e-3) {
                desiredTrack = RadioNav.wrapCompassDeg(AirData.compassDeg(lx, lz));
                double ux = lx / len, uz = lz / len;
                // Right-hand cross-track error (+ = right of track, so fly left)
                double rx = -uz, rz = ux;
                xte = (pos.x() - from.x()) * rx + (pos.z() - from.z()) * rz;
            }
        }
        double eta = groundSpeedMps > 0.5 ? dist / groundSpeedMps : Double.NaN;
        return new Guidance(to, dist, desiredTrack, bearingTo, xte, eta, completed);
    }

    /** Wind-correction angle (degrees to add to desired track to hold course in wind {@code windWorld}). */
    public static double windCorrectionDeg(double desiredTrackDeg, double trueAirspeedMps, Vec3d windWorld) {
        if (trueAirspeedMps <= 1.0) { return 0.0; }
        double tr = Math.toRadians(desiredTrackDeg);
        // Compass 0° = -Z (north), 90° = +X (east)
        double fx = Math.sin(tr), fz = -Math.cos(tr);
        double rx = -fz, rz = fx;
        double crosswind = windWorld.x() * rx + windWorld.z() * rz; // wind pushing aircraft toward +right
        double ratio = Math.clamp(-crosswind / trueAirspeedMps, -0.75, 0.75);
        return Math.toDegrees(Math.asin(ratio));
    }

    public String write() {
        List<Object> list = new ArrayList<>();
        for (Waypoint w : waypoints) { list.add(w.toJson()); }
        return Json.write(Fields.object("active", activeIndex, "completed", completed, "waypoints", list));
    }

    public static FlightPlan parse(String json) {
        Fields f = Fields.of(Json.parse(json), "flight_plan");
        List<Waypoint> pts = new ArrayList<>();
        for (Object o : f.list("waypoints", List.of())) {
            pts.add(Waypoint.fromJson(Fields.of(o, "waypoint")));
        }
        FlightPlan fp = new FlightPlan(pts);
        if (!pts.isEmpty()) {
            fp.activeIndex = Math.clamp((int) Math.round(f.number("active", 0)), 0, pts.size() - 1);
            fp.completed = f.bool("completed", false);
        }
        return fp;
    }
}
