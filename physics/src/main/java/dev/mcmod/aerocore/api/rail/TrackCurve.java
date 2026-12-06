package dev.mcmod.aerocore.api.rail;

import dev.mcmod.aerocore.api.Vec3d;

/**
 * Cubic Hermite 3D rail track curve with tangent, curvature, clothoid-style transition cant (superelevation),
 * grade, switch/turnout branching and standard international track gauges (0.44, M6).
 */
public final class TrackCurve {
    /** Standard railway track gauges (inner railhead-to-railhead distance, metres). */
    public enum Gauge {
        METRE_1000(1.000),
        CAPE_1067(1.067),
        STANDARD_1435(1.435),
        BROAD_1520(1.520);

        public final double gaugeM;
        Gauge(double gaugeM) { this.gaugeM = gaugeM; }
    }

    /** Evaluated point on a rail spline at parameter {@code u in [0, 1]}. */
    public record Sample(double u, Vec3d position, Vec3d tangent, Vec3d right, Vec3d up,
                         double curvaturePerM, double cantRad, double gradeRatio) {
        /** Curve radius in metres ({@code Double.POSITIVE_INFINITY} on tangent track). */
        public double radiusM() { return Math.abs(curvaturePerM) < 1e-7 ? Double.POSITIVE_INFINITY : 1.0 / Math.abs(curvaturePerM); }
    }

    private final Vec3d p0, p1, m0, m1;
    private final double maxCantRad;
    private final Gauge gauge;
    private final double approxLengthM;

    public TrackCurve(Vec3d p0, Vec3d m0, Vec3d p1, Vec3d m1, double maxCantRad, Gauge gauge) {
        this.p0 = p0; this.m0 = m0; this.p1 = p1; this.m1 = m1;
        this.maxCantRad = Math.clamp(maxCantRad, 0.0, Math.toRadians(12.0));
        this.gauge = gauge == null ? Gauge.STANDARD_1435 : gauge;
        double len = 0;
        Vec3d prev = p0;
        for (int i = 1; i <= 24; i++) {
            Vec3d cur = evalPos(i / 24.0);
            len += cur.subtract(prev).length();
            prev = cur;
        }
        this.approxLengthM = Math.max(1e-3, len);
    }

    public static TrackCurve straight(Vec3d start, Vec3d end, Gauge gauge) {
        Vec3d d = end.subtract(start);
        return new TrackCurve(start, d, end, d, 0.0, gauge);
    }

    public Gauge gauge() { return gauge; }
    public double lengthM() { return approxLengthM; }
    public double maxCantRad() { return maxCantRad; }
    public Vec3d start() { return p0; }
    public Vec3d end() { return p1; }

    public Vec3d evalPos(double u) {
        double t = Math.clamp(u, 0.0, 1.0);
        double t2 = t * t, t3 = t2 * t;
        double h00 = 2 * t3 - 3 * t2 + 1;
        double h10 = t3 - 2 * t2 + t;
        double h01 = -2 * t3 + 3 * t2;
        double h11 = t3 - t2;
        return p0.scale(h00).add(m0.scale(h10)).add(p1.scale(h01)).add(m1.scale(h11));
    }

    private Vec3d evalDeriv1(double t) {
        double t2 = t * t;
        double dh00 = 6 * t2 - 6 * t;
        double dh10 = 3 * t2 - 4 * t + 1;
        double dh01 = -6 * t2 + 6 * t;
        double dh11 = 3 * t2 - 2 * t;
        return p0.scale(dh00).add(m0.scale(dh10)).add(p1.scale(dh01)).add(m1.scale(dh11));
    }

    private Vec3d evalDeriv2(double t) {
        double d2h00 = 12 * t - 6;
        double d2h10 = 6 * t - 4;
        double d2h01 = -12 * t + 6;
        double d2h11 = 6 * t - 2;
        return p0.scale(d2h00).add(m0.scale(d2h10)).add(p1.scale(d2h01)).add(m1.scale(d2h11));
    }

    /** Evaluates full Frenet-like canted rail frame at {@code u in [0, 1]}. */
    public Sample sample(double u) {
        double t = Math.clamp(u, 0.0, 1.0);
        Vec3d pos = evalPos(t);
        Vec3d d1 = evalDeriv1(t);
        double d1Len = Math.max(1e-6, d1.length());
        Vec3d tan = d1.scale(1.0 / d1Len);
        Vec3d d2 = evalDeriv2(t);
        // Signed horizontal curvature (+ = curving right/starboard, - = curving left/port)
        double hSpeed = Math.max(1e-6, Math.hypot(d1.x(), d1.z()));
        double crossY = d1.x() * d2.z() - d1.z() * d2.x(); // positive when turning right in MC (+X east, +Z south)
        double kappa = crossY / (hSpeed * hSpeed * hSpeed);
        // Smooth clothoid-like sine-squared ramp-in/out for cant (superelevation toward inside of turn)
        double ramp = Math.sin(Math.PI * t);
        double cant = Math.clamp(kappa * 18.0, -1.0, 1.0) * maxCantRad * ramp * ramp;

        Vec3d flatRight = new Vec3d(-tan.z(), 0, tan.x());
        double frl = flatRight.length();
        flatRight = frl > 1e-6 ? flatRight.scale(1.0 / frl) : Vec3d.Z;
        Vec3d flatUp = flatRight.cross(tan).normalized();
        // Positive cant banks track down on inside (+right when turning right)
        Vec3d right = flatRight.scale(Math.cos(cant)).subtract(flatUp.scale(Math.sin(cant))).normalized();
        Vec3d up = right.cross(tan).normalized();
        double grade = tan.y() / Math.max(1e-6, Math.hypot(tan.x(), tan.z()));
        return new Sample(t, pos, tan, right, up, kappa, cant, grade);
    }

    /** Equilibrium cant angle (rad) for zero lateral passenger acceleration at speed {@code speedMps} and radius {@code radiusM}. */
    public static double equilibriumCantRad(double speedMps, double radiusM) {
        if (!Double.isFinite(radiusM) || radiusM <= 1.0 || speedMps <= 0) { return 0.0; }
        return Math.atan((speedMps * speedMps) / (9.80665 * radiusM));
    }

    /** Finds the closest point on this curve to {@code worldPos} using coarse scan + Gauss–Newton refinement. */
    public Sample closest(Vec3d worldPos) {
        double bestU = 0.0, bestD2 = Double.POSITIVE_INFINITY;
        int steps = 24;
        for (int i = 0; i <= steps; i++) {
            double u = (double) i / steps;
            double d2 = evalPos(u).subtract(worldPos).lengthSquared();
            if (d2 < bestD2) { bestD2 = d2; bestU = u; }
        }
        double u = bestU;
        for (int iter = 0; iter < 5; iter++) {
            Vec3d r = evalPos(u).subtract(worldPos);
            Vec3d d1 = evalDeriv1(u);
            Vec3d d2 = evalDeriv2(u);
            double f = r.dot(d1);
            double fp = d1.lengthSquared() + r.dot(d2);
            if (Math.abs(fp) < 1e-9) { break; }
            u = Math.clamp(u - f / fp, 0.0, 1.0);
        }
        return sample(u);
    }

    /** Two-way railway turnout / switch choosing between {@code main} (false) and {@code diverging} (true) branches. */
    public record Switch(TrackCurve main, TrackCurve diverging) {
        public TrackCurve active(boolean diverged) { return diverged ? diverging : main; }
    }
}
