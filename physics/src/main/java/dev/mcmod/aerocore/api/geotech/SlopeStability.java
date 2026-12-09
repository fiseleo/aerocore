package dev.mcmod.aerocore.api.geotech;

/**
 * A slope's factor of safety by Bishop's simplified method of slices (0.48): cuts, embankments, a dam's flanks, a tunnel
 * portal's face (Bishop 1955; Duncan, Wright and Brandon, Soil Strength and Slope Stability, ch. 6).
 * <p>The ground is a profile y(x) (m, x across the slope, y up; points ascending in x), of one soil (c, φ, γ) with a pore
 * pressure ratio r_u = u / (γ h) (0 dry). A trial surface is a circle (centre, radius) cutting the profile; its slices
 * (60) between the circle's two crossings each have weight W = γ b h and base angle α, and
 * F = Σ [c b + (W - u b) tan φ] / m_α ÷ Σ W sin α, m_α = cos α (1 + tan α tan φ / F), solved by fixed point. With φ = 0 it
 * is the arc's moment balance c L R / (W d) exactly. criticalCircle searches centres and radii for the least F.
 */
public final class SlopeStability {
    private SlopeStability() {}

    private static final int SLICES = 60;

    /** A trial circle's factor of safety and the stretch of ground it slides (x of its two crossings). */
    public record Trial(double centreXM, double centreYM, double radiusM, double factor, double fromXM, double toXM) {}

    /** The ground's height at x (linear between points, level beyond them). */
    public static double surface(double[] xs, double[] ys, double x) {
        int n = xs.length;
        if (x <= xs[0]) { return ys[0]; }
        if (x >= xs[n - 1]) { return ys[n - 1]; }
        int i = 1;
        while (xs[i] < x) { i++; }
        double t = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
        return ys[i - 1] + t * (ys[i] - ys[i - 1]);
    }

    /** Bishop's factor for one circle; NaN when the circle does not cut a slice of ground out. */
    public static Trial bishop(double[] xs, double[] ys, double cohesionPa, double frictionRad, double unitWeightNm3, double poreRatio,
                               double centreXM, double centreYM, double radiusM) {
        if (xs.length != ys.length || xs.length < 2) { throw new IllegalArgumentException("A profile needs two points or more"); }
        // the circle's lower arc against the ground: where it lies below the surface
        double lo = centreXM - radiusM, hi = centreXM + radiusM;
        int scan = 400;
        double from = Double.NaN, to = Double.NaN;
        for (int i = 0; i <= scan; i++) {
            double x = lo + (hi - lo) * i / scan;
            double below = surface(xs, ys, x) - arc(centreXM, centreYM, radiusM, x);
            if (below > 1e-9) { if (Double.isNaN(from)) { from = x; } to = x; }
        }
        if (Double.isNaN(from) || to - from < 1e-6) { return new Trial(centreXM, centreYM, radiusM, Double.NaN, from, to); }
        from = edge(xs, ys, centreXM, centreYM, radiusM, Math.max(lo, from - (hi - lo) / scan), from);
        to = edge(xs, ys, centreXM, centreYM, radiusM, Math.min(hi, to + (hi - lo) / scan), to);
        double b = (to - from) / SLICES, tanPhi = Math.tan(frictionRad);
        double[] w = new double[SLICES], alpha = new double[SLICES], u = new double[SLICES];
        double driving = 0;
        for (int i = 0; i < SLICES; i++) {
            double x = from + (i + 0.5) * b;
            double h = Math.max(0, surface(xs, ys, x) - arc(centreXM, centreYM, radiusM, x));
            w[i] = unitWeightNm3 * b * h;
            u[i] = poreRatio * unitWeightNm3 * h;
            // the base's slope: the circle's tangent, positive where the slide moves down toward -x... taken as the drop direction
            alpha[i] = Math.asin(Math.max(-1, Math.min(1, (centreXM - x) / radiusM)));
            driving += w[i] * Math.sin(alpha[i]);
        }
        // a slope falling toward +x slides that way: measure the angles so the driving moment is positive
        if (driving < 0) { for (int i = 0; i < SLICES; i++) { alpha[i] = -alpha[i]; } driving = -driving; }
        if (!(driving > 0)) { return new Trial(centreXM, centreYM, radiusM, Double.NaN, from, to); }
        double f = 1.5;
        for (int it = 0; it < 200; it++) {
            double resisting = 0;
            for (int i = 0; i < SLICES; i++) {
                double m = Math.cos(alpha[i]) * (1 + Math.tan(alpha[i]) * tanPhi / f);
                if (m < 0.2) { m = 0.2; }   // a steep slice at the toe: the usual floor on m_α
                resisting += (cohesionPa * b + Math.max(0, w[i] - u[i] * b) * tanPhi) / m;
            }
            double next = resisting / driving;
            if (Math.abs(next - f) < 1e-10 * f) { f = next; break; }
            f = next;
        }
        return new Trial(centreXM, centreYM, radiusM, f, from, to);
    }

    private static double arc(double cx, double cy, double r, double x) {
        double d = r * r - (x - cx) * (x - cx);
        return d <= 0 ? cy : cy - Math.sqrt(d);
    }

    /** Bisects for where the circle meets the surface between an outside x and an inside x. */
    private static double edge(double[] xs, double[] ys, double cx, double cy, double r, double outside, double inside) {
        double a = outside, b = inside;
        for (int i = 0; i < 60; i++) {
            double m = 0.5 * (a + b);
            if (surface(xs, ys, m) - arc(cx, cy, r, m) > 0) { b = m; } else { a = m; }
        }
        return 0.5 * (a + b);
    }

    /**
     * The least factor over a grid of centres (from x0 to x1 and y0 to y1, n by n) and radii (rN between r0 and r1),
     * refined twice around the best; slides shallower than minDepthM (deepest point under the surface) are skipped.
     */
    public static Trial criticalCircle(double[] xs, double[] ys, double cohesionPa, double frictionRad, double unitWeightNm3, double poreRatio,
                                       double x0, double x1, double y0, double y1, double r0, double r1, double minDepthM) {
        Trial best = null;
        double cx0 = x0, cx1 = x1, cy0 = y0, cy1 = y1, rr0 = r0, rr1 = r1;
        for (int round = 0; round < 3; round++) {
            int n = 12, rn = 12;
            for (int i = 0; i <= n; i++) {
                for (int j = 0; j <= n; j++) {
                    for (int k = 0; k <= rn; k++) {
                        double cx = cx0 + (cx1 - cx0) * i / n, cy = cy0 + (cy1 - cy0) * j / n, r = rr0 + (rr1 - rr0) * k / rn;
                        Trial t = bishop(xs, ys, cohesionPa, frictionRad, unitWeightNm3, poreRatio, cx, cy, r);
                        if (Double.isNaN(t.factor())) { continue; }
                        double deepest = 0;
                        for (int s = 0; s <= 20; s++) {
                            double x = t.fromXM() + (t.toXM() - t.fromXM()) * s / 20;
                            deepest = Math.max(deepest, surface(xs, ys, x) - arc(cx, cy, r, x));
                        }
                        if (deepest < minDepthM) { continue; }
                        if (best == null || t.factor() < best.factor()) { best = t; }
                    }
                }
            }
            if (best == null) { return null; }
            double sx = (cx1 - cx0) / 6, sy = (cy1 - cy0) / 6, sr = (rr1 - rr0) / 6;
            cx0 = best.centreXM() - sx; cx1 = best.centreXM() + sx; cy0 = best.centreYM() - sy; cy1 = best.centreYM() + sy;
            rr0 = Math.max(1e-3, best.radiusM() - sr); rr1 = best.radiusM() + sr;
        }
        return best;
    }

    /** An infinite slope's factor (a long shallow slide parallel to the surface): c / (γ z cos²β tan β) + (1 - r_u / cos²β) tan φ / tan β. */
    public static double infiniteSlope(double slopeRad, double depthM, double cohesionPa, double frictionRad, double unitWeightNm3, double poreRatio) {
        double c2 = Math.pow(Math.cos(slopeRad), 2), tb = Math.tan(slopeRad);
        return cohesionPa / (unitWeightNm3 * depthM * c2 * tb) + (1 - poreRatio / c2) * Math.tan(frictionRad) / tb;
    }
}
