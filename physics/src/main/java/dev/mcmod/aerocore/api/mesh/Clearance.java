package dev.mcmod.aerocore.api.mesh;

import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.Vec3d;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.function.Supplier;

/**
 * 0.46: finds pipes that cross each other or run through solids in a model (a review tool: models must not cross or
 * clip). While {@link #record} runs, every {@link MeshBuilder} keeps what it draws as simple shapes besides its
 * quads: a {@link Tube} for each tube and sweep (a pipe: its centre line and radius), a rod for each lathe and
 * cylinder (a solid of revolution: its axis and largest radius per profile point), a {@link Box} for each box or
 * chamfered box (centre, half sizes, turn) and three for a rounded box (the box less its rounding along each axis in
 * turn); shapes travel with {@link MeshBuilder#add} like quads. Interior, decal
 * and stand-in quads are not recorded. Each shape remembers the model code that drew it (class and line).
 * <p>
 * {@link #check} then reports where a pipe runs into another pipe or a rod (their surfaces overlapping by more than an
 * eighth of the thinner radius) mid-way along both (an overlap reaching either one's end is a joint: a pipe ending on
 * a flange, a collector, a branch; a sleeve or coupler over a pipe; an injector in a runner), or through a box (its
 * centre line less than 0.6 of its radius outside, for longer than two and a half diameters, not at its end). Boxes
 * smaller than the pipe (a clamp block, a bracket round it) are let be. Solids against solids are not checked (bosses sit in
 * castings by design). Pure Java, off by default (no cost while not recording).
 */
public final class Clearance {
    private Clearance() {}

    /** What a shape is. */
    public enum Kind { PIPE, ROD, BOX }

    /** A recorded shape. */
    public sealed interface Shape permits Tube, Box {
        Kind kind();
        String where();
        Shape moved(Orientation rotation, Vec3d offset);
    }

    /** A pipe's or a rod's centre line with a radius at each point. */
    public record Tube(Kind kind, List<Vec3d> path, double[] radii, boolean loop, String where) implements Shape {
        @Override public Tube moved(Orientation rotation, Vec3d offset) {
            List<Vec3d> p = new ArrayList<>(path.size());
            for (Vec3d v : path) { p.add(offset.add(rotation.rotate(v))); }
            return new Tube(kind, p, radii, loop, where);
        }
        public double maxRadius() { double m = 0; for (double r : radii) { m = Math.max(m, r); } return m; }
        public double length() {
            double l = 0;
            for (int i = 0; i + 1 < path.size(); i++) { l += path.get(i + 1).subtract(path.get(i)).length(); }
            return l;
        }
    }

    /** A box: its centre, half sizes and turn. */
    public record Box(Vec3d centre, Vec3d half, Orientation rotation, String where) implements Shape {
        @Override public Kind kind() { return Kind.BOX; }
        @Override public Box moved(Orientation r, Vec3d offset) { return new Box(offset.add(r.rotate(centre)), half, r.multiply(rotation), where); }
    }

    /** One place two shapes overlap: how deep (m) at the worst point. */
    public record Clash(Shape a, Shape b, Vec3d at, double depth) {
        @Override public String toString() {
            return String.format(Locale.ROOT, "%s %s x %s %s: %.1f mm at (%.3f, %.3f, %.3f)", a.kind(), a.where(), b.kind(), b.where(),
                    depth * 1000, at.x(), at.y(), at.z());
        }
    }

    private static final ThreadLocal<Boolean> RECORDING = ThreadLocal.withInitial(() -> false);

    /** Whether builders on this thread record shapes now. */
    public static boolean recording() { return RECORDING.get(); }

    /** Runs a build with recording on (builders made inside it keep their shapes). */
    public static <T> T record(Supplier<T> build) {
        boolean was = RECORDING.get();
        RECORDING.set(true);
        try { return build.get(); } finally { RECORDING.set(was); }
    }

    /** The model code that drew a shape: the first two callers outside the mesh tools (class:line). */
    static String caller() {
        return StackWalker.getInstance().walk(s -> {
            List<StackWalker.StackFrame> f = s.filter(x -> {
                String c = x.getClassName();
                return !c.endsWith(".MeshBuilder") && !c.endsWith(".Clearance") && !c.endsWith(".MeshOps") && !c.endsWith(".PartMesh")
                        && !c.contains("Piping") && !x.getMethodName().startsWith("lambda$");
            }).limit(8).toList();
            if (f.isEmpty()) { return "?"; }
            StackWalker.StackFrame first = f.get(0);
            String c = first.getClassName();
            StringBuilder b = new StringBuilder(c.substring(c.lastIndexOf('.') + 1)).append('.').append(first.getMethodName()).append(':').append(first.getLineNumber());
            // the first caller in another method: where the drawing helper was used
            f.stream().skip(1).filter(x -> !x.getMethodName().equals(first.getMethodName())).findFirst()
                    .ifPresent(x -> b.append(" < ").append(x.getMethodName()).append(':').append(x.getLineNumber()));
            return b.toString();
        });
    }

    // ---------------------------------------------------------------- checking

    /** The clashes among shapes, worst first. */
    public static List<Clash> check(List<Shape> shapes) {
        List<Tube> pipes = new ArrayList<>(), rods = new ArrayList<>();
        List<Box> boxes = new ArrayList<>();
        for (Shape s : shapes) {
            if (s instanceof Tube t && t.path().size() >= 1) { (t.kind() == Kind.PIPE ? pipes : rods).add(t); }
            else if (s instanceof Box b) { boxes.add(b); }
        }
        double[][] pipeBox = new double[pipes.size()][], rodBox = new double[rods.size()][], boxBox = new double[boxes.size()][];
        for (int i = 0; i < pipes.size(); i++) { pipeBox[i] = aabb(pipes.get(i)); }
        for (int i = 0; i < rods.size(); i++) { rodBox[i] = aabb(rods.get(i)); }
        for (int i = 0; i < boxes.size(); i++) { boxBox[i] = aabb(boxes.get(i)); }
        List<Clash> out = new ArrayList<>();
        for (int i = 0; i < pipes.size(); i++) {
            Tube a = pipes.get(i);
            for (int j = i + 1; j < pipes.size(); j++) {
                if (!overlap(pipeBox[i], pipeBox[j])) { continue; }
                Clash c = tubes(a, pipes.get(j));
                if (c != null) { out.add(c); }
            }
            for (int j = 0; j < rods.size(); j++) {
                if (!overlap(pipeBox[i], rodBox[j])) { continue; }
                Clash c = tubes(a, rods.get(j));
                if (c != null) { out.add(c); }
            }
            for (int j = 0; j < boxes.size(); j++) {
                if (!overlap(pipeBox[i], boxBox[j])) { continue; }
                Clash c = pipeInBox(a, boxes.get(j));
                if (c != null) { out.add(c); }
            }
        }
        out.sort(Comparator.comparingDouble(Clash::depth).reversed());
        return out;
    }

    /** Clashes grouped by the two places in the code that drew them: a line per pair of places, worst first, with a count. */
    public static List<String> summary(List<Clash> clashes) {
        Map<String, List<Clash>> by = new LinkedHashMap<>();
        for (Clash c : clashes) {
            String k = c.a().kind() + " " + c.a().where() + " x " + c.b().kind() + " " + c.b().where();
            by.computeIfAbsent(k, x -> new ArrayList<>()).add(c);
        }
        List<String> lines = new ArrayList<>();
        for (var e : by.entrySet()) {
            Clash w = e.getValue().get(0);
            lines.add(String.format(Locale.ROOT, "%3d x  %s  (worst %.1f mm at %.3f, %.3f, %.3f)", e.getValue().size(), e.getKey(),
                    w.depth() * 1000, w.at().x(), w.at().y(), w.at().z()));
        }
        return lines;
    }

    /** A sample along a pipe: arc length, point, radius. */
    private record Sample(double s, Vec3d p, double r) {}

    /** Points along a pipe about every half its radius (the ends included). */
    private static List<Sample> samples(Tube a, double[] cum) {
        double la = cum[cum.length - 1];
        double step = Math.max(0.5 * a.maxRadius(), 0.001);
        int n = Math.min(4000, Math.max(1, (int) Math.ceil(la / step)));
        List<Sample> out = new ArrayList<>(n + 1);
        for (int k = 0; k <= n; k++) {
            double s = la * k / n;
            out.add(new Sample(s, at(a, cum, s), radiusAt(a, cum, s)));
        }
        return out;
    }

    /** The closest point of a line to p: distance, arc length there, radius there. */
    private static double[] nearest(Tube b, double[] cum, Vec3d p) {
        int n = b.path().size();
        if (n == 1) { return new double[]{p.subtract(b.path().get(0)).length(), 0, b.radii()[0]}; }
        double best = Double.MAX_VALUE, u = 0, r = 0;
        int segs = b.loop() ? n : n - 1;
        for (int j = 0; j < segs; j++) {
            Vec3d q0 = b.path().get(j), q1 = b.path().get((j + 1) % n), d = q1.subtract(q0);
            double l2 = d.lengthSquared();
            double t = l2 < 1e-18 ? 0 : Math.clamp(p.subtract(q0).dot(d) / l2, 0, 1);
            double dist = p.subtract(q0.add(d.scale(t))).length();
            if (dist < best) { best = dist; u = cum[j] + t * (cum[j + 1] - cum[j]); r = radius(b, j, t); }
        }
        return new double[]{best, u, r};
    }

    /**
     * The worst crossing of pipe a with pipe or rod b, or null. Along a, the stretches where their surfaces overlap
     * (by more than an eighth of the thinner radius) are found; a stretch reaching an end of a, or meeting b near one
     * of b's ends, is a joint (a pipe ending on another or in a fitting, a branch, a sleeve over it, headers merging)
     * and is let be. What is left crosses mid-way.
     */
    private static Clash tubes(Tube a, Tube b) {
        double[] ca = cumulative(a), cb = cumulative(b);
        double lb = cb[cb.length - 1];
        double[] bb = aabb(b);
        List<Sample> ss = samples(a, ca);
        int n = ss.size();
        boolean[] over = new boolean[n];
        double[] depth = new double[n], along = new double[n], rAt = new double[n];
        for (int k = 0; k < n; k++) {
            Sample x = ss.get(k);
            Vec3d p = x.p();
            double m = x.r();
            if (p.x() < bb[0] - m || p.x() > bb[3] + m || p.y() < bb[1] - m || p.y() > bb[4] + m || p.z() < bb[2] - m || p.z() > bb[5] + m) { continue; }
            double[] q = nearest(b, cb, p);
            double d = x.r() + q[2] - q[0];
            double allow = Math.max(0.125 * Math.min(x.r(), q[2]), 0.0006);
            if (d > allow) { over[k] = true; depth[k] = d; along[k] = q[1]; rAt[k] = q[2]; }
        }
        double worst = 0;
        Vec3d at = null;
        for (int k = 0; k < n; ) {
            if (!over[k]) { k++; continue; }
            int k0 = k;
            while (k < n && over[k]) { k++; }
            int k1 = k - 1;
            boolean endOfA = !a.loop() && (k0 == 0 || k1 == n - 1);
            boolean endOfB = false;
            double runWorst = 0;
            int kw = k0;
            for (int i = k0; i <= k1; i++) {
                double zone = ss.get(i).r() + rAt[i] + 0.002;
                if (!b.loop() && (along[i] <= zone || along[i] >= lb - zone)) { endOfB = true; }
                if (depth[i] > runWorst) { runWorst = depth[i]; kw = i; }
            }
            if (!endOfA && !endOfB && runWorst > worst) { worst = runWorst; at = ss.get(kw).p(); }
        }
        return at == null ? null : new Clash(a, b, at, worst);
    }

    /**
     * The worst a pipe runs through a box, or null: stretches where its centre line is less than 0.6 of its radius
     * outside the box (or inside), longer than two and a half times its diameter (shorter ones pass through a clip
     * or a plate), and not reaching an end of the pipe (a pipe ending in a block, a port, a fitting).
     */
    private static Clash pipeInBox(Tube a, Box b) {
        double ra = a.maxRadius();
        double bigHalf = Math.max(b.half().x(), Math.max(b.half().y(), b.half().z()));
        if (bigHalf < 1.2 * ra) { return null; }
        double[] cum = cumulative(a);
        List<Sample> ss = samples(a, cum);
        int n = ss.size();
        Orientation inv = b.rotation().inverse();
        boolean[] in = new boolean[n];
        double[] depth = new double[n];
        for (int k = 0; k < n; k++) {
            Sample x = ss.get(k);
            Vec3d l = inv.rotate(x.p().subtract(b.centre()));
            double dx = Math.abs(l.x()) - b.half().x(), dy = Math.abs(l.y()) - b.half().y(), dz = Math.abs(l.z()) - b.half().z();
            double outside = Math.sqrt(sq(Math.max(dx, 0)) + sq(Math.max(dy, 0)) + sq(Math.max(dz, 0)));
            double signed = outside > 0 ? outside : Math.max(dx, Math.max(dy, dz));
            if (signed < 0.6 * x.r()) { in[k] = true; depth[k] = x.r() - signed; }
        }
        double worst = 0;
        Vec3d at = null;
        for (int k = 0; k < n; ) {
            if (!in[k]) { k++; continue; }
            int k0 = k;
            while (k < n && in[k]) { k++; }
            int k1 = k - 1;
            boolean end = !a.loop() && (k0 == 0 || k1 == n - 1);
            double length = ss.get(k1).s() - ss.get(k0).s();
            if (end || length < 5.2 * ra) { continue; }   // through more than two diameters (0.6 of a radius each side)
            for (int i = k0; i <= k1; i++) { if (depth[i] > worst) { worst = depth[i]; at = ss.get(i).p(); } }
        }
        return at == null ? null : new Clash(a, b, at, worst);
    }

    // ---------------------------------------------------------------- geometry

    private static double sq(double v) { return v * v; }
    private static double lerp(double a, double b, double t) { return a + (b - a) * t; }
    private static Vec3d lerp(Vec3d a, Vec3d b, double t) { return a.add(b.subtract(a).scale(t)); }

    private static double[] cumulative(Tube t) {
        int n = t.path().size(), m = t.loop() ? n + 1 : n;
        double[] c = new double[Math.max(1, m)];
        for (int i = 1; i < m; i++) { c[i] = c[i - 1] + t.path().get(i % n).subtract(t.path().get(i - 1)).length(); }
        return c;
    }

    private static Vec3d point(Tube t, int i, double f) {
        int n = t.path().size();
        return lerp(t.path().get(i % n), t.path().get((i + 1) % n), f);
    }

    private static double radius(Tube t, int i, double f) {
        int n = t.radii().length;
        if (n == 1) { return t.radii()[0]; }
        return lerp(t.radii()[i % n], t.radii()[(i + 1) % n], f);
    }

    private static Vec3d at(Tube t, double[] cum, double s) {
        int segs = cum.length - 1;
        for (int i = 0; i < segs; i++) {
            if (s <= cum[i + 1] || i == segs - 1) {
                double len = cum[i + 1] - cum[i];
                return point(t, i, len < 1e-12 ? 0 : Math.clamp((s - cum[i]) / len, 0, 1));
            }
        }
        return t.path().get(0);
    }

    private static double radiusAt(Tube t, double[] cum, double s) {
        int segs = cum.length - 1;
        for (int i = 0; i < segs; i++) {
            if (s <= cum[i + 1] || i == segs - 1) {
                double len = cum[i + 1] - cum[i];
                return radius(t, i, len < 1e-12 ? 0 : Math.clamp((s - cum[i]) / len, 0, 1));
            }
        }
        return t.radii()[0];
    }

    private static double[] aabb(Tube t) {
        double r = t.maxRadius();
        double[] b = {Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE};
        for (Vec3d p : t.path()) {
            b[0] = Math.min(b[0], p.x() - r); b[1] = Math.min(b[1], p.y() - r); b[2] = Math.min(b[2], p.z() - r);
            b[3] = Math.max(b[3], p.x() + r); b[4] = Math.max(b[4], p.y() + r); b[5] = Math.max(b[5], p.z() + r);
        }
        return b;
    }

    private static double[] aabb(Box x) {
        Vec3d h = x.half();
        double[] b = {Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE, -Double.MAX_VALUE};
        for (int i = 0; i < 8; i++) {
            Vec3d c = x.centre().add(x.rotation().rotate(new Vec3d((i & 1) == 0 ? -h.x() : h.x(), (i & 2) == 0 ? -h.y() : h.y(), (i & 4) == 0 ? -h.z() : h.z())));
            b[0] = Math.min(b[0], c.x()); b[1] = Math.min(b[1], c.y()); b[2] = Math.min(b[2], c.z());
            b[3] = Math.max(b[3], c.x()); b[4] = Math.max(b[4], c.y()); b[5] = Math.max(b[5], c.z());
        }
        return b;
    }

    private static boolean overlap(double[] a, double[] b) {
        return a[0] <= b[3] && b[0] <= a[3] && a[1] <= b[4] && b[1] <= a[4] && a[2] <= b[5] && b[2] <= a[5];
    }
}
