package dev.mcmod.aerocore.neoforge.client;

import com.mojang.blaze3d.vertex.PoseStack;
import com.mojang.blaze3d.vertex.VertexConsumer;
import com.mojang.math.Axis;
import dev.mcmod.aerocore.api.HullSection;
import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.SlenderHull;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.mesh.MeshOps;

import java.util.ArrayList;
import java.util.List;

/**
 * 0.46: the demonstrators' shapes (the test hull, the planing boat, the platform), drawn with the mesh tools instead of
 * boxes: a hull lofted through rings that keep its sheer corners, with rubbing strakes; a propeller of lofted blades
 * (B-series chord, pitch from the pitch ratio, thinning and skewed towards the tip) on a hub with a spinner; a
 * NACA 0012 rudder on its stock with a tiller. Built once; the rotor and the rudder are turned by the caller's pose.
 */
final class DemoFittings {
    static final int METAL = 0xff8a8f96, DARK = 0xff3a3d42, BRONZE = 0xffc8913a, FENDER = 0xff2a2c2e, WOOD = 0xff8a6440;

    private DemoFittings() {}

    // ---------------------------------------------------------------- hulls

    /**
     * Rings round each section on rays from its centroid, as the hull's physics sees it, but warped so that the
     * sheer corners are ring points (deckSpans of the spans run across the deck): a plain fan of rays cuts the corner
     * between the deck and the side by centimetres, and anything fitted along the sheer then stands off the skin.
     */
    static List<Vec3d[]> rings(SlenderHull hull, int around, int deckSpans) {
        List<Vec3d[]> rings = new ArrayList<>();
        int half = deckSpans / 2;
        for (HullSection s : hull.sections()) {
            HullSection.Wet full = s.clip(1, 0, 1e9);
            double cy = full.centroidY(), cz = full.centroidZ();
            double[] star = null, port = null;
            for (double[] v : s.vertices()) {
                if (star == null || v[1] > star[1] + 1e-9 || (Math.abs(v[1] - star[1]) <= 1e-9 && v[0] > star[0])) { star = v; }
                if (port == null || v[1] < port[1] - 1e-9 || (Math.abs(v[1] - port[1]) <= 1e-9 && v[0] > port[0])) { port = v; }
            }
            // angles from straight up turning to starboard
            double toStar = Math.atan2(star[1] - cz, star[0] - cy), toPort = 2 * Math.PI + Math.atan2(port[1] - cz, port[0] - cy);
            Vec3d[] ring = new Vec3d[around];
            for (int k = 0; k < around; k++) {
                double angle = k <= half ? toStar * k / half
                        : k >= around - half ? 2 * Math.PI - (2 * Math.PI - toPort) * (around - k) / half
                        : toStar + (toPort - toStar) * (k - half) / (around - 2 * half);
                ring[k] = hit(s, cy, cz, angle);
            }
            rings.add(ring);
        }
        return rings;
    }

    private static Vec3d hit(HullSection s, double cy, double cz, double angle) {
        double dy = Math.cos(angle), dz = Math.sin(angle), t = Double.POSITIVE_INFINITY;
        List<double[]> v = s.vertices();
        for (int i = 0; i < v.size(); i++) {
            double[] p = v.get(i), q = v.get((i + 1) % v.size());
            double ey = q[0] - p[0], ez = q[1] - p[1], denominator = dy * ez - dz * ey;
            if (Math.abs(denominator) < 1e-12) { continue; }
            double oy = p[0] - cy, oz = p[1] - cz;
            double along = (oy * ez - oz * ey) / denominator, edge = (oy * dz - oz * dy) / denominator;
            if (along > 0 && edge >= -1e-9 && edge <= 1 + 1e-9) { t = Math.min(t, along); }
        }
        if (!Double.isFinite(t)) { t = 0; }
        return new Vec3d(s.xM(), cy + t * dy, cz + t * dz);
    }

    /**
     * The hull's skin: deck, topsides and bottom (below a line) lofted ring to ring, the ends closed, normals smoothed
     * across the bilges but kept sharp at the sheer and chines; a rubbing strake along each sheer a little below the
     * deck, ending where the hull narrows to its stem and stern.
     */
    static PartMesh hull(SlenderHull hull, double deckY, double bottomBelow, int deck, int topside, int bottom) {
        int around = 40;
        List<Vec3d[]> rings = rings(hull, around, 10);
        PartMesh skin = new PartMesh();
        for (int i = 0; i + 1 < rings.size(); i++) {
            Vec3d[] a = rings.get(i), b = rings.get(i + 1);
            for (int k = 0; k < around; k++) {
                int n = (k + 1) % around;
                // rings turn from straight up towards starboard: counter-clockwise seen from outside
                Vec3d normal = a[n].subtract(a[k]).cross(b[k].subtract(a[k]));
                skin.quad(a[k], a[n], b[n], b[k], colour(a[k], a[n], deckY, bottomBelow, deck, topside, bottom), normal);
            }
        }
        for (int end = 0; end < 2; end++) {
            Vec3d[] ring = rings.get(end == 0 ? 0 : rings.size() - 1);
            Vec3d centre = Vec3d.ZERO;
            for (Vec3d v : ring) { centre = centre.add(v.scale(1.0 / around)); }
            Vec3d normal = end == 0 ? Vec3d.X.scale(-1) : Vec3d.X;
            for (int k = 0; k < around; k++) {
                int n = (k + 1) % around;
                Vec3d first = end == 0 ? ring[n] : ring[k], second = end == 0 ? ring[k] : ring[n];
                skin.quad(centre, first, second, second, colour(ring[k], ring[n], deckY, bottomBelow, deck, topside, bottom), normal);
            }
        }
        PartMesh out = new PartMesh();
        out.add(MeshOps.smooth(skin, 35), Orientation.IDENTITY, Vec3d.ZERO);
        double strake = 0.022, widest = 0;
        for (Vec3d[] r : rings) { widest = Math.max(widest, r[5].z()); }
        for (int side = -1; side <= 1; side += 2) {
            List<Vec3d> path = new ArrayList<>();
            for (Vec3d[] r : rings) {
                Vec3d corner = r[side > 0 ? 5 : around - 5];
                if (Math.abs(corner.z()) < 0.25 * widest) { continue; }
                // a half-round on the side, 6 cm under the sheer
                path.add(new Vec3d(corner.x(), corner.y() - 0.06, corner.z() + side * strake * 0.45));
            }
            if (path.size() >= 2) { out.tube(path, strake, 10, FENDER); }
        }
        return out;
    }

    private static int colour(Vec3d a, Vec3d b, double deckY, double bottomBelow, int deck, int topside, int bottom) {
        if (Math.abs(a.y() - deckY) < 1e-6 && Math.abs(b.y() - deckY) < 1e-6) { return deck; }
        return 0.5 * (a.y() + b.y()) < bottomBelow ? bottom : topside;
    }

    /** A mooring cleat on a deck: a base and two horns along x. */
    static void cleat(PartMesh out, Vec3d at, double size) {
        out.chamferedBox(at.add(new Vec3d(-0.3 * size, 0, -0.18 * size)), at.add(new Vec3d(0.3 * size, 0.35 * size, 0.18 * size)), 0.06 * size, METAL);
        out.lathe(at.add(new Vec3d(-size, 0.45 * size, 0)), at.add(new Vec3d(size, 0.45 * size, 0)),
                new double[]{0, 0, 0.3, 0.7, 1, 1}, new double[]{0, 0.1 * size, 0.15 * size, 0.15 * size, 0.1 * size, 0}, null, 12, METAL, false);
    }

    // ---------------------------------------------------------------- propellers and rudders

    /**
     * A propeller about +x at the origin, turning +y towards +z (its leading edges at +z, the faces aft): blades of
     * the B-series' widest chord 2.073 (Ae/A0) D / Z at about 0.65 R (Kuiper 1992), each section at its geometric pitch
     * angle atan(P / (2 pi r)), 4.5 % of D thick at the root to 0.5 % at the tip, skewed back towards the tip; the hub
     * with a spinner aft and a shaft boss forward.
     */
    static PartMesh rotor(double diameter, int blades, double pitchRatio, double areaRatio, int color) {
        PartMesh out = new PartMesh();
        double radius = diameter / 2, hub = Math.max(0.025, 0.18 * radius);
        double widest = 2.073 * areaRatio * diameter / blades;
        int stations = 10, around = 16;
        double rootAft = 0, rootFore = 0;
        for (int b = 0; b < blades; b++) {
            double turn = 2 * Math.PI * b / blades, cos = Math.cos(turn), sin = Math.sin(turn);
            List<Vec3d[]> rings = new ArrayList<>();
            for (int i = 0; i < stations; i++) {
                double f = (double) i / (stations - 1), r = 0.8 * hub + f * (radius - 0.8 * hub), x = r / radius;
                double chord = widest * Math.max(0.06, (0.62 + 0.38 * Math.sin(Math.PI * Math.min(1, x / 1.3))) * Math.sqrt(Math.max(0, 1 - Math.pow(x, 8))));
                double pitch = Math.atan(pitchRatio * diameter / (2 * Math.PI * r));
                double thick = diameter * (0.045 - 0.04 * x), skew = -0.3 * widest * x * x;
                Vec3d along = new Vec3d(Math.sin(pitch), 0, Math.cos(pitch)), back = new Vec3d(Math.cos(pitch), 0, -Math.sin(pitch));
                Vec3d[] ring = new Vec3d[around];
                for (int k = 0; k < around; k++) {
                    double a = 2 * Math.PI * k / around, c = Math.cos(a), s = Math.sin(a);
                    // a flat-faced section: an elliptic back, a face a quarter as full, a little camber
                    double zeta = 0.5 * chord * c + skew, eta = 0.5 * thick * s * (s > 0 ? 1 : 0.25) + 0.02 * chord * (1 - c * c);
                    Vec3d p = new Vec3d(0, r, 0).add(along.scale(zeta)).add(back.scale(eta));
                    ring[k] = new Vec3d(p.x(), p.y() * cos - p.z() * sin, p.y() * sin + p.z() * cos);
                }
                if (i == 0) { for (Vec3d q : ring) { rootAft = Math.min(rootAft, q.x()); rootFore = Math.max(rootFore, q.x()); } }
                rings.add(ring);
            }
            out.loft(rings, true, true, color, 50);
        }
        // the hub: a barrel the blade roots sit in, a spinner aft, a boss forward for the shaft
        double aft = 0.008 - rootAft, fore = rootFore + 0.008;
        out.lathe(new Vec3d(-aft, 0, 0), new Vec3d(fore, 0, 0), new double[]{0, 0, 1, 1}, new double[]{0, hub, hub, 0.7 * hub}, null, 20, color, true);
        int n = 6;
        double[] along = new double[n + 1], radiusAt = new double[n + 1];
        for (int j = 0; j <= n; j++) {
            double f = (double) j / n;
            along[j] = f;
            radiusAt[j] = hub * Math.sqrt(Math.max(0, 1 - (1 - f) * (1 - f)));
        }
        out.lathe(new Vec3d(-aft - 1.4 * hub, 0, 0), new Vec3d(-aft, 0, 0), along, radiusAt, null, 20, color, false);
        out.lathe(new Vec3d(fore, 0, 0), new Vec3d(fore + 0.6 * hub, 0, 0), new double[]{0, 0, 1, 1}, new double[]{0, 0.7 * hub, 0.55 * hub, 0}, null, 16, METAL, true);
        return out;
    }

    /**
     * A spade rudder about its stock on the y axis: a NACA 0012 section of a chord, the stock at its quarter chord
     * (leading edge +x, trailing edge aft), span centred on the origin; the stock rising to a height with a tiller
     * pointing forward over it.
     */
    static PartMesh rudder(double chord, double span, double stockTop) {
        PartMesh out = new PartMesh();
        int n = 14;
        List<double[]> outline = new ArrayList<>();
        double[] xs = new double[n + 1], half = new double[n + 1];
        for (int i = 0; i <= n; i++) {
            double xi = 0.5 * (1 - Math.cos(Math.PI * i / n));
            half[i] = 5 * 0.12 * chord * (0.2969 * Math.sqrt(xi) - 0.1260 * xi - 0.3516 * xi * xi + 0.2843 * xi * xi * xi - 0.1036 * xi * xi * xi * xi);
            xs[i] = 0.25 * chord - xi * chord;
        }
        for (int i = 0; i <= n; i++) { outline.add(new double[]{xs[i], Math.max(0, half[i])}); }
        for (int i = n - 1; i >= 1; i--) { outline.add(new double[]{xs[i], -Math.max(0, half[i])}); }
        out.extrude(outline.toArray(new double[0][]), new Vec3d(0, -0.5 * span, 0), Vec3d.X, Vec3d.Z, new Vec3d(0, span, 0), METAL, true);
        double stock = Math.min(0.016, 0.045 * chord);
        out.cylinder(new Vec3d(0, 0.5 * span - 0.02, 0), new Vec3d(0, stockTop + 0.035, 0), stock, stock, 14, DARK);
        out.lathe(new Vec3d(0, 0.5 * span, 0), new Vec3d(0, 0.5 * span + 0.03, 0), new double[]{0, 0, 1, 1}, new double[]{0, 2 * stock, 1.6 * stock, 0}, null, 14, DARK, true);
        out.chamferedBox(new Vec3d(-0.02, stockTop + 0.015, -0.012), new Vec3d(0.32, stockTop + 0.035, 0.012), 0.004, WOOD);
        return out;
    }

    /** Draws a rotor mesh turned to an angle about +x at a hub. */
    static void emitTurning(PartMesh rotor, VertexConsumer out, PoseStack stack, Vec3d hub, float angle, int light) {
        stack.pushPose();
        stack.translate(hub.x(), hub.y(), hub.z());
        stack.mulPose(Axis.XP.rotation(angle));
        rotor.emit(out, stack, light);
        stack.popPose();
    }
}
