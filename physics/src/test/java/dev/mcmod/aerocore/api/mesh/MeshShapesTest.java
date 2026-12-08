package dev.mcmod.aerocore.api.mesh;

import dev.mcmod.aerocore.api.Vec3d;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import static org.junit.jupiter.api.Assertions.*;

/**
 * 0.46 shapes: chamfered boxes, polygons, tori, swept sections, lofts through rings, ear clipping and dents. Solids
 * are checked closed (every edge met once each way), facing out (positive volume by the divergence theorem) and
 * against their volumes worked out by hand.
 */
class MeshShapesTest {
    private static final int GREY = 0xff808080;

    /** Volume enclosed (divergence theorem over the quads' triangles): positive when the faces point out. */
    private static double volume(MeshBuilder<?> m) {
        double v = 0;
        for (MeshBuilder.Quad q : m.quads()) {
            v += q.a().dot(q.b().cross(q.c())) / 6;
            if (!q.c().equals(q.d())) { v += q.a().dot(q.c().cross(q.d())) / 6; }
        }
        return v;
    }

    private record P(long x, long y, long z) {}

    private static P key(Vec3d v) { return new P(Math.round(v.x() * 1e6), Math.round(v.y() * 1e6), Math.round(v.z() * 1e6)); }

    /** Every directed edge has its reverse as often as itself: a closed surface wound one way round. */
    private static void closed(MeshBuilder<?> m) {
        Map<List<P>, Integer> edges = new HashMap<>();
        for (MeshBuilder.Quad q : m.quads()) {
            List<Vec3d> c = new ArrayList<>(List.of(q.a(), q.b(), q.c(), q.d()));
            if (q.c().equals(q.d())) { c.remove(3); }
            for (int i = 0; i < c.size(); i++) {
                P a = key(c.get(i)), b = key(c.get((i + 1) % c.size()));
                if (a.equals(b)) { continue; }
                edges.merge(List.of(a, b), 1, Integer::sum);
            }
        }
        for (Map.Entry<List<P>, Integer> e : edges.entrySet()) {
            Integer back = edges.get(List.of(e.getKey().get(1), e.getKey().get(0)));
            assertEquals(e.getValue(), back, "an open or wrongly wound edge at " + e.getKey());
        }
    }

    private static void finite(MeshBuilder<?> m) {
        for (MeshBuilder.Quad q : m.quads()) {
            for (int i = 0; i < 4; i++) {
                Vec3d p = q.corner(i), n = q.normalAt(i);
                assertTrue(Double.isFinite(p.x() + p.y() + p.z()) && Double.isFinite(n.x() + n.y() + n.z()), "NaN in a quad");
            }
        }
    }

    @Test void aChamferedBoxIsClosedWithTheCutVolume() {
        double a = 1.0, b = 0.5, d = 0.3, c = 0.05;
        Mesh m = new Mesh().chamferedBox(new Vec3d(-0.2, 0.1, 0.4), new Vec3d(-0.2 + a, 0.1 + b, 0.4 + d), c, GREY);
        assertEquals(26, m.quads().size());
        closed(m);
        finite(m);
        assertEquals(chamfered(a, b, d, c), volume(m), 1e-12);
        assertEquals(6, new Mesh().chamferedBox(Vec3d.ZERO, new Vec3d(1, 1, 1), 0, GREY).quads().size());
        // a chamfer bigger than half the cube is held just below it (0.499 of the side): nearly the octahedron |x|+|y|+|z| <= 1
        assertEquals(chamfered(2, 2, 2, 0.998), volume(new Mesh().chamferedBox(new Vec3d(-1, -1, -1), new Vec3d(1, 1, 1), 5, GREY)), 1e-12);
    }

    /**
     * A box chamfered by c: each edge loses a c^2 / 2 prism between the corner cubes; in a corner cube only the
     * tetrahedron beyond the corner face x + y + z = 2c (c^3 / 6) is kept.
     */
    private static double chamfered(double a, double b, double d, double c) {
        return a * b * d - 2 * c * c * (a + b + d) + 16.0 / 3 * c * c * c;
    }

    @Test void aPolygonFacesTheWayItIsAsked() {
        Vec3d[] hex = new Vec3d[6];
        for (int i = 0; i < 6; i++) { double t = Math.PI * i / 3; hex[i] = new Vec3d(0.3 * Math.cos(t), 0.3 * Math.sin(t), 0.5); }
        for (Vec3d out : new Vec3d[]{Vec3d.Z, Vec3d.Z.scale(-1)}) {
            Mesh m = new Mesh().polygon(hex, out, GREY);
            double area = 0;
            for (MeshBuilder.Quad q : m.quads()) {
                assertTrue(MeshOps.faceNormal(q).dot(out) > 0.999);
                assertTrue(q.normal().dot(out) > 0.999);
                area += MeshOps.area(q);
            }
            assertEquals(1.5 * Math.sqrt(3) * 0.09, area, 1e-12);
        }
    }

    @Test void aTorusIsClosedWithPappusVolume() {
        Mesh m = new Mesh().torus(new Vec3d(0.5, 0, 0), new Vec3d(0, 1, 1), 1.0, 0.2, 64, 24, GREY);
        closed(m);
        finite(m);
        double v = volume(m), pappus = 2 * Math.PI * Math.PI * 1.0 * 0.04;
        assertTrue(v > 0.97 * pappus && v < pappus, "torus volume " + v + " against " + pappus);
    }

    /** An I-beam section, 0.2 wide and 0.3 tall, 20 mm flanges and a 12 mm web, centred on its centroid. */
    private static double[][] iBeam() {
        double w = 0.1, h = 0.15, tf = 0.02, tw = 0.006;
        return new double[][]{{-w, -h}, {w, -h}, {w, -h + tf}, {tw, -h + tf}, {tw, h - tf}, {w, h - tf}, {w, h}, {-w, h},
                {-w, h - tf}, {-tw, h - tf}, {-tw, -h + tf}, {-w, -h + tf}};
    }

    private static double area(double[][] p) {
        double a = 0;
        for (int i = 0; i < p.length; i++) { double[] u = p[i], w = p[(i + 1) % p.length]; a += u[0] * w[1] - w[0] * u[1]; }
        return 0.5 * Math.abs(a);
    }

    @Test void aSweptBeamIsClosedWithItsAreaTimesItsLength() {
        double[][] beam = iBeam();
        for (double[][] profile : new double[][][]{beam, reversed(beam)}) {
            Mesh m = new Mesh().sweep(profile, List.of(new Vec3d(0, 1, 0), new Vec3d(2, 1, 0)), Vec3d.Y, GREY, false, false, true);
            closed(m);
            finite(m);
            assertEquals(area(beam) * 2, volume(m), 1e-12);
            // the web stands along the up direction
            Vec3d[] b = m.bounds();
            assertEquals(0.3, b[1].y() - b[0].y(), 1e-12);
            assertEquals(0.2, b[1].z() - b[0].z(), 1e-12);
        }
    }

    private static double[][] reversed(double[][] p) {
        double[][] r = new double[p.length][];
        for (int i = 0; i < p.length; i++) { r[i] = p[p.length - 1 - i]; }
        return r;
    }

    @Test void aSectionSweptRoundABendIsMitredAndKeepsItsVolume() {
        double[][] rect = {{-0.05, -0.025}, {0.05, -0.025}, {0.05, 0.025}, {-0.05, 0.025}};
        List<Vec3d> path = new ArrayList<>();
        int n = 32;
        double length = 0;
        for (int i = 0; i <= n; i++) {
            double t = 0.5 * Math.PI * i / n;
            path.add(new Vec3d(Math.cos(t), 0.2, Math.sin(t)));
            if (i > 0) { length += path.get(i).subtract(path.get(i - 1)).length(); }
        }
        Mesh m = new Mesh().sweep(rect, path, Vec3d.Y, GREY, false, false, true);
        closed(m);
        finite(m);
        // an obliquely cut prism holds its section times the length of its centroid line: mitred joints lose nothing
        assertEquals(0.005 * length, volume(m), 1e-9);
        // a closed loop of a round section: smooth normals, no caps, still closed
        List<Vec3d> loop = MeshBuilder.circle(Vec3d.ZERO, Vec3d.Y, 1, 48);
        double[][] round = new double[16][];
        for (int i = 0; i < 16; i++) { double t = 2 * Math.PI * i / 16; round[i] = new double[]{0.1 * Math.cos(t), 0.1 * Math.sin(t)}; }
        Mesh ring = new Mesh().sweep(round, loop, Vec3d.Y, GREY, true, true, false);
        closed(ring);
        assertTrue(volume(ring) > 0);
        for (MeshBuilder.Quad q : ring.quads()) { assertNotNull(q.normals()); }
    }

    @Test void aLoftThroughSquaresIsAFrustumWhicheverWayTheRingsGo() {
        for (boolean backwards : new boolean[]{false, true}) {
            Vec3d[] bottom = square(0, 0.5), top = square(1, 0.25);
            if (backwards) { bottom = reversed(bottom); top = reversed(top); }
            for (double crease : new double[]{0, 30}) {
                Mesh m = new Mesh().loft(List.of(bottom, top), true, true, GREY, crease);
                closed(m);
                finite(m);
                assertEquals((1 + 0.25 + 0.5) / 3, volume(m), 1e-12);
            }
        }
        // rings of different sizes are refused
        assertThrows(IllegalArgumentException.class, () -> new Mesh().loft(List.of(square(0, 1), new Vec3d[3]), true, true, GREY, 0));
    }

    private static Vec3d[] square(double y, double half) {
        return new Vec3d[]{new Vec3d(-half, y, -half), new Vec3d(half, y, -half), new Vec3d(half, y, half), new Vec3d(-half, y, half)};
    }

    private static Vec3d[] reversed(Vec3d[] p) {
        Vec3d[] r = new Vec3d[p.length];
        for (int i = 0; i < p.length; i++) { r[i] = p[p.length - 1 - i]; }
        return r;
    }

    @Test void earClippingCutsAConcaveOutlineIntoItsArea() {
        double[][] ell = {{0, 0}, {2, 0}, {2, 0.5}, {0.5, 0.5}, {0.5, 2}, {0, 2}};
        for (double[][] outline : new double[][][]{ell, reversed(ell), iBeam()}) {
            List<int[]> t = MeshBuilder.triangulate(outline);
            assertEquals(outline.length - 2, t.size());
            double sum = 0;
            for (int[] tri : t) { sum += area(new double[][]{outline[tri[0]], outline[tri[1]], outline[tri[2]]}); }
            assertEquals(area(outline), sum, 1e-12);
        }
    }

    @Test void extrudingAConcaveOutlineCapsItWithoutFolds() {
        double[][] ell = {{0, 0}, {2, 0}, {2, 0.5}, {0.5, 0.5}, {0.5, 2}, {0, 2}};
        for (double[][] outline : new double[][][]{ell, reversed(ell)}) {
            for (Vec3d depth : new Vec3d[]{new Vec3d(0, 0, 0.3), new Vec3d(0, 0, -0.3)}) {
                Mesh m = new Mesh().extrude(outline, Vec3d.ZERO, Vec3d.X, Vec3d.Y, depth, GREY, false);
                closed(m);
                assertEquals(area(ell) * 0.3, volume(m), 1e-9, "faces out, the caps covering the outline once");
            }
        }
    }

    @Test void dentsAreRepeatableStayClosedAndOnlyPushIn() {
        Mesh panel = new Mesh().chamferedBox(new Vec3d(-1, -0.4, -0.6), new Vec3d(1, 0.4, 0.6), 0.03, GREY);
        Mesh fine = MeshOps.subdivide(panel, 0.1);
        Mesh a = MeshOps.dent(fine, 42, 6, 0.06, 0.25), b = MeshOps.dent(fine, 42, 6, 0.06, 0.25), c = MeshOps.dent(fine, 7, 6, 0.06, 0.25);
        assertEquals(a.quads().size(), fine.quads().size());
        boolean same = true, different = false;
        for (int i = 0; i < a.quads().size(); i++) {
            same &= a.quads().get(i).a().equals(b.quads().get(i).a());
            different |= !a.quads().get(i).a().equals(c.quads().get(i).a());
        }
        assertTrue(same, "the same seed dents the same way");
        assertTrue(different, "another seed dents elsewhere");
        finite(a);
        double before = volume(fine), after = volume(a);
        assertTrue(after < before && after > 0.8 * before, "dents push in a little: " + before + " to " + after);
        Vec3d[] b0 = fine.bounds(), b1 = a.bounds();
        assertTrue(b1[0].x() >= b0[0].x() - 1e-12 && b1[1].x() <= b0[1].x() + 1e-12, "nothing moves out");
        assertEquals(fine.quads().size(), MeshOps.dent(fine, 1, 0, 0.1, 0.1).quads().size());
    }

    @Test void subdividedSolidsStayClosedForTheDentCheck() {
        closed(MeshOps.subdivide(new Mesh().chamferedBox(Vec3d.ZERO, new Vec3d(1, 1, 1), 0.1, GREY), 0.3));
    }
}
