package dev.mcmod.aerocore.api.frame;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;

/**
 * A frame of cubes (0.48): nodes at integer cells (the cubes' centres, cellM apart), beams between face neighbours, each
 * with its own section and material, for structures built block by block. The beam is Frame's (Euler–Bernoulli, St
 * Venant torsion raised for welded ends' warping, Section.restrainedTorsionNm2), so a lattice and the same Frame give
 * the same answer. Member axes: x from the lower cell to the higher; up +y for x and z links, +x for y links.
 * <p>Solved without assembling: conjugate gradients on the links' stiffness, preconditioned by each node's 6 x 6 block
 * inverted (block Jacobi), from a start the caller gives (the last answer, so a small change takes few iterations).
 * Pieces joined to no support are left out, their freedoms held at zero, and named by unsupported(): with nothing to
 * hold them they fall. A piece held but free to move (a mechanism: one hinge-like support) leaves the solve unconverged.
 * <p>At most maxNodes nodes (node() throws past it), so one structure's solve stays bounded.
 */
public final class Lattice {
    public static final int DEFAULT_MAX_NODES = 8192;

    /** A beam between face neighbours a and b along axis (0 x, 1 y, 2 z), b one cell above a. */
    public record Link(int a, int b, int axis, Section section, FrameMaterial material) {}

    /** A solve: displacements (6 per node: m, then rad), whether it reached the tolerance, iterations, final relative residual. */
    public record Solution(double[] displacements, boolean converged, int iterations, double residual) {
        public Solution { displacements = displacements.clone(); }
        @Override public double[] displacements() { return displacements.clone(); }
        public double displacement(int node, int freedom) { return displacements[node * 6 + freedom]; }
    }

    private record Kind(Section section, FrameMaterial material, int axis) {}

    /** A link kind's stiffness in the world's axes as its non-zero entries: rows, columns, values. */
    private record Sparse(int[] row, int[] col, double[] value, double[] local, double[] rotation) {}

    private static final double[][] ROTATIONS = {
            {1, 0, 0, 0, 1, 0, 0, 0, 1},
            {0, 1, 0, 1, 0, 0, 0, 0, -1},
            {0, 0, 1, 0, 1, 0, -1, 0, 0}};

    private final double cellM;
    private final int maxNodes;
    private final Map<Long, Integer> index = new HashMap<>();
    private int[] xs = new int[64], ys = new int[64], zs = new int[64];
    private int nodes;
    private final List<Link> links = new ArrayList<>();
    private final List<Sparse> stiffness = new ArrayList<>();
    private final Map<Kind, Sparse> kinds = new HashMap<>();
    private double[] springs = new double[6 * 64];
    private boolean[] fixed = new boolean[6 * 64];

    public Lattice(double cellM, int maxNodes) {
        Require.positive(cellM, "Cell size");
        if (maxNodes < 1) { throw new IllegalArgumentException("A lattice needs room for a node"); }
        this.cellM = cellM;
        this.maxNodes = maxNodes;
    }

    public Lattice() { this(1, DEFAULT_MAX_NODES); }

    private static long key(int x, int y, int z) {
        return ((long) (x & 0x3FFFFFF) << 38) | ((long) (z & 0x3FFFFFF) << 12) | (y & 0xFFF);
    }

    /** The node at a cell, added if new; throws IllegalStateException past maxNodes. */
    public int node(int x, int y, int z) {
        Integer at = index.get(key(x, y, z));
        if (at != null) { return at; }
        if (nodes >= maxNodes) { throw new IllegalStateException("A lattice holds at most " + maxNodes + " nodes"); }
        if (nodes == xs.length) {
            int size = xs.length * 2;
            xs = java.util.Arrays.copyOf(xs, size); ys = java.util.Arrays.copyOf(ys, size); zs = java.util.Arrays.copyOf(zs, size);
            springs = java.util.Arrays.copyOf(springs, 6 * size); fixed = java.util.Arrays.copyOf(fixed, 6 * size);
        }
        xs[nodes] = x; ys[nodes] = y; zs[nodes] = z;
        index.put(key(x, y, z), nodes);
        return nodes++;
    }

    /** The node at a cell, or -1. */
    public int find(int x, int y, int z) {
        Integer at = index.get(key(x, y, z));
        return at == null ? -1 : at;
    }

    public int nodeCount() { return nodes; }
    public int linkCount() { return links.size(); }
    public Link link(int i) { return links.get(i); }
    public int[] cell(int node) { checkNode(node); return new int[]{xs[node], ys[node], zs[node]}; }
    public double cellM() { return cellM; }

    /** Joins two face-neighbour nodes with a beam; returns the link's index. */
    public int link(int a, int b, Section section, FrameMaterial material) {
        checkNode(a); checkNode(b);
        Objects.requireNonNull(section, "section"); Objects.requireNonNull(material, "material");
        int dx = xs[b] - xs[a], dy = ys[b] - ys[a], dz = zs[b] - zs[a];
        if (Math.abs(dx) + Math.abs(dy) + Math.abs(dz) != 1) { throw new IllegalArgumentException("A link joins face neighbours"); }
        int axis = dx != 0 ? 0 : dy != 0 ? 1 : 2;
        if (dx + dy + dz < 0) { int t = a; a = b; b = t; }
        Kind kind = new Kind(section, material, axis);
        Sparse k = kinds.computeIfAbsent(kind, this::sparse);
        links.add(new Link(a, b, axis, section, material));
        stiffness.add(k);
        return links.size() - 1;
    }

    private Sparse sparse(Kind kind) {
        Section s = kind.section();
        double e = kind.material().modulusPa();
        double[] local = Beam.local(e * s.areaM2(), s.restrainedTorsionNm2(kind.material(), cellM), e * s.iyM4(), e * s.izM4(), cellM);
        double[] r = ROTATIONS[kind.axis()];
        double[] world = Beam.toFrame(local, r);
        int count = 0;
        for (double v : world) { if (v != 0) { count++; } }
        int[] row = new int[count], col = new int[count];
        double[] value = new double[count];
        int at = 0;
        for (int i = 0; i < 144; i++) { if (world[i] != 0) { row[at] = i / 12; col[at] = i % 12; value[at++] = world[i]; } }
        return new Sparse(row, col, value, local, r);
    }

    /** Springs to the ground at a node (N/m along x y z, N m/rad about them; Support.FIXED holds that freedom). */
    public void support(int node, double[] rates) {
        checkNode(node);
        if (rates.length != 6) { throw new IllegalArgumentException("Six rates"); }
        for (int d = 0; d < 6; d++) {
            if (rates[d] == FrameAnalysis.Support.FIXED) { fixed[node * 6 + d] = true; } else { Require.nonnegative(rates[d], "A spring"); springs[node * 6 + d] += rates[d]; }
        }
    }

    /** Holds a node in all six freedoms. */
    public void fix(int node) { checkNode(node); for (int d = 0; d < 6; d++) { fixed[node * 6 + d] = true; } }

    /** Whether a node has any support. */
    public boolean supported(int node) {
        for (int d = 0; d < 6; d++) { if (fixed[node * 6 + d] || springs[node * 6 + d] > 0) { return true; } }
        return false;
    }

    /** The nodes on pieces joined to no support (in node order): they would fall. */
    public int[] unsupported() {
        int[] parent = pieces();
        boolean[] held = new boolean[nodes];
        for (int i = 0; i < nodes; i++) { if (supported(i)) { held[root(parent, i)] = true; } }
        int count = 0;
        for (int i = 0; i < nodes; i++) { if (!held[root(parent, i)]) { count++; } }
        int[] out = new int[count];
        int at = 0;
        for (int i = 0; i < nodes; i++) { if (!held[root(parent, i)]) { out[at++] = i; } }
        return out;
    }

    private int[] pieces() {
        int[] parent = new int[nodes];
        for (int i = 0; i < nodes; i++) { parent[i] = i; }
        for (Link l : links) {
            int ra = root(parent, l.a()), rb = root(parent, l.b());
            if (ra != rb) { parent[Math.max(ra, rb)] = Math.min(ra, rb); }
        }
        return parent;
    }

    private static int root(int[] parent, int i) {
        while (parent[i] != i) { parent[i] = parent[parent[i]]; i = parent[i]; }
        return i;
    }

    /**
     * Displacements under loads (6 per node: N along x y z, N m about them) from start (6 per node, or null for zero), to
     * a relative residual of tolerance (1e-8 is plenty for usage), at most maxIterations.
     */
    public Solution solve(double[] loads, double[] start, double tolerance, int maxIterations) {
        int n = 6 * nodes;
        if (loads.length != n) { throw new IllegalArgumentException("Loads are 6 per node"); }
        if (start != null && start.length != n) { throw new IllegalArgumentException("The start is 6 per node"); }
        boolean[] held = java.util.Arrays.copyOf(fixed, n);
        for (int node : unsupported()) { for (int d = 0; d < 6; d++) { held[node * 6 + d] = true; } }
        double[][] pre = preconditioner(held);
        double[] x = new double[n], b = new double[n];
        for (int i = 0; i < n; i++) { b[i] = held[i] ? 0 : loads[i]; x[i] = held[i] || start == null ? 0 : start[i]; }
        double bNorm = Math.sqrt(dot(b, b));
        if (bNorm == 0) { return new Solution(new double[n], true, 0, 0); }
        double[] r = product(x, held);
        for (int i = 0; i < n; i++) { r[i] = b[i] - r[i]; }
        double[] z = precondition(pre, r), p = z.clone();
        double rz = dot(r, z), residual = Math.sqrt(dot(r, r)) / bNorm;
        int iteration = 0;
        while (residual > tolerance && iteration < maxIterations) {
            double[] q = product(p, held);
            double pq = dot(p, q);
            if (!(pq > 0)) { break; }
            double alpha = rz / pq;
            for (int i = 0; i < n; i++) { x[i] += alpha * p[i]; r[i] -= alpha * q[i]; }
            iteration++;
            residual = Math.sqrt(dot(r, r)) / bNorm;
            if (residual <= tolerance) { break; }
            z = precondition(pre, r);
            double next = dot(r, z), beta = next / rz;
            rz = next;
            for (int i = 0; i < n; i++) { p[i] = z[i] + beta * p[i]; }
        }
        boolean converged = residual <= tolerance && Double.isFinite(residual);
        return new Solution(x, converged, iteration, residual);
    }

    /** K x with springs, 0 on held freedoms. */
    private double[] product(double[] x, boolean[] held) {
        double[] y = new double[x.length];
        int[] base = new int[2];
        for (int li = 0; li < links.size(); li++) {
            Link l = links.get(li);
            Sparse k = stiffness.get(li);
            base[0] = l.a() * 6; base[1] = l.b() * 6;
            int[] row = k.row(), col = k.col();
            double[] v = k.value();
            for (int e = 0; e < v.length; e++) {
                int i = base[row[e] / 6] + row[e] % 6, j = base[col[e] / 6] + col[e] % 6;
                y[i] += v[e] * x[j];
            }
        }
        for (int i = 0; i < y.length; i++) { y[i] = held[i] ? 0 : y[i] + springs[i] * x[i]; }
        return y;
    }

    /** Each node's 6 x 6 diagonal block inverted (held freedoms as identity). */
    private double[][] preconditioner(boolean[] held) {
        double[][] block = new double[nodes][36];
        for (int li = 0; li < links.size(); li++) {
            Link l = links.get(li);
            Sparse k = stiffness.get(li);
            for (int e = 0; e < k.value().length; e++) {
                int r = k.row()[e], c = k.col()[e];
                if (r / 6 != c / 6) { continue; }
                block[r < 6 ? l.a() : l.b()][(r % 6) * 6 + c % 6] += k.value()[e];
            }
        }
        double[][] out = new double[nodes][];
        for (int node = 0; node < nodes; node++) {
            double[][] a = new double[6][6];
            for (int i = 0; i < 6; i++) {
                for (int j = 0; j < 6; j++) {
                    boolean hi = held[node * 6 + i], hj = held[node * 6 + j];
                    a[i][j] = hi || hj ? (i == j ? 1 : 0) : block[node][i * 6 + j];
                }
                if (!held[node * 6 + i]) { a[i][i] += springs[node * 6 + i]; }
            }
            double[][] inv = Dense.inverse(a);
            double[] flat = new double[36];
            for (int i = 0; i < 6; i++) {
                for (int j = 0; j < 6; j++) {
                    // a node with no stiffness in some freedom (left alone): keep it out of the search
                    flat[i * 6 + j] = inv == null ? (i == j && a[i][i] > 0 ? 1 / a[i][i] : 0) : inv[i][j];
                }
            }
            for (int i = 0; i < 6; i++) { if (held[node * 6 + i]) { for (int j = 0; j < 6; j++) { flat[i * 6 + j] = 0; flat[j * 6 + i] = 0; } } }
            out[node] = flat;
        }
        return out;
    }

    private static double[] precondition(double[][] pre, double[] r) {
        double[] z = new double[r.length];
        for (int node = 0; node < pre.length; node++) {
            double[] m = pre[node];
            int b = node * 6;
            for (int i = 0; i < 6; i++) {
                double s = 0;
                for (int j = 0; j < 6; j++) { s += m[i * 6 + j] * r[b + j]; }
                z[b + i] = s;
            }
        }
        return z;
    }

    private static double dot(double[] a, double[] b) {
        double s = 0;
        for (int i = 0; i < a.length; i++) { s += a[i] * b[i]; }
        return s;
    }

    /** What the joints put on a link's ends in its own axes (force then moment at a, then at b), from displacements. */
    public double[] endForces(int link, double[] u) {
        Link l = links.get(link);
        Sparse k = stiffness.get(link);
        double[] r = k.rotation(), ul = new double[12];
        for (int blk = 0; blk < 4; blk++) {
            int base = (blk < 2 ? l.a() : l.b()) * 6 + (blk % 2) * 3;
            for (int a = 0; a < 3; a++) { ul[3 * blk + a] = r[3 * a] * u[base] + r[3 * a + 1] * u[base + 1] + r[3 * a + 2] * u[base + 2]; }
        }
        double[] f = new double[12];
        double[] kl = k.local();
        for (int i = 0; i < 12; i++) { double s = 0; for (int j = 0; j < 12; j++) { s += kl[i * 12 + j] * ul[j]; } f[i] = s; }
        return f;
    }

    /**
     * A link's usage (von Mises over yield; 1 at yield), as FrameAnalysis counts it: axial and both bending stresses at the
     * farthest corner and the warping stress of welded ends, with the torsional shear.
     */
    public double usage(int link, double[] u) {
        Link l = links.get(link);
        double[] f = endForces(link, u);
        Section s = l.section();
        Section.TorsionStress torsion = s.torsionStress(l.material(), cellM, Frame.WELDED, f[9]);
        double sigma = Math.abs(f[6]) / s.areaM2() + Math.max(s.bendingPa(f[4], f[5]), s.bendingPa(f[10], f[11])) + torsion.warpingPa();
        double tau = torsion.shearPa();
        return Math.sqrt(sigma * sigma + 3 * tau * tau) / l.material().yieldPa();
    }

    /** What a node's supports carry (force then moment, world axes): K u - loads at a supported node. */
    public double[] reaction(int node, double[] u, double[] loads) {
        checkNode(node);
        double[] out = new double[6];
        int b0 = node * 6;
        for (int li = 0; li < links.size(); li++) {
            Link l = links.get(li);
            if (l.a() != node && l.b() != node) { continue; }
            Sparse k = stiffness.get(li);
            int[] base = {l.a() * 6, l.b() * 6};
            for (int e = 0; e < k.value().length; e++) {
                int i = base[k.row()[e] / 6] + k.row()[e] % 6;
                if (i < b0 || i >= b0 + 6) { continue; }
                int j = base[k.col()[e] / 6] + k.col()[e] % 6;
                out[i - b0] += k.value()[e] * u[j];
            }
        }
        for (int d = 0; d < 6; d++) { out[d] += springs[b0 + d] * u[b0 + d] - loads[b0 + d]; }
        return out;
    }

    private void checkNode(int node) {
        if (node < 0 || node >= nodes) { throw new IllegalArgumentException("No node " + node); }
    }
}
