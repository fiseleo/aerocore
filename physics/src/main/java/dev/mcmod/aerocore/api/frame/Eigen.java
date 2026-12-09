package dev.mcmod.aerocore.api.frame;

import java.util.Arrays;
import java.util.SplittableRandom;
import java.util.function.UnaryOperator;

/**
 * The largest eigenvalues μ of B φ = μ K φ for a frame on its supports (0.48), K its stiffness (factored in the Held),
 * B symmetric (the lumped masses for natural frequencies, μ = 1 / ω²; minus the geometric stiffness for buckling,
 * μ = 1 / λ). Subspace iteration (Bathe, Finite Element Procedures, §11.6) on q = max(2 p, p + 8) vectors: Y = K⁻¹ B X,
 * then the Rayleigh–Ritz problem on Y's span, until the wanted values settle. When only positive μ are wanted the
 * iteration is shifted by the most negative Ritz value found so far, K⁻¹ (B + s K), so negative ones (members in
 * tension) cannot crowd out the positive.
 */
final class Eigen {
    private Eigen() {}

    record Result(double[] values, double[][] vectors) {}

    private static final int ITERATIONS = 300;
    private static final double TOLERANCE = 1e-10;

    /** Up to count of the largest μ, largest first (only positive ones when positive), with their vectors. */
    static Result solve(FrameAnalysis.Held h, UnaryOperator<double[]> b, int count, boolean positive) {
        int n = h.held.length;
        int free = 0;
        for (boolean held : h.held) { if (!held) { free++; } }
        if (count < 1) { throw new IllegalArgumentException("Ask for at least one value"); }
        if (free == 0) { return new Result(new double[0], new double[0][]); }
        int q = Math.min(free, Math.max(2 * count, count + 8));
        SplittableRandom random = new SplittableRandom(0x5eedL);
        double[][] x = new double[q][n];
        for (double[] col : x) { for (int i = 0; i < n; i++) { if (!h.held[i]) { col[i] = random.nextDouble(-1, 1); } } }
        double shift = 0;
        double[] last = null, values = new double[0];
        double[][] vectors = new double[0][];
        for (int iteration = 0; iteration < ITERATIONS; iteration++) {
            double[][] y = new double[q][];
            for (int j = 0; j < q; j++) {
                y[j] = h.solver.solve(b.apply(x[j]));
                if (shift != 0) { for (int i = 0; i < n; i++) { y[j][i] += shift * x[j][i]; } }
            }
            double[][] ky = new double[q][], by = new double[q][];
            for (int j = 0; j < q; j++) { ky[j] = h.stiffnessProduct(y[j]); by[j] = b.apply(y[j]); }
            double[][] kr = new double[q][q], br = new double[q][q];
            for (int i = 0; i < q; i++) {
                for (int j = i; j < q; j++) {
                    kr[i][j] = kr[j][i] = 0.5 * (dot(y[i], ky[j]) + dot(y[j], ky[i]));
                    br[i][j] = br[j][i] = 0.5 * (dot(y[i], by[j]) + dot(y[j], by[i]));
                }
            }
            // Kr^-1/2 on its span (columns that came out dependent are dropped)
            double[][] kv = new double[q][q];
            double[] kl = Dense.eigen(kr, kv);
            double top = 0;
            for (double v : kl) { top = Math.max(top, v); }
            if (!(top > 0)) { break; }
            int r = 0;
            double[][] t = new double[q][q];
            for (int k = 0; k < q; k++) {
                if (!(kl[k] > 1e-12 * top)) { continue; }
                double inv = 1 / Math.sqrt(kl[k]);
                for (int i = 0; i < q; i++) { t[i][r] = kv[i][k] * inv; }
                r++;
            }
            double[][] c = new double[r][r];
            for (int a = 0; a < r; a++) {
                for (int bb = 0; bb < r; bb++) {
                    double s = 0;
                    for (int i = 0; i < q; i++) { for (int j = 0; j < q; j++) { s += t[i][a] * br[i][j] * t[j][bb]; } }
                    c[a][bb] = s;
                }
            }
            for (int a = 0; a < r; a++) { for (int bb = a + 1; bb < r; bb++) { double m = 0.5 * (c[a][bb] + c[bb][a]); c[a][bb] = m; c[bb][a] = m; } }
            double[][] w = new double[r][r];
            double[] mu = Dense.eigen(c, w);
            Integer[] order = new Integer[r];
            for (int k = 0; k < r; k++) { order[k] = k; }
            Arrays.sort(order, (i, j) -> Double.compare(mu[j], mu[i]));
            double[][] next = new double[q][n];
            for (int k = 0; k < r; k++) {
                int col = order[k];
                double[] z = new double[q];
                for (int i = 0; i < q; i++) { double s = 0; for (int a = 0; a < r; a++) { s += t[i][a] * w[a][col]; } z[i] = s; }
                for (int i = 0; i < q; i++) { if (z[i] != 0) { double zi = z[i]; double[] yi = y[i]; for (int d = 0; d < n; d++) { next[k][d] += zi * yi[d]; } } }
            }
            for (int k = r; k < q; k++) { for (int i = 0; i < n; i++) { if (!h.held[i]) { next[k][i] = random.nextDouble(-1, 1); } } }
            x = next;
            double lowest = mu[order[r - 1]];
            if (positive && lowest < 0) { shift = Math.max(shift, -lowest); }
            int wanted = 0;
            double[] found = new double[Math.min(count, r)];
            for (int k = 0; k < r && wanted < found.length; k++) {
                double v = mu[order[k]];
                if (positive && !(v > 0)) { break; }
                found[wanted++] = v;
            }
            found = Arrays.copyOf(found, wanted);
            values = found;
            vectors = new double[wanted][];
            for (int k = 0; k < wanted; k++) { vectors[k] = x[k].clone(); }
            if (last != null && last.length == found.length && iteration >= 3) {
                double change = 0, size = 0;
                for (int k = 0; k < found.length; k++) { change = Math.max(change, Math.abs(found[k] - last[k])); size = Math.max(size, Math.abs(found[k])); }
                if (change <= TOLERANCE * Math.max(size, 1e-300)) { break; }
            }
            last = found;
        }
        return new Result(values, vectors);
    }

    private static double dot(double[] a, double[] b) {
        double s = 0;
        for (int i = 0; i < a.length; i++) { s += a[i] * b[i]; }
        return s;
    }

    /** The positive values only, largest first (FrameAnalysis.bucklingFactor's use). */
    static double[] largest(FrameAnalysis.Held h, UnaryOperator<double[]> b, int count, boolean positive) {
        return solve(h, b, count, positive).values();
    }
}
