package dev.mcmod.aerocore.api.frame;

import java.util.ArrayList;
import java.util.List;

/**
 * A frame's natural frequencies and mode shapes (0.48) with its masses lumped at the nodes (on the three displacements;
 * the rotations carry none), on its supports: K φ = ω² M φ by subspace iteration. A bridge's first vertical mode against
 * the walking and traffic bands, a tower's sway. The supports must hold every rigid-body motion (a motion they leave
 * free is held at one node, as in a load case, which is not a free body's answer).
 */
public final class Modal {
    private Modal() {}

    /** A mode: frequency (Hz) and shape (6 per node, scaled so the masses' generalised mass φᵀ M φ is 1 kg). */
    public record Mode(double frequencyHz, double[] shape) {
        public Mode { shape = shape.clone(); }
        @Override public double[] shape() { return shape.clone(); }
    }

    /**
     * The lowest count modes, lowest first, with nodeMassesKg (kg per node: the members' share, FrameAnalysis.nodeMassesKg,
     * plus anything carried). Fewer when the frame has fewer freedoms that carry mass.
     */
    public static List<Mode> modes(Frame frame, List<FrameAnalysis.Support> supports, double[] nodeMassesKg, int count) {
        return modes(frame, new FrameAnalysis.Held(frame, supports), nodeMassesKg, count);
    }

    /**
     * The lowest count modes of a prepared frame (FrameAnalysis.prepare): its members' scales and, prepared with a preload,
     * their geometric stiffness under it. A cable structure's modes about its tensioned state (a suspension bridge's
     * cables are stiff only through their tension; unloaded they are a mechanism).
     */
    public static List<Mode> modes(FrameAnalysis.Prepared prepared, double[] nodeMassesKg, int count) {
        return modes(prepared.frame(), prepared.held(), nodeMassesKg, count);
    }

    private static List<Mode> modes(Frame frame, FrameAnalysis.Held h, double[] nodeMassesKg, int count) {
        if (nodeMassesKg.length != frame.nodeCount()) { throw new IllegalArgumentException("Masses are one per node"); }
        for (double m : nodeMassesKg) { Require.nonnegative(m, "A node's mass"); }
        double[] mass = new double[6 * frame.nodeCount()];
        for (int node = 0; node < frame.nodeCount(); node++) {
            for (int d = 0; d < 3; d++) { mass[node * 6 + d] = h.held[node * 6 + d] ? 0 : nodeMassesKg[node]; }
        }
        Eigen.Result r = Eigen.solve(h, x -> {
            double[] y = new double[x.length];
            for (int i = 0; i < x.length; i++) { y[i] = mass[i] * x[i]; }
            return y;
        }, count, true);
        List<Mode> out = new ArrayList<>(r.values().length);
        for (int k = 0; k < r.values().length; k++) {
            double mu = r.values()[k];
            double[] shape = r.vectors()[k];
            double gm = 0;
            for (int i = 0; i < shape.length; i++) { gm += mass[i] * shape[i] * shape[i]; }
            if (gm > 0) { double s = 1 / Math.sqrt(gm); for (int i = 0; i < shape.length; i++) { shape[i] *= s; } }
            out.add(new Mode(Math.sqrt(1 / mu) / (2 * Math.PI), shape));
        }
        return out;
    }

    /** The lowest natural frequency (Hz); NaN when no mode is found. */
    public static double firstFrequencyHz(Frame frame, List<FrameAnalysis.Support> supports, double[] nodeMassesKg) {
        List<Mode> m = modes(frame, supports, nodeMassesKg, 1);
        return m.isEmpty() ? Double.NaN : m.get(0).frequencyHz();
    }
}
