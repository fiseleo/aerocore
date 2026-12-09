package dev.mcmod.aerocore.api.frame;

import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.frame.FrameAnalysis.Behaviour;
import dev.mcmod.aerocore.api.frame.FrameAnalysis.LoadResult;
import dev.mcmod.aerocore.api.frame.FrameAnalysis.MemberLoad;
import dev.mcmod.aerocore.api.frame.FrameAnalysis.NodeLoad;
import dev.mcmod.aerocore.api.frame.FrameAnalysis.Support;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;

import static org.junit.jupiter.api.Assertions.*;

/**
 * 0.48's structure analyses on Frame: uniform member loads against the beam formulas, prepared solves, one-way members
 * and supports, second order and buckling against Euler, natural frequencies, and the Lattice against the same Frame.
 */
class StructureFrameTest {
    static final FrameMaterial STEEL = new FrameMaterial(7850, 210e9, 81e9, 355e6);
    static final Vec3d UP = new Vec3d(0, 1, 0), X = new Vec3d(1, 0, 0);

    /** A beam along x in pieces; nodes returned. */
    static int[] beam(Frame f, double l, int pieces, Section s) {
        int[] node = new int[pieces + 1];
        for (int i = 0; i <= pieces; i++) { node[i] = f.node(new Vec3d(l * i / pieces, 0, 0)); }
        for (int i = 0; i < pieces; i++) { f.member(node[i], node[i + 1], s, STEEL, UP, Frame.WELDED); }
        return node;
    }

    /** Simply held: all translations and the twist at the first node, y and z at the last. */
    static List<Support> simple(int first, int last) {
        return List.of(new Support(first, Support.FIXED, Support.FIXED, Support.FIXED, Support.FIXED, 0, 0),
                new Support(last, 0, Support.FIXED, Support.FIXED, 0, 0, 0));
    }

    @Test void aUniformLoadSagsFiveWLToTheFourthOver384EI() {
        Section s = Section.iBeam(0.4, 0.18, 0.0086, 0.0135);
        double l = 12, w = 20e3, e = STEEL.modulusPa();
        for (int pieces : new int[]{1, 2, 8}) {
            Frame f = new Frame();
            int[] node = beam(f, l, pieces, s);
            List<MemberLoad> loads = new ArrayList<>();
            for (int m = 0; m < pieces; m++) { loads.add(new MemberLoad(m, new Vec3d(0, -w, 0))); }
            LoadResult r = FrameAnalysis.loadCase(f, List.of(), loads, simple(node[0], node[pieces]), Behaviour.LINEAR);
            double moment = 0;
            for (FrameAnalysis.MemberResult mr : r.members()) { moment = Math.max(moment, FrameAnalysis.peakForces(f, mr, new Vec3d(0, -w, 0))[2]); }
            assertEquals(w * l * l / 8, moment, 1e-6 * w * l * l / 8, pieces + " pieces: wL²/8");
            double end = w * l * l * l / (24 * e * s.izM4());
            assertEquals(-end, r.rotation(node[0]).z(), 1e-6 * end, "wL³/24EI at the end");
            if (pieces % 2 == 0) {
                double sag = 5 * w * l * l * l * l / (384 * e * s.izM4());
                assertEquals(-sag, r.displacement(node[pieces / 2]).y(), 1e-6 * sag, pieces + " pieces: 5wL⁴/384EI");
            }
            double usage = w * l * l / 8 * s.outerYM() / s.izM4() / STEEL.yieldPa();
            assertEquals(usage, r.maxUsage(), 1e-6 * usage, "the peak inside the span counts");
            double up = 0;
            for (FrameAnalysis.Reaction x : r.reactions()) { up += x.forceN().y(); }
            assertEquals(w * l, up, 1e-6 * w * l, "the supports carry the load");
        }
    }

    @Test void selfWeightIsRhoAG() {
        Section s = Section.rectTube(0.2, 0.3, 0.01);
        Frame f = new Frame();
        int[] node = beam(f, 6, 3, s);
        LoadResult r = FrameAnalysis.loadCase(f, List.of(), FrameAnalysis.selfWeight(f, 9.81), simple(node[0], node[3]), Behaviour.LINEAR);
        double up = 0;
        for (FrameAnalysis.Reaction x : r.reactions()) { up += x.forceN().y(); }
        assertEquals(FrameAnalysis.massKg(f) * 9.81, up, 1e-6 * up);
    }

    @Test void aPreparedFrameAnswersAsALoadCase() {
        Section s = Section.rectTube(0.1, 0.2, 0.006);
        Frame f = new Frame();
        int[] node = beam(f, 5, 5, s);
        List<Support> held = simple(node[0], node[5]);
        FrameAnalysis.Prepared p = FrameAnalysis.prepare(f, held);
        List<NodeLoad> loads = List.of(NodeLoad.force(node[2], new Vec3d(0, -3e3, 500)));
        LoadResult a = p.solve(loads, List.of()), b = FrameAnalysis.loadCase(f, loads, held);
        for (int i = 0; i <= 5; i++) { assertEquals(0, a.displacement(node[i]).subtract(b.displacement(node[i])).length(), 1e-15); }
        assertEquals(b.maxUsage(), a.maxUsage(), 1e-12);
    }

    @Test void aTautBeamTakesALoadAsTheTensionedBeamFormula() {
        // a rod pulled to T, then a load P at mid-span: the tension's geometric stiffness adds to its bending,
        // δ = P/(2T) (L/2 - tanh(kL/2)/k), k = √(T/EI) (a beam under tension; between the string's PL/4T and PL³/48EI)
        Section rod = Section.roundTube(0.06, 0.03);
        double l = 10, t = 1e5, p = 200;
        Frame f = new Frame();
        int[] node = beam(f, l, 20, rod);
        List<Support> held = simple(node[0], node[20]);
        LoadResult pulled = FrameAnalysis.loadCase(f, List.of(NodeLoad.force(node[20], new Vec3d(t, 0, 0))), held);
        double ei = STEEL.modulusPa() * rod.izM4(), k = Math.sqrt(t / ei);
        double expected = p / (2 * t) * (l / 2 - Math.tanh(k * l / 2) / k), bent = p * l * l * l / (48 * ei);
        assertTrue(expected < p * l / (4 * t) && expected < bent, "stiffer than the string or the beam alone");
        List<NodeLoad> load = List.of(NodeLoad.force(node[10], new Vec3d(0, -p, 0)));
        double sag = -FrameAnalysis.prepare(f, held, null, pulled).solve(load, List.of()).displacement(node[10]).y();
        assertEquals(expected, sag, 0.01 * expected, "the tensioned beam");
        double slackSag = -FrameAnalysis.prepare(f, held).solve(load, List.of()).displacement(node[10]).y();
        assertEquals(bent, slackSag, 1e-6 * bent, "unloaded: its bending alone");
    }

    @Test void aTautStringVibratesAtItsTensionsFrequency() {
        // a string (no bending to speak of) pulled to T: with its mass lumped at n pieces' nodes, f = n/(πL) √(T/μ) sin(π/2n)
        // (the continuous string's √(T/μ)/2L as n grows); unloaded it is a mechanism with next to no frequency
        Section round = Section.roundTube(0.05, 0.025);
        double a = round.areaM2(), i = a * 1e-8;
        Section string = new Section(Section.Kind.CUSTOM, a, i, i, 2 * i, 0, round.outerYM(), round.outerZM(), false, round.wallM(), 0, round.outline());
        double l = 20, t = 2e5;
        int n = 40;
        Frame f = new Frame();
        int[] node = beam(f, l, n, string);
        List<Support> held = simple(node[0], node[n]);
        LoadResult pulled = FrameAnalysis.loadCase(f, List.of(NodeLoad.force(node[n], new Vec3d(t, 0, 0))), held);
        double mu = a * STEEL.densityKgM3();
        double expected = n / (Math.PI * l) * Math.sqrt(t / mu) * Math.sin(Math.PI / (2 * n));
        double got = Modal.modes(FrameAnalysis.prepare(f, held, null, pulled), FrameAnalysis.nodeMassesKg(f), 1).get(0).frequencyHz();
        assertEquals(expected, got, 0.01 * expected, "the taut string");
        double slack = Modal.firstFrequencyHz(f, held, FrameAnalysis.nodeMassesKg(f));
        assertTrue(slack < 0.05 * expected, "slack " + slack + " Hz");
    }

    @Test void aBrokenMemberCarriesNothing() {
        // a cantilever of two pieces with its root piece broken: what it held hangs on nothing and moves without bound
        Section s = Section.rectTube(0.1, 0.2, 0.006);
        Frame f = new Frame();
        int[] node = beam(f, 4, 2, s);
        List<Support> root = List.of(Support.fixed(node[0]));
        List<NodeLoad> tip = List.of(NodeLoad.force(node[2], new Vec3d(0, -1e3, 0)));
        double whole = -FrameAnalysis.prepare(f, root, null, null).solve(tip, List.of()).displacement(node[2]).y();
        double broken = -FrameAnalysis.prepare(f, root, new double[]{FrameAnalysis.SLACK, 1}, null).solve(tip, List.of()).displacement(node[2]).y();
        assertTrue(broken > 1e5 * whole, "broken " + broken + " m, whole " + whole + " m");
        assertThrows(IllegalArgumentException.class, () -> FrameAnalysis.prepare(f, root, new double[]{0, 1}, null));
    }

    @Test void aBrokenStringLosesTheTensionThatStiffenedIt() {
        // the taut string again, every piece of it broken (SLACK): its preload's geometric stiffness goes with its own,
        // so a small load at mid-span sags it without bound instead of as the taut string's PL/4T
        Section round = Section.roundTube(0.05, 0.025);
        double a = round.areaM2(), i = a * 1e-8;
        Section string = new Section(Section.Kind.CUSTOM, a, i, i, 2 * i, 0, round.outerYM(), round.outerZM(), false, round.wallM(), 0, round.outline());
        double l = 20, t = 2e5, p = 100;
        int n = 20;
        Frame f = new Frame();
        int[] node = beam(f, l, n, string);
        List<Support> held = simple(node[0], node[n]);
        LoadResult pulled = FrameAnalysis.loadCase(f, List.of(NodeLoad.force(node[n], new Vec3d(t, 0, 0))), held);
        List<NodeLoad> load = List.of(NodeLoad.force(node[n / 2], new Vec3d(0, -p, 0)));
        double taut = -FrameAnalysis.prepare(f, held, null, pulled).solve(load, List.of()).displacement(node[n / 2]).y();
        assertEquals(p * l / (4 * t), taut, 0.02 * p * l / (4 * t), "the taut string");
        double[] broken = new double[f.memberCount()];
        java.util.Arrays.fill(broken, FrameAnalysis.SLACK);
        double cut = -FrameAnalysis.prepare(f, held, broken, pulled).solve(load, List.of()).displacement(node[n / 2]).y();
        assertTrue(cut > 1e4 * taut, "broken " + cut + " m, taut " + taut + " m");
    }

    @Test void aStayGoesSlackUnderUplift() {
        Section beamSection = Section.rectTube(0.1, 0.2, 0.006), rod = Section.roundTube(0.02, 0.01);
        double l = 4, p = 2e3, e = STEEL.modulusPa();
        Frame f = new Frame();
        int root = f.node(new Vec3d(0, 0, 0)), tip = f.node(new Vec3d(l, 0, 0)), anchor = f.node(new Vec3d(0, 2, 0));
        f.member(root, tip, beamSection, STEEL, UP, Frame.WELDED);
        int stay = f.member(tip, anchor, rod, STEEL, new Vec3d(0, 0, 1), Frame.WELDED);
        List<Support> held = List.of(Support.fixed(root), Support.fixed(anchor));
        Behaviour cable = new Behaviour(Set.of(stay), Set.of(), Set.of(), false);
        LoadResult down = FrameAnalysis.loadCase(f, List.of(NodeLoad.force(tip, new Vec3d(0, -p, 0))), List.of(), held, cable);
        assertTrue(down.members().get(stay).axialN() > 0.5 * p, "the stay holds the tip in tension");
        LoadResult up = FrameAnalysis.loadCase(f, List.of(NodeLoad.force(tip, new Vec3d(0, p, 0))), List.of(), held, cable);
        double cantilever = p * l * l * l / (3 * e * beamSection.izM4());
        assertEquals(cantilever, up.displacement(tip).y(), 1e-4 * cantilever, "slack: the beam alone");
    }

    @Test void aBearingLiftsOffInsteadOfPulling() {
        Section s = Section.rectTube(0.1, 0.2, 0.006);
        double l = 6, p = 10e3, e = STEEL.modulusPa();
        Frame f = new Frame();
        int[] node = beam(f, l, 2, s);
        List<Support> held = List.of(Support.fixed(node[0]), new Support(node[2], 0, Support.FIXED, 0, 0, 0, 0));
        Behaviour seat = new Behaviour(Set.of(), Set.of(), Set.of(node[2]), false);
        LoadResult down = FrameAnalysis.loadCase(f, List.of(NodeLoad.force(node[1], new Vec3d(0, -p, 0))), List.of(), held, seat);
        double propped = 0;
        for (FrameAnalysis.Reaction r : down.reactions()) { if (r.node() == node[2]) { propped = r.forceN().y(); } }
        assertEquals(5 * p / 16, propped, 1e-9 * p, "a propped cantilever's prop takes 5P/16");
        LoadResult up = FrameAnalysis.loadCase(f, List.of(NodeLoad.force(node[1], new Vec3d(0, p, 0))), List.of(), held, seat);
        double free = p * Math.pow(l / 2, 3) / (3 * e * s.izM4()) + p * Math.pow(l / 2, 2) / (2 * e * s.izM4()) * (l / 2);
        assertEquals(free, up.displacement(node[2]).y(), 1e-9 * free, "lifted off: a cantilever");
    }

    @Test void aPinnedColumnBucklesAtEulersLoad() {
        Section s = Section.rectTube(0.1, 0.15, 0.005);
        double l = 5, e = STEEL.modulusPa();
        Frame f = new Frame();
        int[] node = beam(f, l, 10, s);
        double euler = Math.PI * Math.PI * e * Math.min(s.iyM4(), s.izM4()) / (l * l);
        double factor = FrameAnalysis.bucklingFactor(f, List.of(NodeLoad.force(node[10], new Vec3d(-1000, 0, 0))), List.of(), simple(node[0], node[10]));
        assertEquals(euler / 1000, factor, 1e-3 * euler / 1000, "π²EI/L²");
        assertEquals(Double.POSITIVE_INFINITY, FrameAnalysis.bucklingFactor(f, List.of(NodeLoad.force(node[10], new Vec3d(1000, 0, 0))), List.of(), simple(node[0], node[10])),
                "a tie does not buckle");
    }

    @Test void secondOrderAmplifiesTheSway() {
        Section s = Section.rectTube(0.1, 0.15, 0.005);
        double l = 5, e = STEEL.modulusPa();
        Frame f = new Frame();
        int[] node = beam(f, l, 10, s);
        double euler = Math.PI * Math.PI * e * s.izM4() / (l * l);
        // compression half of the in-plane Euler load (the weak axis is held by z fixed at mid-span)
        List<Support> held = new ArrayList<>(simple(node[0], node[10]));
        for (int i = 1; i < 10; i++) { held.add(new Support(node[i], 0, 0, Support.FIXED, 0, 0, 0)); }
        List<NodeLoad> loads = List.of(NodeLoad.force(node[10], new Vec3d(-euler / 2, 0, 0)), NodeLoad.force(node[5], new Vec3d(0, -100, 0)));
        LoadResult first = FrameAnalysis.loadCase(f, loads, List.of(), held, Behaviour.LINEAR);
        LoadResult second = FrameAnalysis.loadCase(f, loads, List.of(), held, Behaviour.LINEAR.withSecondOrder());
        double u = Math.PI / 2 * Math.sqrt(0.5), exact = 3 * (Math.tan(u) - u) / (u * u * u);
        assertEquals(exact, second.displacement(node[5]).y() / first.displacement(node[5]).y(), 0.01 * exact, "3 (tan u - u) / u³");
        assertThrows(IllegalStateException.class, () -> FrameAnalysis.loadCase(f,
                List.of(NodeLoad.force(node[10], new Vec3d(-1.2 * euler, 0, 0)), NodeLoad.force(node[5], new Vec3d(0, -100, 0))), List.of(), held,
                Behaviour.LINEAR.withSecondOrder()), "past buckling");
    }

    @Test void aSimpleBeamRingsAtItsFirstFrequency() {
        Section s = Section.iBeam(0.5, 0.2, 0.01, 0.016);
        double l = 20, e = STEEL.modulusPa();
        Frame f = new Frame();
        int[] node = beam(f, l, 40, s);
        double perM = s.kgPerM(STEEL);
        double exact = Math.PI / (2 * l * l) * Math.sqrt(e * s.izM4() / perM);
        List<Modal.Mode> modes = Modal.modes(f, simple(node[0], node[40]), FrameAnalysis.nodeMassesKg(f), 4);
        double vertical = Double.NaN;
        for (Modal.Mode m : modes) {
            double[] shape = m.shape();
            if (Math.abs(shape[node[20] * 6 + 1]) > 10 * Math.abs(shape[node[20] * 6 + 2])) { vertical = m.frequencyHz(); break; }
        }
        assertEquals(exact, vertical, 0.01 * exact, "(π / 2L²) sqrt(EI / m)");
        double weak = Math.PI / (2 * l * l) * Math.sqrt(e * s.iyM4() / perM);
        assertEquals(weak, modes.get(0).frequencyHz(), 0.01 * weak, "the weak axis rings first");
    }

    @Test void aLatticeMatchesTheSameFrame() {
        Section tube = Section.rectTube(0.2, 0.3, 0.01), beam = Section.iBeam(0.3, 0.15, 0.007, 0.011);
        Lattice lat = new Lattice();
        Frame f = new Frame();
        int[][] cells = {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}, {3, 1, 0}, {3, 2, 0}, {3, 3, 0}, {3, 3, 1}, {3, 3, 2}, {2, 3, 2}};
        int[] ln = new int[cells.length], fn = new int[cells.length];
        for (int i = 0; i < cells.length; i++) {
            ln[i] = lat.node(cells[i][0], cells[i][1], cells[i][2]);
            fn[i] = f.node(new Vec3d(cells[i][0], cells[i][1], cells[i][2]));
        }
        for (int i = 1; i < cells.length; i++) {
            Section s = i % 2 == 0 ? beam : tube;
            int a = i - 1, b = i;
            int dx = cells[b][0] - cells[a][0], dy = cells[b][1] - cells[a][1], dz = cells[b][2] - cells[a][2];
            if (dx + dy + dz < 0) { int t = a; a = b; b = t; }
            lat.link(ln[a], ln[b], s, STEEL);
            f.member(fn[a], fn[b], s, STEEL, dy != 0 ? X : UP, Frame.WELDED);
        }
        lat.fix(ln[0]);
        double[] loads = new double[6 * cells.length];
        int tip = cells.length - 1;
        loads[tip * 6] = 300; loads[tip * 6 + 1] = -5e3; loads[tip * 6 + 2] = 800; loads[tip * 6 + 4] = 200;
        loads[4 * 6 + 2] = -1e3;
        Lattice.Solution sol = lat.solve(loads, null, 1e-13, 5000);
        assertTrue(sol.converged(), "converged in " + sol.iterations());
        List<NodeLoad> nl = List.of(new NodeLoad(fn[tip], new Vec3d(300, -5e3, 800), new Vec3d(0, 200, 0)), NodeLoad.force(fn[4], new Vec3d(0, 0, -1e3)));
        LoadResult r = FrameAnalysis.loadCase(f, nl, List.of(Support.fixed(fn[0])));
        double size = r.displacement(fn[tip]).length();
        double[] u = sol.displacements();
        for (int i = 0; i < cells.length; i++) {
            Vec3d d = new Vec3d(u[ln[i] * 6], u[ln[i] * 6 + 1], u[ln[i] * 6 + 2]);
            assertEquals(0, d.subtract(r.displacement(fn[i])).length(), 1e-6 * size, "node " + i);
        }
        for (int li = 0; li < lat.linkCount(); li++) {
            assertEquals(r.members().get(li).usage(), lat.usage(li, u), 1e-6 * r.maxUsage(), "link " + li);
        }
        double[] root = lat.reaction(ln[0], u, loads);
        assertEquals(5e3, root[1], 1e-6 * 5e3, "the root carries the weight");
        // warm start: the same answer at once
        Lattice.Solution again = lat.solve(loads, u, 1e-10, 5000);
        assertTrue(again.iterations() <= 1);
    }

    @Test void aLatticeNamesThePiecesNothingHolds() {
        Lattice lat = new Lattice();
        Section s = Section.rectTube(0.2, 0.2, 0.01);
        int a = lat.node(0, 0, 0), b = lat.node(0, 1, 0), c = lat.node(5, 5, 5), d = lat.node(6, 5, 5);
        lat.link(a, b, s, STEEL);
        lat.link(c, d, s, STEEL);
        lat.fix(a);
        assertArrayEquals(new int[]{c, d}, lat.unsupported());
        double[] loads = new double[24];
        loads[b * 6 + 1] = -1e3; loads[c * 6 + 1] = -1e3;
        Lattice.Solution sol = lat.solve(loads, null, 1e-10, 500);
        assertTrue(sol.converged());
        assertEquals(0, sol.displacement(c, 1));
        assertThrows(IllegalStateException.class, () -> { Lattice small = new Lattice(1, 2); small.node(0, 0, 0); small.node(1, 0, 0); small.node(2, 0, 0); });
    }

    @Test void aLatticeOfAThousandNodesSolvesQuickly() {
        Lattice lat = new Lattice();
        Section s = Section.rectTube(0.3, 0.3, 0.02);
        // a 10 x 10 x 10 block of beams, held at its base
        for (int x = 0; x < 10; x++) { for (int y = 0; y < 10; y++) { for (int z = 0; z < 10; z++) { lat.node(x, y, z); } } }
        for (int x = 0; x < 10; x++) {
            for (int y = 0; y < 10; y++) {
                for (int z = 0; z < 10; z++) {
                    int n = lat.find(x, y, z);
                    if (x < 9) { lat.link(n, lat.find(x + 1, y, z), s, STEEL); }
                    if (y < 9) { lat.link(n, lat.find(x, y + 1, z), s, STEEL); }
                    if (z < 9) { lat.link(n, lat.find(x, y, z + 1), s, STEEL); }
                    if (y == 0) { lat.fix(n); }
                }
            }
        }
        double[] loads = new double[6 * lat.nodeCount()];
        for (int n = 0; n < lat.nodeCount(); n++) { loads[n * 6 + 1] = -s.kgPerM(STEEL) * 3 * 9.81; loads[n * 6] = 50; }
        long t0 = System.nanoTime();
        Lattice.Solution sol = lat.solve(loads, null, 1e-8, 4000);
        double ms = (System.nanoTime() - t0) / 1e6;
        assertTrue(sol.converged(), "converged: " + sol.iterations() + " iterations");
        assertTrue(ms < 2000, ms + " ms");
    }
}
