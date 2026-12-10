package dev.mcmod.aerocore.api.road;

import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** 0.48's road design against Abramowitz and Stegun's tables, AASHTO's examples, Webster's formula and EN 1317's tests. */
class RoadTest {
    @Test void fresnelIntegralsMatchTheTables() {
        // Abramowitz and Stegun Table 7.7 / DLMF 7.2 (to more places, as SciPy gives them)
        double[] one = Fresnel.cs(1);
        assertEquals(0.779893400376823, one[0], 1e-10);
        assertEquals(0.4382591473903547, one[1], 1e-10);
        double[] two = Fresnel.cs(2);
        assertEquals(0.48825340607534073, two[0], 1e-10);
        assertEquals(0.34341567836369824, two[1], 1e-10);
        double[] five = Fresnel.cs(5);
        assertEquals(0.5636311887040122, five[0], 1e-10);
        assertEquals(0.49919138191711687, five[1], 1e-10);
        double[] neg = Fresnel.cs(-0.5);
        assertEquals(-0.4923442258714464, neg[0], 1e-10);
        assertEquals(-0.06473243285999929, neg[1], 1e-10);
        // either side of the switch from the series to the continued fraction, against a quadrature
        for (double x : new double[]{1.4999, 1.5001, 3.3}) {
            double[] f = Fresnel.cs(x), q = quadrature(x);
            assertEquals(q[0], f[0], 1e-12, "C(" + x + ")");
            assertEquals(q[1], f[1], 1e-12, "S(" + x + ")");
        }
        assertEquals(0.5, Fresnel.cs(1e4)[0], 1e-4);
    }

    private static double[] quadrature(double x) {
        int n = 200000;
        double h = x / n, c = 0, s = 0;
        for (int i = 0; i <= n; i++) {
            double t = i * h, w = i == 0 || i == n ? 1 : (i % 2 == 1 ? 4 : 2);
            c += w * Math.cos(Math.PI * t * t / 2);
            s += w * Math.sin(Math.PI * t * t / 2);
        }
        return new double[]{c * h / 3, s * h / 3};
    }

    @Test void linesArcsAndSpiralsLandWhereTheyShould() {
        Alignment.Point o = new Alignment.Point(0, 0, 0);
        Alignment.Point line = Alignment.along(o, Alignment.Element.line(100), 100);
        assertEquals(100, line.x(), 1e-12);
        assertEquals(0, line.y(), 1e-12);
        // a quarter circle of 100 m to the left
        Alignment.Point arc = Alignment.along(o, Alignment.Element.arc(Math.PI * 50, 100), Math.PI * 50);
        assertEquals(100, arc.x(), 1e-9);
        assertEquals(100, arc.y(), 1e-9);
        assertEquals(Math.PI / 2, arc.heading(), 1e-12);
        // spirals against a numerical integration of their headings: one from a straight, a compound one to the right
        for (Alignment.Element e : List.of(Alignment.Element.spiral(80, Double.POSITIVE_INFINITY, 200),
                Alignment.Element.spiral(120, -400, -150), Alignment.Element.spiral(60, 300, Double.POSITIVE_INFINITY))) {
            Alignment.Point start = new Alignment.Point(12, -7, 0.4);
            Alignment.Point p = Alignment.along(start, e, e.lengthM());
            double[] q = integrate(start, e);
            assertEquals(q[0], p.x(), 1e-7, e.toString());
            assertEquals(q[1], p.y(), 1e-7, e.toString());
            assertEquals(start.heading() + e.turn(e.lengthM()), p.heading(), 1e-12);
        }
        // a spiral from a straight of A = √(R L): its turn θ = L / 2R, its end by the series x = L (1 − θ²/10 + θ⁴/216),
        // y = L (θ/3 − θ³/42 + θ⁵/1320)
        Alignment.Element s = Alignment.Element.spiral(80, Double.POSITIVE_INFINITY, 200);
        assertEquals(Math.sqrt(200 * 80), s.parameter(), 1e-9);
        double th = 80.0 / 400;
        assertEquals(th, s.turn(80), 1e-12);
        assertEquals(80 * (1 - th * th / 10 + Math.pow(th, 4) / 216), Alignment.along(o, s, 80).x(), 1e-5);
        assertEquals(80 * (th / 3 - Math.pow(th, 3) / 42 + Math.pow(th, 5) / 1320), Alignment.along(o, s, 80).y(), 1e-6);
    }

    private static double[] integrate(Alignment.Point start, Alignment.Element e) {
        int n = 200000;
        double h = e.lengthM() / n, x = 0, y = 0;
        for (int i = 0; i <= n; i++) {
            double t = i * h, w = i == 0 || i == n ? 1 : (i % 2 == 1 ? 4 : 2), a = start.heading() + e.turn(t);
            x += w * Math.cos(a);
            y += w * Math.sin(a);
        }
        return new double[]{start.x() + x * h / 3, start.y() + y * h / 3};
    }

    @Test void aSpiralledCurveTurnsByItsDeflectionAndProjectsBack() {
        List<Alignment.Element> els = new ArrayList<>();
        els.add(Alignment.Element.line(100));
        els.addAll(Alignment.spiralledCurve(-250, 60, Math.toRadians(40)));
        els.add(Alignment.Element.line(150));
        Alignment a = new Alignment(new Alignment.Point(0, 0, 0), els);
        assertEquals(-Math.toRadians(40), a.at(a.lengthM()).heading(), 1e-12);
        assertEquals(100 + 60 + (Math.toRadians(40) - 60.0 / 250) * 250 + 60 + 150, a.lengthM(), 1e-9);
        // continuous at every joint
        for (int i = 1; i < a.elements().size(); i++) {
            double st = a.startOf(i);
            Alignment.Point before = a.at(st - 1e-7), after = a.at(st + 1e-7);
            assertEquals(before.x(), after.x(), 1e-6);
            assertEquals(before.y(), after.y(), 1e-6);
        }
        assertEquals(-1.0 / 250, a.curvature(100 + 60 + 10), 1e-12);
        Alignment.Point p = a.offset(187.3, 3.5);
        double[] back = a.project(p.x(), p.y());
        assertEquals(187.3, back[0], 1e-6);
        assertEquals(3.5, back[1], 1e-6);
    }

    @Test void aVerticalCurveIsTheParabolaThroughItsGrades() {
        Alignment.Profile pr = new Alignment.Profile(List.of(new Alignment.Pvi(0, 100, 0), new Alignment.Pvi(200, 104, 120), new Alignment.Pvi(400, 100, 0)));
        assertArrayEquals(new double[]{0.02, -0.02}, pr.grades(), 1e-15);
        // the middle ordinate A L / 800 below the PVI, the crest at its middle
        assertEquals(104 - 4 * 120 / 800.0, pr.elevation(200), 1e-12);
        assertEquals(0, pr.grade(200), 1e-15);
        assertArrayEquals(new double[]{200, 103.4}, pr.turningPoint(1), 1e-12);
        assertEquals(100 + 0.02 * 140, pr.elevation(140), 1e-12);
        assertEquals(0.02, pr.grade(139.9), 1e-15);
        assertEquals(98, pr.elevation(500), 1e-12);
        assertThrows(IllegalArgumentException.class, () -> new Alignment.Profile(List.of(new Alignment.Pvi(0, 0, 0), new Alignment.Pvi(50, 1, 120), new Alignment.Pvi(100, 0, 0))));
    }

    @Test void theGreenBooksControlsComeOut() {
        // AASHTO 2018 Table 3-1: 100 km/h, 184.2 m computed; 50 km/h, 63.4 m
        assertEquals(184.2, GeometricDesign.stoppingSightDistanceM(100), 0.1);
        assertEquals(63.4, GeometricDesign.stoppingSightDistanceM(50), 0.1);
        assertTrue(GeometricDesign.stoppingSightDistanceM(100, -0.06) > GeometricDesign.stoppingSightDistanceM(100, 0.06));
        // 100 km/h, e 8 %: 394 m; the design K values for 185 m of sight: crest 52, sag 45
        assertEquals(393.7, GeometricDesign.minimumRadiusM(100, 0.08), 0.1);
        assertEquals(100, GeometricDesign.designSpeedKmh(GeometricDesign.minimumRadiusM(100, 0.08), 0.08), 0.01);
        assertEquals(52.0, GeometricDesign.crestK(185), 0.05);
        assertEquals(44.6, GeometricDesign.sagK(185), 0.05);
        assertEquals(52.0 * 4, GeometricDesign.crestLengthM(185, 4), 0.2);
        // one 3.6 m lane rotated at 6 % for 100 km/h: 49 m of runoff
        assertEquals(49.1, GeometricDesign.runoffLengthM(3.6, 1, 0.06, 100), 0.05);
    }

    @Test void pavementsFollowTheAashto93Examples() {
        double zr = Pavement.reliabilityDeviate(0.95);
        assertEquals(-1.645, zr, 0.001);
        // the Guide's flexible example: 5 million ESALs, 95 %, S0 0.35, M_R 5000 psi, ΔPSI 1.9: SN 5.0
        double sn = Pavement.structuralNumber(5e6, zr, 0.35, 1.9, 5000 / Pavement.PSI_PER_MPA);
        assertEquals(5.0, sn, 0.1);
        assertEquals(Math.log10(5e6), Pavement.flexibleLogEsals(sn, zr, 0.35, 1.9, 5000 / Pavement.PSI_PER_MPA), 1e-9);
        // its rigid example: k 72 pci, E_c 5e6 psi, S'c 650 psi, J 3.2, C_d 1, S0 0.29, ΔPSI 1.7: about a 10 inch slab
        double d = Pavement.slabThicknessMm(5.1e6, zr, 0.29, 1.7, 2.5, 650 / Pavement.PSI_PER_MPA, 5e6 / Pavement.PSI_PER_MPA, 3.2, 1.0,
                72 / (Pavement.PSI_PER_MPA * 0.0254));
        assertEquals(10 * 25.4, d, 0.4 * 25.4);
        // worn by its own design traffic at 50 %: the design's loss once Z_R is taken out
        double sn50 = Pavement.structuralNumber(5e6, 0, 0.35, 1.9, 5000 / Pavement.PSI_PER_MPA);
        assertEquals(1.9, Pavement.flexibleServiceabilityLoss(5e6, sn50, 5000 / Pavement.PSI_PER_MPA), 1e-6);
        assertTrue(Pavement.flexibleServiceabilityLoss(1e6, sn50, 5000 / Pavement.PSI_PER_MPA) < 1.9);
        // layers: 100 mm asphalt, 250 mm base, 300 mm subbase
        assertEquals((0.44 * 100 + 0.14 * 250 + 0.11 * 300) / 25.4, Pavement.structuralNumber(new double[]{0.44, 0.14, 0.11}, new double[]{100, 250, 300}, null), 1e-12);
        // the fourth power: twice the standard axle does sixteen times the harm
        assertEquals(16, Pavement.esals(160e3, Pavement.Axle.SINGLE), 1e-12);
        assertEquals(1, Pavement.esals(Pavement.TANDEM_N, Pavement.Axle.TANDEM), 1e-12);
    }

    @Test void earthworkVolumesAndTheMassHaul() {
        // a frustum of 10 to 20 m squares, 10 m long: the prismoidal formula is exact, the average end area over
        assertEquals(10.0 / 3 * (100 + 400 + 200), CutFill.prismoidalM3(100, 225, 400, 10), 1e-9);
        assertEquals(2500, CutFill.averageEndAreaM3(100, 400, 10), 1e-12);
        assertEquals(2 * (12 + 1.5 * 2), CutFill.levelSectionM2(12, -2, 1.5), 1e-12);
        CutFill.Earthwork w = CutFill.earthwork(new double[]{0, 20, 40, 60}, new double[]{30, 20, 0, 0}, new double[]{0, 0, 10, 30}, 1.2);
        assertEquals(20 * 25 + 20 * 10, w.cutM3(), 1e-9);
        assertEquals(20 * 5 + 20 * 20, w.fillM3(), 1e-9);
        assertEquals(700 - 1.2 * 500, w.massOrdinates()[3], 1e-9);
    }

    @Test void webstersCycleAndDelay() {
        assertEquals((1.5 * 12 + 5) / (1 - 0.55), TrafficSignal.optimumCycleS(12, new double[]{0.3, 0.25}), 1e-12);
        assertEquals(TrafficSignal.MAX_CYCLE_S, TrafficSignal.optimumCycleS(12, new double[]{0.6, 0.5}));
        double[] g = TrafficSignal.greensS(60, 10, new double[]{0.3, 0.2});
        assertArrayEquals(new double[]{30, 20}, g, 1e-12);
        // c 60 s, g 30 s, 720 vehicles an hour against a saturation flow of 1800: x 0.8, 17.77 s
        assertEquals(17.774, TrafficSignal.delayS(60, 30, 0.2, 0.5), 0.001);
        assertEquals(Double.POSITIVE_INFINITY, TrafficSignal.delayS(60, 30, 0.25, 0.5));
        assertEquals(1 + (50 / 3.6) / 6, TrafficSignal.yellowS(50, 0), 1e-12);
    }

    @Test void barriersContainTheirTestImpacts() {
        // EN 1317-2: TB31 (1.5 t, 80 km/h, 20°) 43.3 kJ, TB81 (38 t, 65 km/h, 20°) 724.6 kJ
        assertEquals(43.3e3, Barrier.Level.N1.containmentJ(), 0.1e3);
        assertEquals(724.6e3, Barrier.Level.H4B.containmentJ(), 0.5e3);
        assertEquals(127e3, Barrier.Level.H1.containmentJ(), 1e3);
        assertEquals(1, Barrier.usage(Barrier.Level.N2, 1500, 110 / 3.6, Math.toRadians(20)), 1e-12);
        assertEquals(3, Barrier.workingWidthClass(0.9));
        assertEquals(9, Barrier.workingWidthClass(4));
        // a steady 9 g sideways is ASI 1 (class A); 12 g forward with it, √2
        int n = 200;
        double[] zero = new double[n], side = new double[n], fwd = new double[n];
        java.util.Arrays.fill(side, 9 * 9.80665);
        java.util.Arrays.fill(fwd, 12 * 9.80665);
        assertEquals(1, Barrier.asi(zero, side, zero, 0.001), 1e-12);
        assertEquals('A', Barrier.severityClass(Barrier.asi(zero, side, zero, 0.001)));
        assertEquals(Math.sqrt(2), Barrier.asi(fwd, side, zero, 0.001), 1e-12);
        // a 10 ms spike of 30 g averages to 6 g over 50 ms
        double[] spike = new double[n];
        for (int i = 100; i < 110; i++) { spike[i] = 30 * 9.80665; }
        assertEquals(6.0 / 9, Barrier.asi(zero, spike, zero, 0.001), 1e-9);
    }
}
