package dev.mcmod.aerocore.api.structure;

import dev.mcmod.aerocore.api.frame.FrameMaterial;
import dev.mcmod.aerocore.api.frame.Section;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** 0.48's structure checks against the standards' tables and worked examples. */
class StructureTest {
    @Test void concreteClassesFollowEurocodeTwo() {
        Grades.Concrete c = Grades.Concrete.C30_37;
        assertEquals(38e6, c.meanPa(), 1);
        assertEquals(2.9e6, c.tensilePa(), 0.01e6, "f_ctm 2.9 MPa");
        assertEquals(33e9, c.modulusPa(), 0.2e9, "E_cm 33 GPa");
        assertEquals(Grades.Concrete.C25_30, Grades.Concrete.reached(27e6));
        assertNull(Grades.Concrete.reached(10e6));
        assertEquals(355e6, Grades.Steel.S355.yieldPa(0.02));
        assertEquals(335e6, Grades.Steel.S355.yieldPa(0.05));
        assertEquals(1476e6, Grades.Strand.Y1860.jackingPa(), 1e6, "min(0.8 f_pk, 0.9 f_p0.1k)");
    }

    @Test void bucklingCurvesMatchTheTable() {
        // EN 1993-1-1 Table 6.2's values at λ̄ = 1.0 and 2.0
        assertEquals(0.7253, MemberCheck.chi(MemberCheck.Curve.A0, 1.0), 5e-4);
        assertEquals(0.6656, MemberCheck.chi(MemberCheck.Curve.A, 1.0), 5e-4);
        assertEquals(0.5970, MemberCheck.chi(MemberCheck.Curve.B, 1.0), 5e-4);
        assertEquals(0.5399, MemberCheck.chi(MemberCheck.Curve.C, 1.0), 5e-4);
        assertEquals(0.4671, MemberCheck.chi(MemberCheck.Curve.D, 1.0), 5e-4);
        assertEquals(0.2095, MemberCheck.chi(MemberCheck.Curve.B, 2.0), 5e-4);
        assertEquals(1, MemberCheck.chi(MemberCheck.Curve.D, 0.2));
    }

    @Test void aColumnsBucklingResistanceFollowsEuler() {
        Section s = Section.rectTube(0.15, 0.15, 0.008);
        FrameMaterial m = Grades.Steel.S355.frame();
        double l = 6, ncr = MemberCheck.eulerN(m.modulusPa() * s.izM4(), l);
        double lam = Math.sqrt(s.areaM2() * m.yieldPa() / ncr), chi = MemberCheck.chi(MemberCheck.Curve.A, lam);
        double nb = chi * s.areaM2() * m.yieldPa();
        MemberCheck.Result at = MemberCheck.check(s, m, l, 1, 1, 1, new MemberCheck.Forces(-nb, 0, 0, 0, 0));
        assertEquals(1, at.bucklingStrong(), 1e-9, "N_b,Rd = χ A f_y");
        assertEquals(1, at.usage(), 1e-9);
        assertEquals(1, at.chiLt(), "a tube does not tip");
        MemberCheck.Result tie = MemberCheck.check(s, m, l, 1, 1, 1, new MemberCheck.Forces(0.5 * s.areaM2() * m.yieldPa(), 0, 0, 0, 0));
        assertEquals(0.5, tie.usage(), 1e-9, "a tie: its section only");
    }

    @Test void anIBeamTipsSidewaysUnderBending() {
        Section s = Section.iBeam(0.4, 0.18, 0.0086, 0.0135);
        FrameMaterial m = Grades.Steel.S355.frame();
        MemberCheck.Result shortSpan = MemberCheck.check(s, m, 1, 1, 1, 1, new MemberCheck.Forces(0, 100e3, 0, 0, 0));
        MemberCheck.Result longSpan = MemberCheck.check(s, m, 12, 1, 1, 1, new MemberCheck.Forces(0, 100e3, 0, 0, 0));
        assertTrue(shortSpan.chiLt() > 0.95);
        assertTrue(longSpan.chiLt() < 0.5, "χ_LT " + longSpan.chiLt());
        assertTrue(longSpan.usage() > 2 * shortSpan.usage());
        double mcr = MemberCheck.criticalMomentNm(s, m, 12, 1);
        assertTrue(mcr > 50e3 && mcr < 500e3, "M_cr " + mcr);
    }

    @Test void aBeamSectionsMomentMatchesTheWorkedExample() {
        // b 300, h 500, d 450, 3 H25 (1473 mm²), C30/37, B500B: x = 133 mm, M_Rd = 254 kN m; V_Rd,c = 86 kN
        RcSection s = RcSection.singly(0.3, 0.5, 0.45, 1473e-6, Grades.Concrete.C30_37, Grades.Rebar.B500B);
        assertEquals(0.1334, s.neutralAxisM(), 0.002);
        assertEquals(254.0e3, s.momentResistanceNm(), 0.02 * 254.0e3);
        assertTrue(s.tensionSteelYields());
        assertEquals(86.4e3, s.shearResistanceN(), 0.02 * 86.4e3);
        assertEquals(Math.max(0.26 * 2.9 / 500, 0.0013) * 0.3 * 0.45, s.minimumSteelM2(), 1e-6);
        // compression steel adds a little
        RcSection doubly = new RcSection(0.3, 0.5, 0.45, 1473e-6, 402e-6, 0.05, Grades.Concrete.C30_37, Grades.Rebar.B500B);
        assertTrue(doubly.momentResistanceNm() > s.momentResistanceNm());
        // ACI 318: b 300, d 500, 1500 mm², f'c 25, f_y 420: a = 98.8 mm, M_n = 283.9 kN m
        RcSection aci = RcSection.singly(0.3, 0.55, 0.5, 1500e-6, Grades.Concrete.C25_30, Grades.Rebar.GR60);
        assertEquals(283.9e3, aci.aciNominalMomentNm(), 0.002 * 283.9e3);
        assertEquals(0.90, aci.aciPhi(), 1e-9);
        // cracking: I_e falls from I_g toward I_cr
        assertEquals(s.grossInertiaM4(), s.effectiveInertiaM4(0.5 * s.crackingMomentNm()), 1e-15);
        double ie = s.effectiveInertiaM4(200e3);
        assertTrue(ie < s.grossInertiaM4() && ie > s.crackedInertiaM4());
    }

    @Test void prestressKeepsWithinMagnelsRange() {
        double a = 0.3, zt = 0.04, zb = 0.04, p = 2e6, m0 = 100e3, ms = 400e3;
        Prestress.Limits limits = Prestress.Limits.of(Grades.Concrete.C35_45, Grades.Concrete.C50_60);
        double[] range = Prestress.eccentricityRangeM(p, 0.8, m0, ms, a, zt, zb, limits);
        assertTrue(range[0] <= range[1], "a range: " + range[0] + " .. " + range[1]);
        double e = 0.5 * (range[0] + range[1]);
        Prestress.Fibres transfer = Prestress.stresses(p, e, m0, a, zt, zb), service = Prestress.stresses(0.8 * p, e, ms, a, zt, zb);
        assertTrue(transfer.topPa() >= limits.transferTensionPa() - 1 && transfer.bottomPa() <= limits.transferCompressionPa() + 1);
        assertTrue(service.topPa() <= limits.serviceCompressionPa() + 1 && service.bottomPa() >= limits.serviceTensionPa() - 1);
        assertEquals(0.9 * 1e6, Prestress.afterFrictionN(1e6, 0.19, 0.5, 0.01, Math.log(1 / 0.9) / (0.19 * 0.01) - 50), 1);
        double r = Prestress.relaxationLossPa(0.75 * 1860e6, 1860e6, 500_000);
        assertTrue(r > 0.02 * 0.75 * 1860e6 && r < 0.08 * 0.75 * 1860e6, "a long-term relaxation of a few per cent: " + r);
    }

    @Test void aCatenaryHangsAsItsExactCurve() {
        double w = 50, span = 300, sag = 30;
        double h = Cable.catenaryHorizontalN(w, span, sag);
        assertEquals(sag, Cable.catenarySagM(w, span, h), 1e-9);
        double a = h / w;
        assertEquals(sag, a * (Math.cosh(span / (2 * a)) - 1), 1e-9);
        // shallow: the parabola
        double shallow = Cable.catenaryHorizontalN(w, span, 3);
        assertEquals(Cable.parabolicHorizontalN(w, span, 3), shallow, 1e-3 * shallow);
        assertEquals(Cable.parabolicLengthM(span, 3), Cable.catenaryLengthM(w, span, shallow), 1e-6 * span);
        assertEquals(h + w * sag, Cable.catenaryMaxN(w, span, h), 1e-9 * h);
        double ernst = Cable.ernstModulusPa(195e9, 78.5e3 * 1.25, 200, 600e6);
        assertTrue(ernst < 195e9 && ernst > 0.9 * 195e9, "a tight stay keeps most of its modulus: " + ernst);
        assertTrue(Cable.irvineLambda2(100e3, 1000, Cable.parabolicHorizontalN(100e3, 1000, 100), 1e11) > 4 * Math.PI * Math.PI);
    }

    @Test void aTrainCrossingASimpleSpan() {
        double l = 20;
        int n = 201;
        double[] x = new double[n], eta = new double[n];
        for (int i = 0; i < n; i++) { x[i] = l * i / (n - 1); eta[i] = x[i] <= l / 2 ? x[i] / 2 : (l - x[i]) / 2; }
        MovingLoads.Envelope one = MovingLoads.envelope(x, eta, List.of(new MovingLoads.Axle(0, 100e3)), 0);
        assertEquals(100e3 * l / 4, one.max(), 1e-6 * one.max(), "PL/4");
        MovingLoads.Envelope udl = MovingLoads.envelope(x, eta, List.of(), 10e3);
        assertEquals(10e3 * l * l / 8, udl.max(), 1e-6 * udl.max(), "wL²/8");
        MovingLoads.Envelope tandem = MovingLoads.envelope(x, eta, MovingLoads.lm1Tandem(0), 0);
        double exact = 2 * 300e3 / l * Math.pow(l / 2 - 1.2 / 4, 2);
        assertEquals(exact, tandem.max(), 1e-3 * exact, "two axles: (2P / L)(L / 2 - s / 4)²");
        assertEquals(3, MovingLoads.notionalLanes(10).count());
        assertEquals(2, MovingLoads.notionalLanes(5.6).count());
        assertEquals(1, MovingLoads.notionalLanes(4).count());
        assertEquals(325e3, MovingLoads.hl93Truck(4.3).stream().mapToDouble(MovingLoads.Axle::loadN).sum(), 1);
        // a continuous span's support moment line has negative parts: the least response
        double[] cont = new double[n];
        for (int i = 0; i < n; i++) { cont[i] = Math.sin(Math.PI * x[i] / 10); }
        MovingLoads.Envelope both = MovingLoads.envelope(x, cont, List.of(), 1);
        assertEquals(20 / Math.PI, both.max(), 1e-3);
        assertEquals(-20 / Math.PI, both.min(), 1e-3);
    }
}
