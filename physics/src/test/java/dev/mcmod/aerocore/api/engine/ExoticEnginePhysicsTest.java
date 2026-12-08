package dev.mcmod.aerocore.api.engine;

import dev.mcmod.aerocore.api.acoustics.PistonEngineNoise;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** 0.45 M1: unit tests for opposed-piston / articulated kinematics, two-stroke scavenging, multi-crank friction, and 24+ cyl firing sound schedules. */
class ExoticEnginePhysicsTest {

    @Test void opposedPistonPhaseLeadReducesMinimumAtMidpointAndDoublesDisplacement() {
        CrankKinematics k = new CrankKinematics(0.10, 0.12, 0.22, 1.2e-4);
        assertEquals(2 * k.displacement(), k.opposedDisplacement(0), 1e-12);
        double phase = Math.toRadians(20);
        double vdPhased = k.opposedDisplacement(phase);
        assertTrue(vdPhased < 2 * k.displacement() && vdPhased > 1.95 * k.displacement());
        double vZero = k.opposedVolume(0, phase);
        double vMid = k.opposedVolume(-phase / 2, phase);
        double vBdc = k.opposedVolume(Math.PI - phase / 2, phase);
        assertTrue(vMid <= vZero + 1e-12, "opposed volume minimum sits midway between individual TDCs");
        assertTrue(vBdc > vMid + 1.8 * k.displacement());
    }

    @Test void articulatedRodFollowsMasterAndSecondaryBanks() {
        CrankKinematics k = new CrankKinematics(0.09, 0.09, 0.16, 6e-5);
        double hTdc = k.articulatedPinHeight(Math.PI / 2, Math.PI / 2, 0.032, Math.PI / 2, 0.13);
        double hBdc = k.articulatedPinHeight(-Math.PI / 2, Math.PI / 2, 0.032, Math.PI / 2, 0.13);
        assertTrue(hTdc > hBdc + 0.06, "articulated slave piston traverses full secondary stroke: " + (hTdc - hBdc));
        assertEquals(0.0, CrankKinematics.couplingGearLossFraction(1));
        assertTrue(CrankKinematics.couplingGearLossFraction(2) > 0 && CrankKinematics.couplingGearLossFraction(3) > CrankKinematics.couplingGearLossFraction(2));
    }

    @Test void twoStrokeUniflowScavengesCleanerThanSplitSingle() {
        for (double lam : new double[]{0.4, 0.8, 1.0, 1.3, 1.8}) {
            double u = TwoStrokeScavenging.scavengingEfficiency(TwoStrokeScavenging.Mode.UNIFLOW, lam);
            double s = TwoStrokeScavenging.scavengingEfficiency(TwoStrokeScavenging.Mode.SPLIT_SINGLE, lam);
            assertTrue(u >= s && u > 0 && u <= 1.0, "uniflow >= split-single at lambda=" + lam);
            double trap = TwoStrokeScavenging.trappingEfficiency(TwoStrokeScavenging.Mode.SPLIT_SINGLE, lam);
            assertTrue(trap > 0 && trap <= 1.0);
        }
        assertEquals(1.0, TwoStrokeScavenging.fuelShortCircuitMultiplier(TwoStrokeScavenging.Mode.UNIFLOW, 1.3, true));
        assertTrue(TwoStrokeScavenging.fuelShortCircuitMultiplier(TwoStrokeScavenging.Mode.SPLIT_SINGLE, 1.2, false) > 1.0);
        assertTrue(TwoStrokeScavenging.blowerMepPa(TwoStrokeScavenging.Mode.UNIFLOW, 10, 101325)
                > TwoStrokeScavenging.blowerMepPa(TwoStrokeScavenging.Mode.SPLIT_SINGLE, 10, 101325));
    }

    @Test void twoStrokeTorqueAndCyclesAreDoubleFourStrokeAtEqualMep() {
        double vd = 0.002;
        assertEquals(2 * EngineRuntime.torqueFromMep(1e6, vd), EngineRuntime.torqueFromMep(1e6, vd, true), 1e-9);
        assertEquals(EngineRuntime.torqueFromMep(1e6, vd), EngineRuntime.torqueFromMep(1e6, vd, false), 1e-9);
        assertEquals(2 * EngineRuntime.cyclesPerSecond(6, 3000, false), EngineRuntime.cyclesPerSecond(6, 3000, true), 1e-9);
    }

    @Test void multiCrankFrictionMatchesBaselineAndZerosPortScavengedValvetrain() {
        Friction.Engine e = new Friction.Engine(0.086, 0.086, 6, 10.5, 4, 0.05, 0.02, 0.048, 0.02, 8, 24, 0.01,
                Friction.Valvetrain.DOHC_DIRECT_ACTING, true, 0.9, 0.9);
        Friction.Breakdown base = Friction.fmep(e, 4000, 101325, 101325, 1.0);
        assertEquals(base, Friction.multiCrankFmep(e, 1, false, false, 4000, 101325, 101325, 1.0));
        Friction.Breakdown h = Friction.multiCrankFmep(e, 2, false, false, 4000, 101325, 101325, 1.0);
        assertTrue(h.crankshaft() > base.crankshaft(), "dual crankshaft adds seal & phasing gear drag");
        Friction.Breakdown deltic = Friction.multiCrankFmep(e, 3, true, true, 4000, 101325, 101325, 1.0);
        assertEquals(0.0, deltic.valvetrain(), "port-scavenged Deltic has no poppet valvetrain friction");
        assertTrue(deltic.reciprocating() > base.reciprocating(), "opposed pistons increase ring/skirt friction");
    }

    @Test void highCylinderAndTwoStrokeNoiseSchedulesRunFastAndRenderCleanly() {
        double[] tdc24 = new double[24];
        int[] banks24 = new int[24];
        for (int i = 0; i < 24; i++) { tdc24[i] = (i * 30.0) % 360.0; banks24[i] = i % 4; }
        double[] f24 = PistonEngineNoise.firingAngles(tdc24);
        assertEquals(24, f24.length);
        PistonEngineNoise.Spec spec24 = new PistonEngineNoise.Spec(24, f24, banks24, 4, 36.7, 0.127, 2.5, 420, 6, 140, false, 4, 0, 0, false, 1L);
        PistonEngineNoise voice24 = new PistonEngineNoise(spec24);
        voice24.set(new PistonEngineNoise.State(3200, 0.8, 0.8, true, false, 1.0, 0));
        float[] buf = new float[512];
        voice24.render(buf, 0, buf.length);
        for (float v : buf) { assertTrue(Float.isFinite(v)); }

        double[] tdc18 = new double[18];
        int[] b18 = new int[18];
        for (int i = 0; i < 18; i++) { tdc18[i] = i * 20.0; b18[i] = i % 3; }
        double[] a2s = PistonEngineNoise.twoStrokeAngles(tdc18);
        int[] bk2s = PistonEngineNoise.twoStrokeBanks(b18);
        assertEquals(36, a2s.length);
        PistonEngineNoise.Spec specD = new PistonEngineNoise.Spec(36, a2s, bk2s, 3, 88.3, 0.13, 3.0, 360, 8, 120, true, 0, 0, 0, false, 2L);
        assertEquals(18.0 * 1500.0 / 60.0, specD.firingHz(1500), 1e-6);
        PistonEngineNoise voiceD = new PistonEngineNoise(specD);
        voiceD.set(new PistonEngineNoise.State(1500, 0.9, 0.9, true, false, 1.3, 0));
        voiceD.render(buf, 0, buf.length);
        for (float v : buf) { assertTrue(Float.isFinite(v)); }
    }

    @Test void superchargerBoostCurvesAndParasiticPowerBehavePhysically() {
        Supercharger roots = new Supercharger(Supercharger.Type.ROOTS, 2.0, 0.62, 0.94, 1.8, 0.5, 3);
        Supercharger screw = new Supercharger(Supercharger.Type.TWIN_SCREW, 2.0, 0.74, 0.95, 2.0, 0.7, 5);
        Supercharger centri = new Supercharger(Supercharger.Type.CENTRIFUGAL, 2.0, 0.78, 0.96, 2.0, 0.75, 12);
        // Low RPM: positive displacement makes strong boost immediately, centrifugal builds quadratically
        assertTrue(roots.fullLoadPressureRatio(1800, 6500) > 1.55);
        assertTrue(screw.fullLoadPressureRatio(1800, 6500) > centri.fullLoadPressureRatio(1800, 6500) + 0.4);
        assertTrue(centri.fullLoadPressureRatio(6500, 6500) > centri.fullLoadPressureRatio(3250, 6500) + 0.5);
        // Bypass opens at light throttle
        assertEquals(1.0, roots.pressureRatioAt(3000, 6500, 0.1), 1e-9);
        // Higher polytropic efficiency twin-screw runs cooler & uses less shaft power than Roots at equal boost & flow
        double pRoots = roots.parasiticPowerW(0.25, 1.7, 298, 5000);
        double pScrew = screw.parasiticPowerW(0.25, 1.7, 298, 5000);
        assertTrue(pRoots > pScrew && pScrew > 5000);
        assertTrue(roots.chargeK(1.7, 298, 298) > screw.chargeK(1.7, 298, 298));
        assertEquals(3000.0 / 60.0 * 2.0 * 3, roots.whineHz(3000), 1e-6);
    }
}
