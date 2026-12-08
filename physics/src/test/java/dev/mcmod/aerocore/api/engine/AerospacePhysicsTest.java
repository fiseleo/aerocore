package dev.mcmod.aerocore.api.engine;

import dev.mcmod.aerocore.api.Atmosphere;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.vehicle.TetherForce;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** 0.45 M4/M7 physics tests: upper atmosphere up to 120 km, liquid rocket nozzles, reentry heating, and tether ropes. */
final class AerospacePhysicsTest {
    @Test
    void upperAtmosphereIsContinuousAndMonotonicInPressureTo120Km() {
        double prevP = Double.POSITIVE_INFINITY;
        for (int alt = 0; alt <= 120_000; alt += 5_000) {
            Atmosphere.Sample s = Atmosphere.atAltitude(alt, Vec3d.ZERO);
            assertTrue(Double.isFinite(s.pressurePa()) && s.pressurePa() > 0, "pressure at " + alt);
            assertTrue(s.pressurePa() < prevP, "pressure should drop monotonically at " + alt);
            assertTrue(s.fluid().densityKgPerM3() > 0 && Double.isFinite(s.fluid().densityKgPerM3()));
            prevP = s.pressurePa();
        }
        // Continuity across 32 km boundary (exact pre-0.45 match below 32 km)
        assertEquals(Atmosphere.atAltitude(32_000 - 1e-4, Vec3d.ZERO).pressurePa(),
                Atmosphere.atAltitude(32_000 + 1e-4, Vec3d.ZERO).pressurePa(), 0.05);
        // Near-vacuum above Kármán line (100 km < 1 Pa)
        assertTrue(Atmosphere.atAltitude(100_000, Vec3d.ZERO).pressurePa() < 1.0);
        // Gravity decreases slightly with altitude
        assertTrue(Atmosphere.gravityAt(100_000) < Atmosphere.GRAVITY_MPS2);
        assertEquals(100_000.0, Atmosphere.gameAltitudeToGeoM(2400.0, 2400.0), 1.0);
        assertEquals(0.0, Atmosphere.spaceSkyFactor(200, 1200, 2400), 1e-9);
        assertEquals(1.0, Atmosphere.spaceSkyFactor(2400, 1200, 2400), 1e-9);
    }

    @Test
    void liquidRocketVacuumPerformanceExceedsSeaLevelAndHydroloxBeatsKeroloxIsp() {
        LiquidRocket kerolox = new LiquidRocket(LiquidRocket.Propellant.LOX_RP1, 9.7e6, 0.055, 16.0, 0.96, 0.35);
        LiquidRocket hydrolox = new LiquidRocket(LiquidRocket.Propellant.LOX_LH2, 10.0e6, 0.055, 45.0, 0.97, 0.40);
        LiquidRocket.Output sl = kerolox.evaluate(1.0, 101_325);
        LiquidRocket.Output vac = kerolox.evaluate(1.0, 0);
        assertTrue(vac.thrustN() > sl.thrustN(), "vac thrust > SL thrust");
        assertTrue(vac.ispS() > sl.ispS(), "vac Isp > SL Isp");
        assertTrue(vac.ispS() > 280 && vac.ispS() < 360, "Kerolox vac Isp realistic: " + vac.ispS());
        assertTrue(vac.expansionFactor() > sl.expansionFactor(), "plume blooms in vacuum");
        assertTrue(hydrolox.vacuumIspS() > kerolox.vacuumIspS() + 80, "Hydrolox Isp >> Kerolox Isp");
        assertEquals(0.0, kerolox.evaluate(0.0, 101_325).thrustN(), 1e-9);
    }

    @Test
    void reentryHeatScalesWithVelocityCubedAndTriggersPlasmaAndAblation() {
        ReentryHeat.Sample slow = ReentryHeat.evaluate(0.01, 200, 1.5, 0.85, 300, 1200, 1.0);
        ReentryHeat.Sample hypersonic = ReentryHeat.evaluate(0.005, 4500, 1.2, 0.85, 1800, 1100, 1.0);
        assertEquals(0f, slow.plasmaIntensity(), 1e-6f);
        assertTrue(hypersonic.heatFluxWPerM2() > 500_000, "severe hypersonic flux: " + hypersonic.heatFluxWPerM2());
        assertTrue(hypersonic.plasmaIntensity() > 0.8f);
        assertTrue(hypersonic.radioBlackout());
        assertTrue(hypersonic.ablationRateKgPerM2S() > 0);
    }

    @Test
    void tetherForceIsTensionOnlyAndCapsAndSnapsCleanly() {
        TetherForce.Result slack = TetherForce.solve(Vec3d.ZERO, Vec3d.ZERO, new Vec3d(4, 0, 0), Vec3d.ZERO,
                10.0, 50_000, 2_000, 80_000, 120_000);
        assertTrue(slack.slack());
        assertEquals(0.0, slack.tensionN(), 1e-9);

        TetherForce.Result taut = TetherForce.solve(Vec3d.ZERO, Vec3d.ZERO, new Vec3d(11, 0, 0), Vec3d.ZERO,
                10.0, 20_000, 1_000, 80_000, 120_000);
        assertFalse(taut.slack());
        assertFalse(taut.snapped());
        assertEquals(20_000.0, taut.tensionN(), 1e-6);
        assertTrue(taut.forceOnA().x() > 0, "pulls A toward B (+X)");

        TetherForce.Result snap = TetherForce.solve(Vec3d.ZERO, Vec3d.ZERO, new Vec3d(20, 0, 0), Vec3d.ZERO,
                10.0, 20_000, 1_000, 80_000, 120_000);
        assertTrue(snap.snapped());
    }
}
