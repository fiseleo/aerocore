package dev.mcmod.aerocore.api.weather;

import dev.mcmod.aerocore.api.Vec3d;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/** 0.45 M2 unit tests for moving storm cells, Koschmieder fog visibility, weather radar sweeps, and Dryden turbulence. */
final class StormFieldTest {
    @Test
    void stormCellMovesAlongVelocityVectorAndFollowsLifeEnvelope() {
        StormCell squall = StormCell.preset(1L, StormCell.Kind.SQUALL, 0, 0, 10, -5, 400, 0.9, 100, 600);
        assertTrue(squall.isAlive(100));
        assertTrue(squall.isAlive(400));
        assertFalse(squall.isAlive(701));
        assertEquals(3000.0, squall.centerX(400), 1e-6);
        assertEquals(-1500.0, squall.centerZ(400), 1e-6);
        assertTrue(squall.lifeFactor(400) > 0.95);
        assertTrue(squall.lifeFactor(110) < squall.lifeFactor(400));

        StormCell.Sample core = squall.sample(3000, 120, -1500, 400, 20_000);
        StormCell.Sample far = squall.sample(9000, 120, 9000, 400, 20_000);
        assertTrue(core.rainMmH() > 20, "expected heavy rain in squall core: " + core.rainMmH());
        assertTrue(core.reflectivityDbz() > 35f, "expected >35 dBZ in squall core: " + core.reflectivityDbz());
        assertTrue(core.visibilityM() < 1000, "expected reduced visibility in squall core: " + core.visibilityM());
        assertEquals(0.0, far.rainMmH(), 1e-9);
        assertEquals(20_000.0, far.visibilityM(), 1e-6);
    }

    @Test
    void supercellHasCyclonicWindsUpdraftAndSevereRadarEcho() {
        StormCell sc = StormCell.preset(2L, StormCell.Kind.SUPERCELL, 500, 500, 6, 0, 500, 1.0, 0, -1);
        assertTrue(sc.persistent());
        StormCell.Sample east = sc.sample(700, 140, 500, 0, 20_000);
        StormCell.Sample west = sc.sample(300, 140, 500, 0, 20_000);
        // Cyclonic tangential rotation flips Z wind sign on opposite sides of core
        assertTrue(east.windDeltaMps().z() > 8.0, "east side +Z tangential wind: " + east.windDeltaMps());
        assertTrue(west.windDeltaMps().z() < -8.0, "west side -Z tangential wind: " + west.windDeltaMps());
        StormCell.Sample center = sc.sample(500, 180, 500, 0, 20_000);
        assertTrue(center.verticalDeltaMps() > 5.0, "supercell updraft: " + center.verticalDeltaMps());
        assertTrue(center.reflectivityDbz() >= 48f, "supercell core dBZ: " + center.reflectivityDbz());
        assertTrue(center.swellHsBonusM() >= 3.5, "supercell swell bonus: " + center.swellHsBonusM());
        assertEquals(4, center.severity());
    }

    @Test
    void fogBankTrapsUltraLowVisibilityBelowTopY() {
        StormCell fog = StormCell.preset(3L, StormCell.Kind.FOG_BANK, 0, 0, 1, 0, 400, 1.0, 0, -1);
        StormCell.Sample ground = fog.sample(0, 70, 0, 0, 20_000);
        StormCell.Sample aloft = fog.sample(0, 500, 0, 0, 20_000);
        assertTrue(ground.visibilityM() < 120, "dense ground fog: " + ground.visibilityM());
        assertTrue(ground.rainMmH() < 1.0, "fog bank should be nearly dry");
        assertEquals(20_000.0, aloft.visibilityM(), 1e-6, "clear above fog cap");
    }

    @Test
    void radarGridAndKoschmiederVisibilityCombineCleanly() {
        StormCell sc = StormCell.preset(10L, StormCell.Kind.SUPERCELL, 600, 0, 0, 0, 300, 0.95, 0, -1);
        StormCell fog = StormCell.preset(11L, StormCell.Kind.FOG_BANK, 0, 0, 0, 0, 300, 0.9, 0, -1);
        StormField field = new StormField(List.of(sc, fog));
        float[] grid = field.radarGrid(0, 0, 100, 0.0, 1000, 15, 15, true, 0);
        float maxDbz = 0f;
        for (float v : grid) { if (v > maxDbz) { maxDbz = v; } }
        assertTrue(maxDbz > 45f, "radar should see supercell straight ahead: " + maxDbz);
        assertNotEquals(0, StormField.radarColorArgb(maxDbz));
        assertNotEquals(0, StormField.radarColorArgb(-5f));
        assertEquals(0, StormField.radarColorArgb(5f));
    }

    @Test
    void turbulenceCrosswindAndThunderDelayBehavePhysically() {
        AtmosphericTurbulence.Gust calm = AtmosphericTurbulence.sample(7L, 10, 80, 20, 1.0, 20, 0, 0);
        assertEquals(0.0, calm.velocityMps().length(), 1e-9);
        AtmosphericTurbulence.Gust rough = AtmosphericTurbulence.sample(7L, 10, 80, 20, 1.0, 40, 18, 7.0);
        assertTrue(rough.velocityMps().length() > 0.5 && Double.isFinite(rough.velocityMps().length()));

        // Wind blowing toward -X when flying +X is pure headwind
        var head = AtmosphericTurbulence.decompose(new Vec3d(-12, 0, 0), 0.0);
        assertEquals(12.0, head.headwindMps(), 1e-9);
        assertEquals(0.0, head.crosswindMps(), 1e-9);

        // 1 km away at 288 K ~ 2.94 s thunder delay
        double delay = AtmosphericTurbulence.thunderDelaySeconds(1000, 288.15);
        assertTrue(delay > 2.8 && delay < 3.1, "thunder delay: " + delay);
    }
}
