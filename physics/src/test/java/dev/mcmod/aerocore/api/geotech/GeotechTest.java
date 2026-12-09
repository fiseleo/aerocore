package dev.mcmod.aerocore.api.geotech;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** 0.48's geotechnics against Das's tables and examples and the closed forms. */
class GeotechTest {
    static final double DEG = Math.PI / 180;

    @Test void bearingCapacityFactorsMatchTheTables() {
        // Das, Principles of Foundation Engineering, Tables 3.1 and 3.3 / 3.4
        double[] t = Foundation.factors(Foundation.Method.TERZAGHI, 20 * DEG);
        assertEquals(17.69, t[0], 0.02); assertEquals(7.44, t[1], 0.01);
        double[] m = Foundation.factors(Foundation.Method.MEYERHOF, 30 * DEG);
        assertEquals(30.14, m[0], 0.02); assertEquals(18.40, m[1], 0.01); assertEquals(15.67, m[2], 0.02);
        double[] v = Foundation.factors(Foundation.Method.VESIC, 30 * DEG);
        assertEquals(22.40, v[2], 0.02);
        assertEquals(5.14, Foundation.factors(Foundation.Method.VESIC, 0)[0], 0.01);
        assertEquals(5.7, Foundation.factors(Foundation.Method.TERZAGHI, 0)[0], 0.02, "1.5π + 1");
    }

    @Test void aSquareFootingOnSandCarriesWhatTerzaghiSays() {
        // a 2 m square footing 1 m deep in sand, φ 30°, γ 18 kN/m³, c 0
        double[] n = Foundation.factors(Foundation.Method.TERZAGHI, 30 * DEG);
        double expected = 18e3 * 1 * n[1] + 0.4 * 18e3 * 2 * n[2];
        assertEquals(expected, Foundation.ultimatePa(Foundation.Method.TERZAGHI, Foundation.Shape.RECTANGLE, 2, 2, 1, 0, 30 * DEG, 18e3), 1e-6 * expected);
        // undrained clay: q_ult ≈ 5.14 c (1 + 0.2 B/L) (1 + 0.4 D/B) + γ D by Vesic
        double clay = Foundation.ultimatePa(Foundation.Method.VESIC, Foundation.Shape.STRIP, 2, 0, 0, 50e3, 0, 18e3);
        assertEquals(5.14 * 50e3, clay, 0.01 * 5.14 * 50e3);
        // a load off centre: less
        double centred = Foundation.eccentricUltimateN(Foundation.Method.MEYERHOF, 2, 3, 1, 0, 0, 0, 30 * DEG, 18e3);
        double off = Foundation.eccentricUltimateN(Foundation.Method.MEYERHOF, 2, 3, 1, 0.3, 0, 0, 30 * DEG, 18e3);
        assertTrue(off < 0.8 * centred && off > 0);
        assertEquals(0, Foundation.eccentricUltimateN(Foundation.Method.MEYERHOF, 2, 3, 1, 1.1, 0, 0, 30 * DEG, 18e3));
        assertEquals(200e3 * 2 * (1 - 0.09) / 30e6 * 0.88, Foundation.elasticSettlementM(200e3, 2, 30e6, 0.3, Foundation.RIGID_SQUARE), 1e-12);
    }

    @Test void earthPressureFollowsRankineAndCoulomb() {
        assertEquals(1.0 / 3, EarthPressure.rankineActive(30 * DEG), 1e-12);
        assertEquals(3, EarthPressure.rankinePassive(30 * DEG), 1e-12);
        assertEquals(0.5, EarthPressure.atRest(30 * DEG), 1e-12);
        assertEquals(1.0 / 3, EarthPressure.coulombActive(30 * DEG, 0, 0, 0), 1e-12, "a smooth wall: Rankine");
        assertEquals(0.2973, EarthPressure.coulombActive(30 * DEG, 20 * DEG, 0, 0), 1e-4, "Das: φ 30°, δ 20°");
        // a 6 m wall, dry sand: ½ γ H² K at H/3
        EarthPressure.Thrust t = EarthPressure.thrust(6, 1.0 / 3, 0, 18e3, 0, 0);
        assertEquals(0.5 * 18e3 * 36 / 3, t.forcePerM(), 1e-4 * t.forcePerM());
        assertEquals(2, t.heightAboveBaseM(), 1e-3);
        // cohesion: the crack takes the top off
        double zc = EarthPressure.crackDepthM(10e3, 0, 18e3);
        assertEquals(2 * 10e3 / 18e3, zc, 1e-9);
        EarthPressure.Thrust clay = EarthPressure.thrust(6, 1, 10e3, 18e3, 0, 0);
        assertEquals(0.5 * 18e3 * Math.pow(6 - zc, 2), clay.forcePerM(), 1e-3 * clay.forcePerM());
        // water: a full water table adds γ_w H² / 2 less the soil's buoyancy
        EarthPressure.Thrust wet = EarthPressure.thrust(6, 1.0 / 3, 0, 18e3, 0, 6);
        assertEquals(0.5 * (18e3 - 9810) * 36 / 3 + 0.5 * 9810 * 36, wet.forcePerM(), 1e-4 * wet.forcePerM());
    }

    @Test void aDrySandSlopeStandsAsTheInfiniteSlope() {
        // a 2:1 slope (26.6°) of dry sand φ 35°: the critical slide is shallow, F → tan φ / tan β
        double[] xs = {0, 20, 40, 60}, ys = {0, 0, 10, 10};
        SlopeStability.Trial t = SlopeStability.criticalCircle(xs, ys, 0, 35 * DEG, 18e3, 0, 10, 60, 10, 80, 5, 100, 0.5);
        double infinite = Math.tan(35 * DEG) / 0.5;
        assertNotNull(t);
        assertTrue(t.factor() >= 0.97 * infinite && t.factor() < 1.12 * infinite, "F " + t.factor() + " against " + infinite);
        assertEquals(infinite, SlopeStability.infiniteSlope(Math.atan(0.5), 2, 0, 35 * DEG, 18e3, 0), 1e-12);
    }

    @Test void anUndrainedClaySlopeBalancesItsArcsMoment() {
        // φ = 0: Bishop is c L R / (W d) exactly; compare with the arc integrated directly
        double[] xs = {0, 10, 20, 40}, ys = {0, 0, 8, 8};
        double cx = 12, cy = 16, r = 17, c = 40e3, g = 18e3;
        SlopeStability.Trial t = SlopeStability.bishop(xs, ys, c, 0, g, 0, cx, cy, r);
        int n = 200_000;
        double from = t.fromXM(), to = t.toXM(), dx = (to - from) / n, arcLength = 0, moment = 0;
        for (int i = 0; i < n; i++) {
            double x = from + (i + 0.5) * dx;
            double yArc = cy - Math.sqrt(r * r - (x - cx) * (x - cx));
            double h = Math.max(0, SlopeStability.surface(xs, ys, x) - yArc);
            moment += g * h * dx * (x - cx);
            double slope = (x - cx) / Math.sqrt(r * r - (x - cx) * (x - cx));
            arcLength += dx * Math.sqrt(1 + slope * slope);
        }
        double exact = c * arcLength * r / Math.abs(moment);
        assertEquals(exact, t.factor(), 0.01 * exact);
        // wetter is weaker
        double[] sand = {0, 10, 20, 40};
        SlopeStability.Trial dry = SlopeStability.bishop(sand, ys, 5e3, 30 * DEG, g, 0, cx, cy, r);
        SlopeStability.Trial wet = SlopeStability.bishop(sand, ys, 5e3, 30 * DEG, g, 0.3, cx, cy, r);
        assertTrue(wet.factor() < dry.factor());
    }

    @Test void upliftFallsFromTheHeelToTheToe() {
        Seepage.Uplift u = Seepage.uplift(20, 30, 5, -1, 0);
        assertEquals(9810 * (30 + 5) / 2 * 20, u.forcePerM(), 1e-6 * u.forcePerM());
        assertEquals(20 * (30 + 2 * 5) / (3 * 35.0), u.fromHeelM(), 1e-9);
        Seepage.Uplift drained = Seepage.uplift(20, 30, 5, 3, 0.5);
        assertTrue(drained.forcePerM() < u.forcePerM() && drained.fromHeelM() < u.fromHeelM());
        Seepage.Uplift full = Seepage.uplift(20, 30, 5, 3, 1);
        assertEquals(9810 * ((30 + 5) / 2.0 * 3 + 5 * 17), full.forcePerM(), 1e-6 * full.forcePerM(), "a perfect drain: tailwater beyond it");
        assertEquals((10 + 2.0 / 3) / 2, Seepage.weightedCreep(10, 2, 2), 1e-12);
        assertFalse(Seepage.safeAgainstPiping(Seepage.Soil.FINE_SAND, 10, 30, 5));
        assertTrue(Seepage.safeAgainstPiping(Seepage.Soil.COARSE_GRAVEL, 10, 30, 5));
        assertEquals(1.0, Seepage.criticalGradient(9810), 1e-12);
    }
}
