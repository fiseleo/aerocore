package dev.mcmod.aerocore.api.tunnel;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** 0.48's tunnelling against Bieniawski's and Barton's tables, Langefors' example, the USBM law, PIARC and CIE 88. */
class TunnelTest {
    @Test void rockMassRatingsAndClasses() {
        // a fair granite: UCS 150 MPa (12), RQD 70 (13), joints 0.5 m apart (10), slightly rough (20), damp (10), fair (−5): 60
        int rmr = RockMass.rmr(150, 70, 0.5, 20, RockMass.Groundwater.DAMP, RockMass.Orientation.FAIR);
        assertEquals(60, rmr);
        assertEquals(RockMass.RockClass.III, RockMass.rockClass(rmr));
        assertEquals(RockMass.RockClass.I, RockMass.rockClass(95));
        assertEquals(RockMass.RockClass.V, RockMass.rockClass(15));
        // Barton's example of a jointed rock: RQD 80, Jn 9, Jr 1.5, Ja 1, Jw 1, SRF 1: Q 13.3
        double q = RockMass.q(80, 9, 1.5, 1, 1, 1);
        assertEquals(13.33, q, 0.01);
        assertEquals(9 * Math.log(13.33) + 44, RockMass.rmrFromQ(q), 0.01);
        assertEquals(q, RockMass.qFromRmr(RockMass.rmrFromQ(q)), 1e-9);
        assertEquals(55, RockMass.gsi(60), 1e-12);
        // the stand-up chart: class III, 5 m, a week; class V, 1 m, half an hour; wider, quickly less
        assertEquals(7 * 24, RockMass.standUpHours(50, 5), 1e-6);
        assertEquals(0.5, RockMass.standUpHours(10, 1), 1e-9);
        assertEquals(7 * 24 / 10.0, RockMass.standUpHours(50, 6.25), 1e-6);
        assertEquals(0, RockMass.standUpHours(50, 10));
        assertTrue(RockMass.standUpHours(60, 5) > RockMass.standUpHours(50, 5));
        assertTrue(RockMass.support(RockMass.RockClass.IV).steelSetSpacingM() > 0);
        assertEquals(0, RockMass.support(RockMass.RockClass.I).boltLengthM());
    }

    @Test void blastBurdensAndVibration() {
        // Langefors: a 51 mm hole, packed 1.27 kg/L, s 1, c̄ 0.45, vertical, E/B 1.25: 2.32 m; drilled 6 m: 2.09 m practical
        double b = Blasting.maxBurdenM(51, 1.27, 1, 0.45, 1, 1.25);
        assertEquals(2.32, b, 0.005);
        assertEquals(b - 0.05 - 0.18, Blasting.practicalBurdenM(b, 6), 1e-12);
        assertEquals(1.5, Blasting.powderFactor(450, 60, 5), 1e-12);
        // the site law: 10 kg a delay at 100 m, scaled distance 31.6, 4.5 mm/s; the charge for 50 mm/s there, 200 kg
        assertEquals(4.54, Blasting.ppvMmS(100, 10), 0.01);
        assertEquals(200.7, Blasting.maxChargeKg(100, 50, Blasting.K_MM_S, Blasting.BETA), 0.1);
        assertEquals(50, Blasting.ppvMmS(100, Blasting.maxChargeKg(100, 50, Blasting.K_MM_S, Blasting.BETA)), 1e-9);
        // green concrete: weakest while it sets
        assertEquals(102, Blasting.concreteLimitMmS(1));
        assertEquals(38, Blasting.concreteLimitMmS(6));
        assertEquals(254, Blasting.concreteLimitMmS(200));
        assertEquals(12.7, Blasting.houseLimitMmS(10));
    }

    @Test void ventilationAirFlowsAndClearsSmoke() {
        // 1 g/m³ of CO at 20 °C is 859 ppm
        assertEquals(858.8, Ventilation.coPpm(1, 293.15, 101325), 0.1);
        assertEquals(0.0047, Ventilation.extinction(0.001), 1e-12);
        assertEquals(600, Ventilation.visibilityM(0.005), 1e-9);
        // a 0.9 m jet fan, 34 m/s into 5 m/s of tunnel air, η 0.85: 640 N
        assertEquals(639.6, Ventilation.jetFanThrustN(1.2, 0.636, 34, 5, 0.85), 0.1);
        Ventilation.Tube t = Ventilation.Tube.road(2000, 60, 32);
        // the fans' thrust over the section balances the losses at the steady speed
        double thrust = 8 * Ventilation.jetFanThrustN(1.2, 0.636, 34, 0, 0.85);
        double v = Ventilation.steadyMs(t, 1.2, thrust, new double[0], new double[0], 0);
        assertEquals(thrust / t.areaM2(), Ventilation.lossesPa(1.2, v, t.lengthM(), t.hydraulicDiameterM(), t.friction(), t.entry(), t.exit()), 1e-6);
        assertTrue(v > 1 && v < 10, "steady " + v);
        // stepping in time settles on it; traffic going +x pushes the air along
        double u = 0;
        for (int i = 0; i < 4000; i++) { u = Ventilation.step(t, 1.2, u, 0.5, thrust, new double[0], new double[0], 0); }
        assertEquals(v, u, 1e-6);
        double withCars = Ventilation.steadyMs(t, 1.2, thrust, new double[]{0.7, 0.7, 6}, new double[]{25, 25, 22}, 0);
        assertTrue(withCars > v);
        // smoke carried by the flow: a pulse moves downwind, the upwind portal clears
        double[] c = new double[100];
        c[10] = 1;
        double[] after = Ventilation.transport(c, 10, 60, 2, 50, null, 0);
        int peak = 0;
        for (int i = 1; i < after.length; i++) { if (after[i] > after[peak]) { peak = i; } }
        assertEquals(20, peak, 1);
        assertEquals(1, sum(after), 1e-9);
        double[] source = new double[100];
        source[50] = 10;
        double[] steady = new double[100];
        for (int i = 0; i < 200; i++) { steady = Ventilation.transport(steady, 10, 60, 2, 10, source, 0); }
        assertEquals(10 / (2 * 60.0), steady[99], 1e-6);
        assertEquals(0, steady[40], 1e-12);
        // Kennedy: 30 MW in a 60 m², 6 m high tunnel, 2.25 m/s; more downhill
        assertEquals(2.25, Ventilation.criticalVelocityMs(30e6, 6, 60, 293.15, 0), 0.01);
        assertEquals(2.48, Ventilation.criticalVelocityMs(30e6, 6, 60, 293.15, -3), 0.01);
        assertTrue(Ventilation.criticalVelocityMs(100e6, 6, 60, 293.15, 0) > Ventilation.criticalVelocityMs(30e6, 6, 60, 293.15, 0));
    }

    private static double sum(double[] a) {
        double s = 0;
        for (double x : a) { s += x; }
        return s;
    }

    @Test void lightingFallsOffAsTheEyeAdapts() {
        // 160 m stopping distance, symmetric: k 0.07; L20 4000: threshold 280 cd/m², 40 % of it at the zone's end
        assertEquals(0.07, TunnelLighting.thresholdRatio(160, false), 1e-12);
        assertEquals(0.06, TunnelLighting.thresholdRatio(160, true), 1e-12);
        double l0 = TunnelLighting.luminance(10, 2000, 160, 80, 4000, TunnelLighting.Traffic.MEDIUM, false, false);
        assertEquals(280, l0, 1e-9);
        assertEquals(0.4 * 280, TunnelLighting.luminance(160 - 1e-9, 2000, 160, 80, 4000, TunnelLighting.Traffic.MEDIUM, false, false), 1e-3);
        // the transition: L_th (1.9 + t)^−1.4, down to the interior's 6 cd/m² about 13.7 s (304 m at 80 km/h) in
        double at = 160 + 5 * 80 / 3.6;
        assertEquals(280 * Math.pow(6.9, -1.4), TunnelLighting.luminance(at, 2000, 160, 80, 4000, TunnelLighting.Traffic.MEDIUM, false, false), 1e-9);
        assertEquals(TunnelLighting.Zone.TRANSITION, TunnelLighting.zone(400, 2000, 160, 80, 4000, TunnelLighting.Traffic.MEDIUM, false));
        assertEquals(TunnelLighting.Zone.INTERIOR, TunnelLighting.zone(480, 2000, 160, 80, 4000, TunnelLighting.Traffic.MEDIUM, false));
        assertEquals(6, TunnelLighting.luminance(1000, 2000, 160, 80, 4000, TunnelLighting.Traffic.MEDIUM, false, false), 1e-12);
        // the exit five times the interior 20 m out; at night the interior all through
        assertEquals(30, TunnelLighting.luminance(1980, 2000, 160, 80, 4000, TunnelLighting.Traffic.MEDIUM, false, false), 1e-9);
        assertEquals(TunnelLighting.Zone.EXIT, TunnelLighting.zone(1900, 2000, 160, 80, 4000, TunnelLighting.Traffic.MEDIUM, false));
        assertEquals(6, TunnelLighting.luminance(10, 2000, 160, 80, 4000, TunnelLighting.Traffic.MEDIUM, false, true), 1e-12);
    }
}
