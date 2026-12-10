package dev.mcmod.aerocore.api.hydro;

import dev.mcmod.aerocore.api.power.PipeFlow;
import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** 0.48's hydraulics and hydropower against Chow's examples, USBR, NRCS, ESHA, Joukowsky, USACE and Froehlich. */
class HydroTest {
    @Test void manningNormalAndCriticalDepth() {
        // a 3 m concrete flume 1 m deep on 1:1000: R 0.6 m, V 1.730 m/s, Q 5.19 m³/s
        OpenChannel.Section flume = OpenChannel.Section.rectangle(3);
        assertEquals(0.6, flume.hydraulicRadiusM(1), 1e-12);
        assertEquals(1.7304, OpenChannel.velocityMs(0.013, 0.6, 0.001), 1e-4);
        double q = OpenChannel.flowM3s(flume, 1, 0.013, 0.001);
        assertEquals(5.191, q, 1e-3);
        assertEquals(1, OpenChannel.normalDepthM(flume, q, 0.013, 0.001), 1e-9);
        // Chow's example 6.2: b 20 ft, z 2, n 0.025, S 0.0016, Q 400 cfs: y_n 3.36 ft (1.024 m)
        OpenChannel.Section trapezoid = new OpenChannel.Section(6.096, 2);
        assertEquals(1.024, OpenChannel.normalDepthM(trapezoid, 11.327, 0.025, 0.0016), 0.005);
        // a rectangle's critical depth (q² / g)^⅓, the Froude number 1 there and the specific energy 1.5 y_c
        double yc = OpenChannel.criticalDepthM(flume, 6);
        assertEquals(Math.cbrt(4 / OpenChannel.G), yc, 1e-9);
        assertEquals(1, OpenChannel.froude(flume, 6, yc), 1e-9);
        assertEquals(1.5 * yc, OpenChannel.specificEnergyM(flume, 6, yc), 1e-9);
        assertTrue(OpenChannel.froude(flume, 6, 0.5 * yc) > 1 && OpenChannel.froude(flume, 6, 2 * yc) < 1);
        double ycTrap = OpenChannel.criticalDepthM(trapezoid, 11.327);
        assertEquals(1, OpenChannel.froude(trapezoid, 11.327, ycTrap), 1e-9);
    }

    @Test void weirsAndOutlets() {
        // an ogee crest at its design head: C 2.18; 10 m under 2 m passes 61.7 m³/s, more over its design head
        assertEquals(61.66, Weir.ogeeM3s(10, 2, 2), 0.01);
        assertTrue(Weir.ogeeCoefficient(2.6, 2) > Weir.OGEE_C && Weir.ogeeCoefficient(1, 2) < Weir.OGEE_C);
        assertEquals(2, Weir.ogeeHeadM(10, Weir.ogeeM3s(10, 2, 2), 2), 1e-9);
        assertEquals(19.52, Weir.effectiveLengthM(20, 2, Weir.PIER_K, Weir.ABUTMENT_K, 2), 1e-12);
        // a broad crest: (2/3)√(2g/3) = 1.705; 2 m under 0.5 m: 1.205 m³/s
        assertEquals(1.2053, Weir.broadCrestedM3s(2, 0.5, 1), 1e-4);
        // an orifice: 0.6 × 1 m² × √(2g 5 m) = 5.94 m³/s
        assertEquals(5.9417, Weir.orificeM3s(1, 5, 0.6), 1e-4);
        assertEquals(0, Weir.ogeeM3s(10, -1, 2));
    }

    @Test void reservoirStorageAndRouting() {
        // a wedge: no area at 0 m, 1000 m² at 10 m: S = 50 h²
        Reservoir r = new Reservoir(new double[]{0, 10}, new double[]{0, 1000});
        assertEquals(5000, r.capacityM3(), 1e-9);
        assertEquals(1250, r.storageAt(5), 1e-9);
        assertEquals(500, r.areaAt(5), 1e-9);
        assertEquals(5, r.levelAt(1250), 1e-9);
        assertEquals(12, r.levelAt(7000), 1e-9);   // vertical walls above the table: 2000 m³ more over 1000 m²
        // 10 m³/s into it for 100 s with nothing out: 1000 m³, √20 m
        double h = r.route(0, 10, 10, 100, lv -> 0);
        assertEquals(Math.sqrt(20), h, 1e-6);
        // an outflow 2 m³/s a metre of level settles where it passes the inflow: 5 m
        double level = 0;
        for (int i = 0; i < 2000; i++) { level = r.route(level, 10, 10, 60, lv -> 2 * lv); }
        assertEquals(5, level, 1e-6);
        // the mass balance of a flood through it: what came in is what went out and what it keeps
        double in = 0, out = 0;
        level = 2;
        double s0 = r.storageAt(level);
        for (int i = 0; i < 200; i++) {
            double i1 = 20 * Math.sin(Math.PI * i / 200.0) + 1, i2 = 20 * Math.sin(Math.PI * (i + 1) / 200.0) + 1;
            double next = r.route(level, i1, i2, 30, lv -> 2 * lv);
            in += 0.5 * (i1 + i2) * 30;
            out += 0.5 * (2 * level + 2 * next) * 30;
            level = next;
        }
        assertEquals(in - out, r.storageAt(level) - s0, 1e-6 * in);
        assertEquals(1000 * 5 / 1000.0 / 86400, Reservoir.evaporationM3s(1000, 5), 1e-15);
    }

    @Test void catchmentRunoff() {
        assertEquals(13.889, Catchment.rationalPeakM3s(0.5, 50, 2), 1e-3);
        // NRCS: 100 mm on CN 80: S 63.5 mm, I_a 12.7 mm, Q 50.5 mm; nothing until the initial abstraction is met
        assertEquals(63.5, Catchment.retentionMm(80), 1e-9);
        assertEquals(50.539, Catchment.scsRunoffMm(100, 80), 1e-3);
        assertEquals(0, Catchment.scsRunoffMm(10, 80));
        assertEquals(Catchment.scsRunoffMm(100, 80), Catchment.scsRunoffStepMm(0, 60, 80) + Catchment.scsRunoffStepMm(60, 40, 80), 1e-9);
        // Kirpich: 1 km at 1 %: 23 min
        assertEquals(23.4, Catchment.kirpichMinutes(1000, 0.01), 0.1);
        assertEquals(10 * (1 - Math.exp(-1)), Catchment.linearReservoir(0, 10, 100, 100), 1e-12);
        assertEquals(0.05, Catchment.baseFlowM3s(10, 5), 1e-12);
    }

    @Test void turbines() {
        assertEquals(8.826e6, HydroTurbine.powerW(100, 10, 0.9), 1e3);
        // 1 MW at 500 rpm under 100 m: n_s 50
        assertEquals(50, HydroTurbine.specificSpeed(500, 1000, 100), 1e-9);
        assertEquals(500, HydroTurbine.rpmFor(50, 1000, 100), 1e-9);
        assertEquals(HydroTurbine.Type.PELTON, HydroTurbine.forSpecificSpeed(20));
        assertEquals(HydroTurbine.Type.FRANCIS, HydroTurbine.forSpecificSpeed(150));
        assertEquals(HydroTurbine.Type.KAPLAN, HydroTurbine.forSpecificSpeed(600));
        assertEquals(HydroTurbine.Type.PELTON, HydroTurbine.forHead(400, 2));
        assertEquals(HydroTurbine.Type.FRANCIS, HydroTurbine.forHead(80, 10));
        assertEquals(HydroTurbine.Type.KAPLAN, HydroTurbine.forHead(10, 50));
        // the usual specific speed agrees with the type the head calls for
        for (double head : new double[]{8, 20, 60, 150, 500}) {
            HydroTurbine.Type t = HydroTurbine.forHead(head, 10);
            assertEquals(t, HydroTurbine.forSpecificSpeed(HydroTurbine.typicalSpecificSpeed(t, head)), "head " + head);
        }
        // part load: a Francis turbine falls off below half its flow, a Pelton wheel and a Kaplan hardly
        assertEquals(0.94, HydroTurbine.efficiency(HydroTurbine.Type.FRANCIS, 0.9), 1e-12);
        assertEquals(0, HydroTurbine.efficiency(HydroTurbine.Type.FRANCIS, 0.2));
        assertEquals(0.9, HydroTurbine.efficiency(HydroTurbine.Type.PELTON, 0.5), 1e-12);
        assertTrue(HydroTurbine.efficiency(HydroTurbine.Type.KAPLAN, 0.3) > HydroTurbine.efficiency(HydroTurbine.Type.FRANCIS, 0.3) + 0.2);
        assertTrue(HydroTurbine.efficiency(HydroTurbine.Type.FRANCIS, 1.2) < HydroTurbine.efficiency(HydroTurbine.Type.FRANCIS, 1.0));
        // Thoma: a Francis turbine of n_s 200: σ 0.132; under 50 m at sea level, 20 °C: the runner within 3.2 m over the tailwater
        double sigma = HydroTurbine.thomaSigma(HydroTurbine.Type.FRANCIS, 200);
        assertEquals(0.1324, sigma, 1e-4);
        assertEquals(0.2384, HydroTurbine.vapourHeadM(20), 1e-3);
        assertEquals(10.33 - 0.2384 - sigma * 50, HydroTurbine.suctionHeadM(sigma, 50, 0, 20), 1e-3);
        assertEquals(0, HydroTurbine.thomaSigma(HydroTurbine.Type.PELTON, 20));
        assertEquals(1000, HydroTurbine.synchronousRpm(1000, 50), 1e-12);
        assertEquals(500, HydroTurbine.synchronousRpm(520, 50), 1e-12);
        assertEquals(600, HydroTurbine.synchronousRpm(590, 60), 1e-12);
    }

    @Test void penstocksAndWaterHammer() {
        // Korteweg: a 1 m steel pipe with a 10 mm wall: 1037 m/s (1483 m/s in a rigid one)
        assertEquals(1036.5, Penstock.waveSpeedMs(1, 0.01, Penstock.STEEL_E_PA), 0.1);
        assertEquals(Math.sqrt(2.2e6), Penstock.waveSpeedMs(1, 1e9, Penstock.STEEL_E_PA), 1e-3);
        // Joukowsky: 2 m/s stopped at 1000 m/s: 204 m; closed over 10 s in a 500 m pipe (2L/a = 1 s): Michaud's 20.4 m
        assertEquals(203.94, Penstock.joukowskyM(1000, 2), 0.01);
        assertEquals(203.94, Penstock.surgeM(1000, 500, 2, 0.5), 0.01);
        assertEquals(20.394, Penstock.surgeM(1000, 500, 2, 10), 0.001);
        assertEquals(4.9033e7, Penstock.hoopStressPa(100, 1, 0.01), 1e3);
        assertEquals(0.01, Penstock.wallForM(100, 1, Penstock.hoopStressPa(100, 1, 0.01)), 1e-12);
        // the loss is PipeFlow's; the diameter for a loss gives that loss back
        assertEquals(PipeFlow.pressureDropPa(2, 1, 1000, Penstock.STEEL_ROUGHNESS_M, 1000, 1e-3, 0) / (1000 * Penstock.G),
                Penstock.headLossM(2, 1, 1000, Penstock.STEEL_ROUGHNESS_M, 0), 1e-12);
        double d = Penstock.diameterForLossM(2, 1000, 5, Penstock.STEEL_ROUGHNESS_M);
        assertEquals(5, Penstock.headLossM(2, d, 1000, Penstock.STEEL_ROUGHNESS_M, 0), 1e-4);
    }

    @Test void gravityDamStability() {
        // a 10 m block 5 m thick, full to its top, no tailwater, no drains, friction 45°: (W − U) / H = (120 − 25) / 50
        DamStability.Result block = DamStability.check(new DamStability.Section(10, 5, 0, 0), new DamStability.Loads(10, 0, 0, 2.5, 0, 45));
        double gw = 1000 * DamStability.G;
        assertEquals(120 * gw, block.weightN(), 1e-6);
        assertEquals(50 * gw, block.thrustN(), 1e-6);
        assertEquals(25 * gw, block.upliftN(), 1e-6);
        assertEquals(1.9, block.slidingFs(), 1e-12);
        assertEquals(1.2, block.overturningFs(), 1e-12);
        assertEquals(50 / 95.0, block.resultantFromToeM(), 1e-12);
        assertEquals(0, block.heelPa());
        assertEquals(2 * 95 * gw / (3 * 50 / 95.0), block.toePa(), 1e-6);
        assertFalse(block.safe(DamStability.Condition.USUAL));
        assertFalse(block.safe(DamStability.Condition.UNUSUAL));
        assertTrue(block.safe(DamStability.Condition.EXTREME));
        // a proper section: 30 m high, 5 m crest, downstream 0.8:1, drains half effective 3 m in: safe as usual
        DamStability.Result dam = DamStability.check(new DamStability.Section(30, 5, 0, 0.8), new DamStability.Loads(30, 0, 0.5, 3, 0, 45));
        assertEquals(29, dam.baseM(), 1e-12);
        assertEquals(1224 * gw, dam.weightN(), 1e-6);
        assertEquals(240.0 * gw, dam.upliftN(), 0.01 * gw);
        assertEquals(984 / 450.0, dam.slidingFs(), 1e-3);
        assertTrue(dam.safe(DamStability.Condition.USUAL), "eccentricity " + dam.eccentricityShare());
        assertTrue(dam.heelPa() > 0 && dam.toePa() > dam.heelPa());
        assertEquals(dam.normalN(), 0.5 * (dam.heelPa() + dam.toePa()) * dam.baseM(), 1e-6 * dam.normalN());
        // drains help; a tailwater's thrust and weight help; an overtopping pool hurts
        DamStability.Result undrained = DamStability.check(new DamStability.Section(30, 5, 0, 0.8), new DamStability.Loads(30, 0, 0, 3, 0, 45));
        assertTrue(undrained.upliftN() > dam.upliftN() && undrained.slidingFs() < dam.slidingFs());
        DamStability.Result tail = DamStability.check(new DamStability.Section(30, 5, 0, 0.8), new DamStability.Loads(30, 8, 0.5, 3, 0, 45));
        assertTrue(tail.thrustN() < dam.thrustN() && tail.waterWeightN() > 0);
        DamStability.Result over = DamStability.check(new DamStability.Section(30, 5, 0.1, 0.8), new DamStability.Loads(36, 0, 0.5, 3, 0, 45));
        assertTrue(over.slidingFs() < DamStability.check(new DamStability.Section(30, 5, 0.1, 0.8), new DamStability.Loads(30, 0, 0.5, 3, 0, 45)).slidingFs());
        // an arch: 50 m down, 100 m radius, 5 MPa: 9.8 m thick
        assertEquals(9.807, DamStability.archThicknessM(50, 100, 5e6), 1e-3);
        assertEquals(5e6, DamStability.archStressPa(50, 100, DamStability.archThicknessM(50, 100, 5e6)), 1e-6);
    }

    @Test void breaches() {
        // 1 hm³ behind a 10 m dam, overtopped: 32 m wide in 34 min; peak 621 m³/s
        assertEquals(32.01, Breach.averageWidthM(1e6, 10, Breach.Mode.OVERTOPPING), 0.01);
        assertEquals(Breach.averageWidthM(1e6, 10, Breach.Mode.OVERTOPPING) / 1.3, Breach.averageWidthM(1e6, 10, Breach.Mode.PIPING), 1e-9);
        assertEquals(2018.2, Breach.formationSeconds(1e6, 10), 0.1);
        assertEquals(621.1, Breach.peakM3s(1e6, 10), 0.2);
        assertEquals(265.5, Breach.weirFlowM3s(10, 1, 5), 0.1);
        assertEquals(0.5, Breach.progress(1009.1, 2018.2), 1e-9);
        assertEquals(1, Breach.progress(5000, 2018.2));
    }
}
