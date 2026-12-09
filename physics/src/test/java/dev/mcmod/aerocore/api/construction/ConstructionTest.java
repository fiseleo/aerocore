package dev.mcmod.aerocore.api.construction;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

/** 0.48's construction materials: Bond's crushing energy, Bogue's clinker, ACI 211.1's mix design. */
class ConstructionTest {
    @Test void bondsLawGivesTheGrindingEnergy() {
        // limestone from F80 10 mm to P80 75 µm: 10 x 11.61 (1/√75 - 1/√10000) = 12.25 kWh/t
        assertEquals(12.25, Crushing.energyKwhPerT(Crushing.Rock.LIMESTONE.workIndexKwhPerT, 10_000, 75), 0.01);
        assertEquals(12.25 * 3600 * 10, Crushing.powerW(Crushing.Rock.LIMESTONE, 10_000, 75, 10), 400);
        assertEquals(0.8, Crushing.passing(5000, 5000, 0.7), 1e-12);
        double[] s = Crushing.split(new double[]{75, 4750, 20_000}, 5000, 0.7);
        double sum = 0;
        for (double v : s) { sum += v; assertTrue(v >= 0); }
        assertEquals(1, sum, 1e-12);
        assertThrows(IllegalArgumentException.class, () -> Crushing.energyKwhPerT(10, 100, 200));
    }

    @Test void boguesPhasesOfATypicalClinker() {
        CementKiln.Oxides o = new CementKiln.Oxides(65.6, 21.5, 5.2, 2.8, 1.5, 0);
        double[] p = o.bogue();
        assertEquals(64.72, p[0], 0.05, "C₃S");
        assertEquals(12.81, p[1], 0.05, "C₂S");
        assertEquals(9.04, p[2], 0.05, "C₃A");
        assertEquals(8.52, p[3], 0.05, "C₄AF");
        assertEquals(0.961, o.limeSaturation(), 0.001);
        assertEquals(2.69, o.silicaModulus(), 0.01);
        assertEquals(1.86, o.aluminaModulus(), 0.01);
        double q = o.hydrationHeatJPerKg();
        assertTrue(q > 400e3 && q < 520e3, "about 450 kJ/kg: " + q);
        assertEquals(0.5312, o.processCo2(), 0.002, "about half a tonne of CO₂ per tonne of clinker");
        assertEquals(1.55, CementKiln.mealPerClinker(), 0.01);
        assertEquals(3.2e9, CementKiln.fuelJ(CementKiln.Process.PRECALCINER, 1000), 1);
    }

    @Test void abramsFitsTheAciTable() {
        double[][] plain = {{0.42, 40}, {0.47, 35}, {0.54, 30}, {0.61, 25}, {0.69, 20}, {0.79, 15}};
        for (double[] row : plain) { assertEquals(row[1] * 1e6, MixDesign.strengthPa(row[0], false), 1.2e6, "w/c " + row[0]); }
        double[][] air = {{0.39, 35}, {0.45, 30}, {0.52, 25}, {0.60, 20}, {0.70, 15}};
        for (double[] row : air) { assertEquals(row[1] * 1e6, MixDesign.strengthPa(row[0], true), 1.2e6, "air, w/c " + row[0]); }
        assertEquals(0.5, MixDesign.waterCementRatio(MixDesign.strengthPa(0.5, false), false), 1e-12);
    }

    @Test void aMixDesignedByAbsoluteVolumes() {
        // 30 MPa, 75–100 mm slump, 19 mm stone, no air, sand FM 2.6, stone rodded at 1600 kg/m³
        MixDesign.Mix m = MixDesign.design(30e6, 87.5, 19, false, 2.6, 1600, 2.64, 2.68);
        assertEquals(205, m.waterKg(), 1e-9, "Table 6.3.3");
        assertEquals(0.64 * 1600, m.coarseKg(), 1e-9, "Table 6.3.6");
        assertEquals(0.02, m.airShare(), 1e-12);
        assertEquals(30e6, m.strengthPa(), 1);
        double volume = m.waterKg() / 1000 + m.cementKg() / 3150 + m.sandKg() / 2640 + m.coarseKg() / 2680 + m.airShare();
        assertEquals(1, volume, 1e-12, "a cubic metre");
        assertTrue(m.cementKg() > 350 && m.cementKg() < 420, "cement " + m.cementKg());
        assertTrue(m.densityKgM3() > 2300 && m.densityKgM3() < 2450, "density " + m.densityKgM3());
        // the same batch read back
        MixDesign.Mix back = MixDesign.of(m.waterKg() * 2, m.cementKg() * 2, m.sandKg() * 2, m.coarseKg() * 2, 19, false, 2.64, 2.68);
        assertEquals(m.strengthPa(), back.strengthPa(), 1e-3);
        assertEquals(87.5, back.slumpMm(), 1e-9);
        assertEquals(m.cementKg(), back.cementKg(), 1e-9);
        // more water: weaker and wetter
        MixDesign.Mix wet = MixDesign.of(m.waterKg() + 20, m.cementKg(), m.sandKg(), m.coarseKg(), 19, false, 2.64, 2.68);
        assertTrue(wet.strengthPa() < m.strengthPa() && wet.slumpMm() > 87.5);
        double rise = m.adiabaticRiseK(450e3);
        assertTrue(rise > 50 && rise < 90, "a few tens of kelvin: " + rise);
        assertEquals(0, MixDesign.slumpMm(150, 19, false), 1e-12, "a dry mix stands");
    }
}
