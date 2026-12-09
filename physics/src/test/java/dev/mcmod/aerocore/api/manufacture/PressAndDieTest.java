package dev.mcmod.aerocore.api.manufacture;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

/** 0.47: die casting, sheet forming loads and a tandem press line's rate. */
class PressAndDieTest {
    private static final double MM = 1e-3;

    @Test void dieCastingLockingAndCycle() {
        // 0.5 m^2 projected at 60 MPa with 20 % margin: 36 MN, about 3700 t (a "giga press" class machine)
        assertEquals(36e6, Casting.lockingForceN(0.5, 60e6, 1.2), 1e-3);
        assertThrows(IllegalArgumentException.class, () -> Casting.lockingForceN(0.5, 60e6, 0.9));
        // a 4 mm wall (modulus 2 mm) in a die of 0.75 s/mm^2 freezes in 3 s on top of the machine's dry cycle
        double v = 1e-3 * 4 * MM, a = 2e-3;   // a 10 cm^2 plate 4 mm thick, both faces
        assertEquals(20 + 0.75e6 * (v / a) * (v / a), Casting.dieCycleS(v, a, 0.75e6, 20), 1e-9);
        assertEquals(23, Casting.dieCycleS(v, a, 0.75e6, 20), 1e-9);
    }

    @Test void sheetFormingLoadsFollowGroover() {
        // Groover's blanking example: a 150 mm disk from 3.2 mm steel of 310 MPa shear strength takes 467 kN
        assertEquals(467469, SheetForming.blankingForceN(Math.PI * 150 * MM, 3.2 * MM, 310e6 / SheetForming.SHEAR_SHARE), 0.001 * 467469);
        // V-bending 1 m of 2 mm steel (TS 400 MPa) over a 16 mm die: 1.33 x 400e6 x 1 x 4e-6 / 0.016 = 133 kN
        assertEquals(133e3, SheetForming.bendingForceN(SheetForming.V_BEND, 400e6, 1, 2 * MM, 16 * MM), 1e-6);
        // a 75 mm cup from a 138 mm blank, 2.4 mm at 300 MPa
        double f = SheetForming.drawingForceN(Math.PI * 75 * MM, 2.4 * MM, 300e6, 138.0 / 75);
        assertEquals(Math.PI * 75 * MM * 2.4 * MM * 300e6 * (138.0 / 75 - 0.7), f, 1e-6);
        assertThrows(IllegalArgumentException.class, () -> SheetForming.drawingForceN(0.2, 0.002, 3e8, 0.9));
    }

    @Test void aPressLineRunsAtItsSlowerLimit() {
        // presses good for 15 strokes/min, 5 m pitch, a transfer of 4 m/s and 8 m/s^2 with 1 s to pick and place, dies open half the cycle:
        // the move takes 1.75 s, 2.75 s with picking, 5.5 s of press cycle: 10.9 strokes/min
        assertEquals(60 / 5.5, PressLine.strokesPerMin(15, 5, 4, 8, 1, 0.5), 1e-9);
        // a quick transfer leaves the presses as the limit
        assertEquals(15, PressLine.strokesPerMin(15, 2, 6, 20, 0.2, 0.6), 1e-9);
        assertTrue(PressLine.strokesPerMin(15, 8, 4, 8, 1, 0.5) < PressLine.strokesPerMin(15, 5, 4, 8, 1, 0.5));
    }
}
