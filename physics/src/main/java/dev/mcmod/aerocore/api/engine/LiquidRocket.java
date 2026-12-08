package dev.mcmod.aerocore.api.engine;

import dev.mcmod.aerocore.api.Atmosphere;

import java.util.Objects;

/**
 * 0.45 M7: Bipropellant liquid rocket engine with De Laval supersonic nozzle altitude compensation.
 * Computes exact thrust {@code F = mdot * Ve + (Pe - Pa) * Ae}, specific impulse (SL -> Vac),
 * mass flow, and propellant mixture split for LOX/RP-1, LOX/LH2, and LOX/LCH4.
 */
public record LiquidRocket(Propellant propellant, double chamberPressurePa, double throatAreaM2,
                           double expansionRatio, double combustionEfficiency, double minThrottle) {

    /** Common orbital bipropellant combinations with characteristic exhaust velocity c*, gamma, and O/F ratio. */
    public enum Propellant {
        /** Kerolox (Merlin / F-1 / RD-180): dense, high thrust-to-weight, bright golden-orange plume. */
        LOX_RP1("kerosene", 1775.0, 1.24, 2.56, 3670.0, 0xffffc060),
        /** Hydrolox (RS-25 / RL-10): highest specific impulse (~450 s vac), faint translucent blue-violet plume. */
        LOX_LH2("liquid_hydrogen", 2386.0, 1.26, 5.88, 3520.0, 0xff80b8ff),
        /** Methalox (Raptor / BE-4): clean-burning, high Isp (~380 s vac), crisp electric blue-violet shock diamonds. */
        LOX_LCH4("methane", 1855.0, 1.23, 3.60, 3550.0, 0xff9ec5ff);

        public final String fuelId;
        public final double cStarMps, gamma, oxidizerToFuelRatio, chamberTempK;
        public final int plumeRgb;

        Propellant(String fuelId, double cStarMps, double gamma, double ofRatio, double chamberTempK, int plumeRgb) {
            this.fuelId = fuelId;
            this.cStarMps = cStarMps;
            this.gamma = gamma;
            this.oxidizerToFuelRatio = ofRatio;
            this.chamberTempK = chamberTempK;
            this.plumeRgb = plumeRgb;
        }
    }

    /** Instantaneous operating point of the liquid rocket nozzle. */
    public record Output(double thrustN, double ispS, double totalMassFlowKgS,
                         double fuelFlowKgS, double oxidizerFlowKgS,
                         double exitPressurePa, double exitMach, double expansionFactor) {}

    public LiquidRocket {
        Objects.requireNonNull(propellant, "propellant");
        if (!(chamberPressurePa > 1e5) || !Double.isFinite(chamberPressurePa)) { throw new IllegalArgumentException("chamberPressurePa > 1 bar"); }
        if (!(throatAreaM2 > 0) || !Double.isFinite(throatAreaM2)) { throw new IllegalArgumentException("throatAreaM2 > 0"); }
        if (!(expansionRatio >= 1.5 && expansionRatio <= 400.0)) { throw new IllegalArgumentException("expansionRatio in [1.5, 400]"); }
        if (!(combustionEfficiency > 0.5 && combustionEfficiency <= 1.0)) { throw new IllegalArgumentException("combustionEfficiency in (0.5, 1]"); }
        minThrottle = Math.clamp(minThrottle, 0.05, 1.0);
    }

    public double exitAreaM2() { return throatAreaM2 * expansionRatio; }

    /** Solves supersonic exit Mach number from isentropic area-Mach relation Ae/At = (1/M)*((2/(g+1))*(1+(g-1)/2*M^2))^((g+1)/(2*(g-1))). */
    public double exitMach() {
        double g = propellant.gamma;
        double gp1 = g + 1.0, gm1 = g - 1.0;
        double exp = gp1 / (2.0 * gm1);
        double lo = 1.001, hi = 12.0;
        for (int i = 0; i < 40; i++) {
            double mid = 0.5 * (lo + hi);
            double areaRatio = (1.0 / mid) * Math.pow((2.0 / gp1) * (1.0 + 0.5 * gm1 * mid * mid), exp);
            if (areaRatio < expansionRatio) { lo = mid; } else { hi = mid; }
        }
        return 0.5 * (lo + hi);
    }

    /** Evaluates thrust, Isp, mass flow, and nozzle exit pressure at {@code throttle} [0..1] and ambient pressure {@code pa} (Pa). */
    public Output evaluate(double throttle, double ambientPressurePa) {
        if (throttle <= 0.01) {
            return new Output(0, 0, 0, 0, 0, Math.max(0, ambientPressurePa), 1.0, 1.0);
        }
        double th = minThrottle + (1.0 - minThrottle) * Math.clamp(throttle, 0.0, 1.0);
        double pc = chamberPressurePa * th;
        double pa = Math.max(0.0, ambientPressurePa);
        double g = propellant.gamma;
        double me = exitMach();
        double peRatio = Math.pow(1.0 + 0.5 * (g - 1.0) * me * me, -g / (g - 1.0));
        double pe = pc * peRatio;
        double cStar = propellant.cStarMps * combustionEfficiency;
        double mdot = pc * throatAreaM2 / cStar;
        // Ideal thrust coefficient Cf = sqrt(2*g^2/(g-1) * (2/(g+1))^((g+1)/(g-1)) * (1 - (pe/pc)^((g-1)/g)))
        double cfMom = Math.sqrt((2.0 * g * g / (g - 1.0))
                * Math.pow(2.0 / (g + 1.0), (g + 1.0) / (g - 1.0))
                * Math.max(0.0, 1.0 - Math.pow(peRatio, (g - 1.0) / g)));
        double nozzleEff = 0.965;
        double momentumThrust = nozzleEff * cfMom * pc * throatAreaM2;
        // Guard against severe flow separation at deep over-expansion (Summerfield criterion Pe < 0.35 * Pa).
        double pressureThrust = (pe - pa) * exitAreaM2();
        if (pa > 100 && pe < 0.35 * pa) {
            pressureThrust *= 0.55;
        }
        double thrust = Math.max(0.0, momentumThrust + pressureThrust);
        double isp = mdot > 1e-9 ? thrust / (mdot * Atmosphere.GRAVITY_MPS2) : 0.0;
        double fuelFlow = mdot / (1.0 + propellant.oxidizerToFuelRatio);
        double oxFlow = mdot - fuelFlow;
        // Visual plume expansion ratio (1.0 sea-level matched -> up to 4.5 wide vacuum bell fan).
        double expFactor = pa <= 1.0 ? 4.5 : Math.clamp(Math.pow(Math.max(1.0, pe / Math.max(1.0, pa)), 0.24), 0.75, 4.5);
        return new Output(thrust, isp, mdot, fuelFlow, oxFlow, pe, me, expFactor);
    }

    public double seaLevelThrustN() { return evaluate(1.0, 101_325.0).thrustN(); }
    public double vacuumThrustN() { return evaluate(1.0, 0.0).thrustN(); }
    public double seaLevelIspS() { return evaluate(1.0, 101_325.0).ispS(); }
    public double vacuumIspS() { return evaluate(1.0, 0.0).ispS(); }
}
