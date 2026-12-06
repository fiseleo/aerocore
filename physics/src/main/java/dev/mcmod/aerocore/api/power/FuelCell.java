package dev.mcmod.aerocore.api.power;

/**
 * Proton-exchange membrane (PEM) hydrogen fuel cell stack polarization model (0.44, M2), following Larminie &amp; Dicks
 * (<i>Fuel Cell Systems Explained</i>, 2nd ed., ch. 3): activation (Tafel), ohmic and concentration overpotentials,
 * balance-of-plant parasitic load (air compressor, coolant pump) and exact Faraday hydrogen consumption.
 * Reused by FCEV road vehicles (M2), AIP submarines (M4) and hydrail locomotives (M6).
 */
public record FuelCell(int cells, double activeAreaCm2, double ratedPowerW, double openCircuitCellV,
                       double tafelSlopeV, double exchangeACm2, double areaResistanceOhmCm2,
                       double limitACm2, double massTransferV, double parasiticBaseW,
                       double parasiticFraction, double fuelUtilization, double stackMassKg) {

    /** Faraday constant, C/mol. */
    public static final double FARADAY = 96485.33212;
    /** Molar mass of molecular hydrogen (H2), kg/mol. */
    public static final double H2_MOLAR_MASS = 0.00201588;
    /** Lower heating value of H2, J/kg (matches {@link dev.mcmod.aerocore.api.engine.Fuel#HYDROGEN}). */
    public static final double H2_LHV_J_PER_KG = 119.96e6;
    /** Thermoneutral potential (LHV basis: LHV * M_H2 / (2 F)), V. */
    public static final double LHV_CELL_V = H2_LHV_J_PER_KG * H2_MOLAR_MASS / (2.0 * FARADAY);   // ~1.253 V
    /** Nominal PEM operating temperature (65 C), K. */
    public static final double OPERATING_TEMP_K = 338.15;
    /** Specific heat of stack + coolant hardware, J/(kg K). */
    public static final double SPECIFIC_HEAT_J_PER_KG_K = 900.0;

    /** Solved operating point of a PEM stack. */
    public record OperatingPoint(double currentA, double stackVoltageV, double grossPowerW, double netPowerW,
                                 double parasiticW, double h2KgPerS, double heatW, double netEfficiencyLhv) {
        public static final OperatingPoint OFF = new OperatingPoint(0, 0, 0, 0, 0, 0, 0, 0);
    }

    public FuelCell {
        if (cells < 1 || !(activeAreaCm2 > 0) || !(ratedPowerW > 0)) {
            throw new IllegalArgumentException("FuelCell: cells >= 1, area and ratedPowerW positive");
        }
        if (!(openCircuitCellV > 0.5 && openCircuitCellV <= 1.48) || !(tafelSlopeV >= 0) || !(exchangeACm2 > 0)
                || !(areaResistanceOhmCm2 > 0) || !(limitACm2 > exchangeACm2) || !(massTransferV >= 0)
                || !(parasiticBaseW >= 0) || !(parasiticFraction >= 0 && parasiticFraction < 0.8)
                || !(fuelUtilization > 0 && fuelUtilization <= 1.0) || !(stackMassKg > 0)) {
            throw new IllegalArgumentException("FuelCell: invalid polarization or parasitic parameters");
        }
    }

    /**
     * Sizes an automotive/industrial PEM stack (Toyota Mirai Gen-2 class: ~0.68 V/cell at rated ~1.25 A/cm^2,
     * ~57 % peak net LHV efficiency at ~25 % load, ~47 % at full load, ~1.8 kW/kg complete module incl. BoP).
     */
    public static FuelCell pem(double ratedPowerW, double nominalVoltageV) {
        if (!(ratedPowerW > 0) || !(nominalVoltageV > 10)) {
            throw new IllegalArgumentException("ratedPowerW must be positive and nominalVoltageV > 10 V");
        }
        double ratedCellV = 0.68;
        int cells = Math.max(12, (int) Math.round(nominalVoltageV / ratedCellV));
        // Typical modern low-Pt PEM polarization constants (at 65 C)
        double eOc = 1.02, tafel = 0.032, j0 = 1.0e-3, rOhm = 0.085, jLim = 2.0, mB = 0.035;
        double parasiticFrac = 0.09;
        double parasiticBase = 0.012 * ratedPowerW;
        double jRated = 1.25;
        double vAtRated = cellVoltageRaw(jRated, eOc, tafel, j0, rOhm, jLim, mB);
        double grossRated = (ratedPowerW + parasiticBase) / (1.0 - parasiticFrac);
        double areaCm2 = grossRated / (cells * vAtRated * jRated);
        // Complete stack + humidifier + blower mass (~0.55 kg/kW + 12 kg base)
        double massKg = 12.0 + 0.55 * (ratedPowerW / 1000.0);
        return new FuelCell(cells, areaCm2, ratedPowerW, eOc, tafel, j0, rOhm, jLim, mB,
                parasiticBase, parasiticFrac, 0.97, massKg);
    }

    private static double cellVoltageRaw(double j, double eOc, double tafel, double j0, double rOhm, double jLim, double mB) {
        double jc = Math.max(j, 0.0);
        double act = jc > j0 ? tafel * Math.log(jc / j0) : 0.0;
        double ohm = jc * rOhm;
        double ratio = Math.min(jc / jLim, 0.995);
        double conc = -mB * Math.log(1.0 - ratio);
        return Math.max(0.0, eOc - act - ohm - conc);
    }

    /** Single-cell voltage (V) at current density {@code jACm2} (A/cm^2), stack temperature {@code tempK} and wear [0, 1]. */
    public double cellVoltage(double jACm2, double tempK, double used) {
        double u = Math.clamp(used, 0.0, 1.0);
        double t = Double.isFinite(tempK) ? Math.clamp(tempK, 253.15, 383.15) : OPERATING_TEMP_K;
        // Cold stack has higher membrane resistance; catalyst ageing lowers effective voltage by up to ~15 %.
        double coldR = t < OPERATING_TEMP_K ? 1.0 + 0.012 * (OPERATING_TEMP_K - t) : 1.0;
        double rEff = areaResistanceOhmCm2 * coldR * (1.0 + 0.65 * u);
        double j0Eff = exchangeACm2 * Math.max(0.25, 1.0 - 0.6 * u);
        return cellVoltageRaw(jACm2, openCircuitCellV * (1.0 - 0.04 * u), tafelSlopeV, j0Eff, rEff, limitACm2 * (1.0 - 0.15 * u), massTransferV);
    }

    /** Evaluates the stack at current {@code currentA} (A). */
    public OperatingPoint atCurrent(double currentA, double tempK, double used) {
        if (!(currentA > 1e-6)) {
            return new OperatingPoint(0.0, cells * cellVoltage(0.0, tempK, used), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        }
        double j = currentA / activeAreaCm2;
        double vc = cellVoltage(j, tempK, used);
        double vStack = cells * vc;
        double grossW = vStack * currentA;
        // Air compressor power grows smoothly with current fraction; base pumps run whenever active.
        double frac = Math.min(1.5, j / 1.25);
        double parasiticW = parasiticBaseW + parasiticFraction * grossW * (0.4 + 0.6 * frac);
        double netW = Math.max(0.0, grossW - parasiticW);
        // Exact Faraday consumption: 2 mol e- per mol H2
        double h2KgPerS = (cells * currentA / (2.0 * FARADAY)) * H2_MOLAR_MASS / fuelUtilization;
        double fuelPowerLhv = h2KgPerS * H2_LHV_J_PER_KG;
        // Exact energy conservation: chemical power (LHV) == gross electric + waste heat (LHV basis, purge included)
        double heatW = Math.max(0.0, fuelPowerLhv - grossW);
        double eff = fuelPowerLhv > 0 ? netW / fuelPowerLhv : 0.0;
        return new OperatingPoint(currentA, vStack, grossW, netW, parasiticW, h2KgPerS, heatW, eff);
    }

    /** Peak achievable net electrical output (W) at current temperature and wear (capped at {@link #ratedPowerW}). */
    public double maxNetPowerW(double tempK, double used) {
        double iMax = 0.92 * limitACm2 * (1.0 - 0.15 * Math.clamp(used, 0.0, 1.0)) * activeAreaCm2;
        // Golden-section search on unimodal P_net(I)
        double lo = 0.0, hi = iMax;
        for (int k = 0; k < 28; k++) {
            double m1 = lo + (hi - lo) * 0.381966;
            double m2 = lo + (hi - lo) * 0.618034;
            if (atCurrent(m1, tempK, used).netPowerW() < atCurrent(m2, tempK, used).netPowerW()) {
                lo = m1;
            } else {
                hi = m2;
            }
        }
        return Math.min(ratedPowerW, atCurrent(0.5 * (lo + hi), tempK, used).netPowerW());
    }

    /** Solves stack current delivering {@code targetNetPowerW} (W) on the left (high-efficiency) side of the power peak. */
    public OperatingPoint solveForNetPower(double targetNetPowerW, double tempK, double used) {
        if (!(targetNetPowerW > 1e-3) || !Double.isFinite(targetNetPowerW)) { return OperatingPoint.OFF; }
        double iLimit = 0.92 * limitACm2 * (1.0 - 0.15 * Math.clamp(used, 0.0, 1.0)) * activeAreaCm2;
        // Locate peak current first so bisection stays on the monotone rising branch.
        double lo = 0.0, hi = iLimit;
        for (int k = 0; k < 22; k++) {
            double m1 = lo + (hi - lo) * 0.381966;
            double m2 = lo + (hi - lo) * 0.618034;
            if (atCurrent(m1, tempK, used).netPowerW() < atCurrent(m2, tempK, used).netPowerW()) {
                lo = m1;
            } else {
                hi = m2;
            }
        }
        double iPeak = 0.5 * (lo + hi);
        double want = Math.min(targetNetPowerW, ratedPowerW);
        OperatingPoint peak = atCurrent(iPeak, tempK, used);
        if (want >= peak.netPowerW()) { return peak; }
        double a = 0.0, b = iPeak;
        for (int k = 0; k < 28; k++) {
            double mid = 0.5 * (a + b);
            if (atCurrent(mid, tempK, used).netPowerW() < want) {
                a = mid;
            } else {
                b = mid;
            }
        }
        return atCurrent(0.5 * (a + b), tempK, used);
    }

    /** Lumped stack thermal balance (K) with thermostatted radiator cooling toward {@link #OPERATING_TEMP_K}. */
    public double stepTemperatureK(double tempK, double ambientK, double heatW, double coolingWPerK, double dt) {
        double t = Double.isFinite(tempK) ? tempK : ambientK;
        double cTh = stackMassKg * SPECIFIC_HEAT_J_PER_KG_K;
        if (!(cTh > 0) || !(dt > 0)) { return t; }
        // Thermostat bypass opens linearly from 55 C to 70 C so stack warms quickly and stays near 65-75 C.
        double valve = Math.clamp((t - 328.15) / 15.0, 0.08, 1.0);
        double ua = Math.max(5.0, coolingWPerK * valve);
        double alpha = ua * dt / cTh;
        return Math.clamp((t + Math.max(0.0, heatW) * dt / cTh + alpha * ambientK) / (1.0 + alpha), 223.15, 393.15);
    }
}
