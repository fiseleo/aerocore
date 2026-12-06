package dev.mcmod.aerocore.api.power;

import java.util.Objects;

/**
 * Traction battery pack electrochemistry (0.44, M2): open-circuit voltage OCV(SoC), temperature- and ageing-dependent
 * internal resistance (Rint equivalent circuit), exact quadratic power-to-current solve with Joule heating, CC-CV
 * charge tapering, lumped thermal balance and cycle-life wear. Reused by road EVs/HEVs/FCEVs (M2), diesel-electric /
 * battery submarines (M4) and battery/hybrid rail vehicles (M6).
 *
 * <p>Cell parameters follow Linden &amp; Reddy (<i>Handbook of Batteries</i>, 4th ed.) and published automotive pack
 * sheets (BYD Blade LFP, CATL/LG NMC 811, prototype Li-metal solid-state, AGM/traction lead-acid).
 */
public record TractionBattery(Chemistry chemistry, double nominalCapacityJ, double nominalVoltageV,
                              double internalResistanceOhm, double maxDischargeW, double maxChargeW,
                              double packMassKg, double coolingWPerK) {

    public static final double J_PER_KWH = Battery.J_PER_KWH;
    public static final double REF_TEMP_K = 298.15;
    private static final double MIN_TEMP_K = 223.15, MAX_TEMP_K = 423.15;

    /** Supported electrochemical families and cell-level nominal constants. */
    public enum Chemistry {
        /** Lithium iron phosphate (LiFePO4): flat voltage plateau, long cycle life, moderate energy density. */
        LFP(3.2, 2.5, 3.65, 175.0, 0.80, 0.032, 3.5, 1.8, 4000.0, 1050.0),
        /** Lithium nickel manganese cobalt oxide (NMC 811): high energy density, higher peak C-rate. */
        NMC(3.7, 2.8, 4.20, 265.0, 0.78, 0.028, 4.5, 2.5, 1800.0, 1000.0),
        /** Solid-electrolyte lithium metal: very high energy density and fast charge capability. */
        SOLID_STATE(3.8, 3.0, 4.35, 380.0, 0.82, 0.022, 5.0, 4.0, 3000.0, 980.0),
        /** Flooded/AGM traction lead-acid: low density and rate, rugged and cheap (early EVs &amp; submarines). */
        LEAD_ACID(2.0, 1.75, 2.40, 42.0, 0.85, 0.060, 1.0, 0.35, 600.0, 850.0);

        public final double nominalCellV, minCellV, maxCellV;
        /** Cell-level gravimetric energy density (Wh/kg) and typical cell-to-pack mass fraction (-). */
        public final double cellWhPerKg, cellToPack;
        /** Normalized 1-hour-capacity internal resistance (Ohm * Ah per cell at 25 C). */
        public final double ohmAhPerCell;
        /** Typical rated continuous/peak discharge and charge C-rates (1/h). */
        public final double defaultDischargeC, defaultChargeC;
        /** Equivalent full cycles (100 % DoD) to nominal wear = 1.0 (50 % capacity loss scale, 0.4 -> 80 % SoH). */
        public final double fullCyclesToLife;
        /** Specific heat capacity of pack mass, J/(kg K). */
        public final double specificHeatJPerKgK;

        Chemistry(double nominalCellV, double minCellV, double maxCellV, double cellWhPerKg, double cellToPack,
                  double ohmAhPerCell, double defaultDischargeC, double defaultChargeC,
                  double fullCyclesToLife, double specificHeatJPerKgK) {
            this.nominalCellV = nominalCellV;
            this.minCellV = minCellV;
            this.maxCellV = maxCellV;
            this.cellWhPerKg = cellWhPerKg;
            this.cellToPack = cellToPack;
            this.ohmAhPerCell = ohmAhPerCell;
            this.defaultDischargeC = defaultDischargeC;
            this.defaultChargeC = defaultChargeC;
            this.fullCyclesToLife = fullCyclesToLife;
            this.specificHeatJPerKgK = specificHeatJPerKgK;
        }

        /** Normalized cell open-circuit voltage ratio (V_cell / nominalCellV) as a smooth monotone function of SoC [0, 1]. */
        public double cellOcvV(double soc) {
            double s = Math.clamp(soc, 0.0, 1.0);
            return switch (this) {
                case LFP -> {
                    // Very flat plateau near 3.28-3.33 V between 15 % and 85 % SoC, sharp knees at ends.
                    double base = 3.24 + 0.11 * s;
                    double lowKnee = -0.74 * Math.exp(-s / 0.045);
                    double highKnee = 0.25 * Math.exp(-(1.0 - s) / 0.035);
                    yield Math.clamp(base + lowKnee + highKnee, minCellV, maxCellV);
                }
                case NMC -> {
                    double base = 3.42 + 0.68 * s + 0.10 * s * s;
                    double lowKnee = -0.62 * Math.exp(-s / 0.055);
                    yield Math.clamp(base + lowKnee, minCellV, maxCellV);
                }
                case SOLID_STATE -> {
                    double base = 3.55 + 0.70 * s + 0.08 * s * s;
                    double lowKnee = -0.55 * Math.exp(-s / 0.05);
                    yield Math.clamp(base + lowKnee, minCellV, maxCellV);
                }
                case LEAD_ACID -> {
                    // Near-linear acid-concentration slope 1.92..2.14 V plus knees.
                    double base = 1.90 + 0.26 * s;
                    double lowKnee = -0.15 * Math.exp(-s / 0.08);
                    double highKnee = 0.10 * Math.exp(-(1.0 - s) / 0.06);
                    yield Math.clamp(base + lowKnee + highKnee, minCellV, maxCellV);
                }
            };
        }

        /** Pack-level gravimetric energy density (Wh/kg) at default cell-to-pack factor. */
        public double packWhPerKg() { return cellWhPerKg * cellToPack; }
    }

    /** Exact electrical solution of one operating point (positive terminalPowerW = discharge, negative = charge). */
    public record OperatingPoint(double terminalVoltageV, double ocvV, double currentA,
                                 double terminalPowerW, double chemicalPowerW, double heatW, double resistanceOhm) {}

    public TractionBattery {
        Objects.requireNonNull(chemistry, "chemistry");
        if (!(nominalCapacityJ > 0) || !Double.isFinite(nominalCapacityJ)) { throw new IllegalArgumentException("nominalCapacityJ must be positive"); }
        if (!(nominalVoltageV > 0) || !Double.isFinite(nominalVoltageV)) { throw new IllegalArgumentException("nominalVoltageV must be positive"); }
        if (!(internalResistanceOhm > 0) || !Double.isFinite(internalResistanceOhm)) { throw new IllegalArgumentException("internalResistanceOhm must be positive"); }
        if (!(maxDischargeW > 0) || !(maxChargeW > 0) || !(packMassKg > 0) || !(coolingWPerK >= 0)) {
            throw new IllegalArgumentException("Power limits and pack mass must be positive, cooling non-negative");
        }
    }

    /** Sizes a complete pack from chemistry, energy (kWh), nominal bus voltage (V) and C-rates. */
    public static TractionBattery of(Chemistry chemistry, double capacityKwh, double nominalVoltageV,
                                     double maxDischargeC, double maxChargeC, double coolingWPerK) {
        Objects.requireNonNull(chemistry, "chemistry");
        if (!(capacityKwh > 0) || !(nominalVoltageV > 0) || !(maxDischargeC > 0) || !(maxChargeC > 0)) {
            throw new IllegalArgumentException("Battery sizing inputs must be positive");
        }
        double capacityJ = capacityKwh * J_PER_KWH;
        double series = nominalVoltageV / chemistry.nominalCellV;
        double packAh = (capacityKwh * 1000.0) / nominalVoltageV;
        // R_pack = N_s * (ohmAhPerCell / packAh)
        double rOhm = Math.max(1e-5, series * chemistry.ohmAhPerCell / packAh);
        double maxDisW = maxDischargeC * capacityKwh * 1000.0;
        double maxChgW = maxChargeC * capacityKwh * 1000.0;
        double massKg = (capacityKwh * 1000.0) / chemistry.packWhPerKg();
        return new TractionBattery(chemistry, capacityJ, nominalVoltageV, rOhm, maxDisW, maxChgW, massKg, Math.max(0.0, coolingWPerK));
    }

    /** Convenience factory using the chemistry's typical C-rates and proportional liquid/air cooling. */
    public static TractionBattery of(Chemistry chemistry, double capacityKwh, double nominalVoltageV) {
        return of(chemistry, capacityKwh, nominalVoltageV, chemistry.defaultDischargeC, chemistry.defaultChargeC,
                12.0 * Math.max(1.0, capacityKwh));
    }

    /** Number of series-equivalent cells giving nominalVoltageV. */
    public double seriesCells() { return nominalVoltageV / chemistry.nominalCellV; }

    /** Usable capacity (J) after wear in [0, 1] (at used = 0: 100 %, at used = 1: 60 % remaining, EoL 80 % at used = 0.5). */
    public double effectiveCapacityJ(double used) {
        return nominalCapacityJ * (1.0 - 0.40 * Math.clamp(used, 0.0, 1.0));
    }

    /** Pack open-circuit voltage (V) at state of charge in [0, 1]. */
    public double ocv(double soc) {
        return seriesCells() * chemistry.cellOcvV(soc);
    }

    /** Minimum (empty) and maximum (CV charge limit) pack terminal voltages, V. */
    public double minVoltageV() { return seriesCells() * chemistry.minCellV; }
    public double maxVoltageV() { return seriesCells() * chemistry.maxCellV; }

    /** Internal resistance (Ohm) including cold Arrhenius factor, edge-of-SoC rise and ageing. */
    public double resistance(double soc, double tempK, double used) {
        double s = Math.clamp(soc, 0.0, 1.0);
        double t = Math.clamp(Double.isFinite(tempK) ? tempK : REF_TEMP_K, MIN_TEMP_K, MAX_TEMP_K);
        // Roughly doubles every ~18 K below 25 C; lowers slightly when warm up to 45 C.
        double coldFactor = t < REF_TEMP_K
                ? Math.min(4.0, Math.exp(0.036 * (REF_TEMP_K - t)))
                : Math.max(0.75, Math.exp(-0.012 * (t - REF_TEMP_K)));
        double socFactor = 1.0 + 0.45 * Math.exp(-s / 0.08) + 0.25 * Math.exp(-(1.0 - s) / 0.06);
        double ageFactor = 1.0 + 1.2 * Math.clamp(used, 0.0, 1.0);
        return internalResistanceOhm * coldFactor * socFactor * ageFactor;
    }

    /** Maximum sustainable discharge power at the pack terminals (W) for the current SoC, temperature and wear. */
    public double maxDischargePowerW(double soc, double tempK, double used) {
        double s = Math.clamp(soc, 0.0, 1.0);
        if (s <= 1e-6) { return 0.0; }
        double voc = ocv(s);
        double r = resistance(s, tempK, used);
        double vmin = minVoltageV();
        double pCutoff = voc > vmin ? vmin * (voc - vmin) / r : 0.0;
        double pMatched = 0.25 * voc * voc / r;
        double lowTaper = s < 0.05 ? s / 0.05 : 1.0;
        double thermalDerate = thermalDerate(tempK, false);
        return Math.max(0.0, Math.min(maxDischargeW * lowTaper * thermalDerate, Math.min(pCutoff, 0.95 * pMatched)));
    }

    /** Maximum acceptable charge power at the pack terminals (W), naturally reproducing CC-CV taper near full SoC. */
    public double maxChargePowerW(double soc, double tempK, double used) {
        double s = Math.clamp(soc, 0.0, 1.0);
        if (s >= 1.0 - 1e-6) { return 0.0; }
        double voc = ocv(s);
        double r = resistance(s, tempK, used);
        double vmax = maxVoltageV();
        double pCv = vmax > voc ? vmax * (vmax - voc) / r : 0.0;
        // Soft taper above 80 % SoC representing cell balancing / lithium plating protection.
        double highTaper = s > 0.80 ? Math.max(0.05, (1.0 - s) / 0.20) : 1.0;
        double endTaper = s > 0.985 ? (1.0 - s) / 0.015 : 1.0;
        double thermalDerate = thermalDerate(tempK, true);
        return Math.max(0.0, Math.min(maxChargeW * highTaper * endTaper * thermalDerate, pCv));
    }

    private static double thermalDerate(double tempK, boolean charging) {
        double t = Double.isFinite(tempK) ? tempK : REF_TEMP_K;
        double factor = 1.0;
        if (charging && t < 278.15) {
            factor *= Math.clamp((t - 253.15) / 25.0, 0.15, 1.0);
        } else if (!charging && t < 263.15) {
            factor *= Math.clamp((t - 233.15) / 30.0, 0.25, 1.0);
        }
        if (t > 323.15) {
            factor *= Math.clamp((348.15 - t) / 25.0, 0.1, 1.0);
        }
        return factor;
    }

    /**
     * Solves Rint circuit for terminal power {@code terminalPowerW} (+ discharge to bus, - charge from bus).
     * Clamps power to the matched-load maximum when discharging. Guarantees exact power balance:
     * {@code chemicalPowerW == terminalPowerW + heatW} (both signs: discharge depletes more chemical energy than
     * delivered to the bus; charge stores less chemical energy than absorbed from the bus).
     */
    public OperatingPoint solve(double soc, double tempK, double used, double terminalPowerW) {
        double voc = ocv(soc);
        double r = resistance(soc, tempK, used);
        double p = Double.isFinite(terminalPowerW) ? terminalPowerW : 0.0;
        if (Math.abs(p) < 1e-9) {
            return new OperatingPoint(voc, voc, 0.0, 0.0, 0.0, 0.0, r);
        }
        double pMax = 0.25 * voc * voc / r;
        if (p > pMax) { p = pMax; }
        // P = V_oc * I - I^2 * R  =>  R*I^2 - V_oc*I + P = 0  =>  I = (V_oc - sqrt(V_oc^2 - 4 R P)) / (2 R)
        double disc = Math.max(0.0, voc * voc - 4.0 * r * p);
        double current = (voc - Math.sqrt(disc)) / (2.0 * r);
        double vt = voc - current * r;
        double heat = current * current * r;
        double chem = voc * current;   // == vt * current + current^2 * r == p + heat
        return new OperatingPoint(vt, voc, current, vt * current, chem, heat, r);
    }

    /** Advances lumped pack temperature (K) over {@code dt} seconds toward {@code ambientK}. */
    public double stepTemperatureK(double tempK, double ambientK, double heatW, double dt) {
        double t = Double.isFinite(tempK) ? tempK : ambientK;
        double cTh = packMassKg * chemistry.specificHeatJPerKgK;
        if (!(cTh > 0) || !(dt > 0)) { return t; }
        // Semi-implicit step so high cooling rates stay unconditionally stable.
        double alpha = coolingWPerK * dt / cTh;
        double next = (t + (Math.max(0.0, heatW) * dt / cTh) + alpha * ambientK) / (1.0 + alpha);
        return Math.clamp(next, MIN_TEMP_K, MAX_TEMP_K);
    }

    /** Incremental condition wear (0..1) from absolute chemical energy throughput (J) at temperature {@code tempK}. */
    public double cycleWear(double absChemicalEnergyJ, double tempK) {
        if (!(absChemicalEnergyJ > 0)) { return 0.0; }
        double efc = absChemicalEnergyJ / (2.0 * nominalCapacityJ);
        double t = Double.isFinite(tempK) ? tempK : REF_TEMP_K;
        double hotAccel = t > 313.15 ? Math.min(4.0, Math.exp(0.045 * (t - 313.15))) : 1.0;
        // fullCyclesToLife reaches used = 0.5 (80 % SoH); used = 1.0 at 2x cycles (60 % SoH).
        return 0.5 * (efc / chemistry.fullCyclesToLife) * hotAccel;
    }

    /** Equivalent simple {@link Battery} snapshot at 25 C nominal rating. */
    public Battery summary() {
        double disC = maxDischargeW / (nominalCapacityJ / 3600.0);
        OperatingPoint half = solve(0.5, REF_TEMP_K, 0.0, 0.5 * maxDischargeW);
        double eff = half.chemicalPowerW() > 0 ? Math.clamp(half.terminalPowerW() / half.chemicalPowerW(), 0.5, 0.999) : 0.95;
        return new Battery(nominalCapacityJ, eff, eff, disC, packMassKg);
    }
}
