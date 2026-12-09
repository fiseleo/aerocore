package dev.mcmod.aerocore.api.construction;

/**
 * Portland cement clinker (0.48): the raw mix's moduli, the clinker's phases, and what a kiln burns and gives off
 * (Taylor, Cement Chemistry, ch. 1–3; Hewlett, Lea's Chemistry of Cement and Concrete).
 * <ul>
 * <li>Moduli of the clinker's oxides (mass %): lime saturation LSF = C / (2.8 S + 1.2 A + 0.65 F) (0.92–0.98 usual),
 * silica SM = S / (A + F) (2.0–3.0), alumina AM = A / F (1.0–4.0).</li>
 * <li>Bogue's phases (ASTM C150, A / F ≥ 0.64): C₃S = 4.071 C - 7.600 S - 6.718 A - 1.430 F - 2.852 SO₃, C₂S = 2.867 S -
 * 0.7544 C₃S, C₃A = 2.650 A - 1.692 F, C₄AF = 3.043 F (negative results taken as 0).</li>
 * <li>The heat each phase gives on full hydration (Lerch and Bogue, J/g): C₃S 500, C₂S 260, C₃A 866, C₄AF 420.</li>
 * <li>Calcination: CaCO₃ → CaO + CO₂ gives 0.785 kg of CO₂ per kg of CaO (and MgCO₃ 1.092 per kg of MgO); the raw meal
 * loses about 35 % of its mass, so a tonne of clinker takes about 1.55 t of meal.</li>
 * <li>Fuel per tonne of clinker by kiln (CEMBUREAU / IEA): wet 5.9 GJ, long dry 4.6, four-stage preheater 3.6,
 * preheater with precalciner 3.2 (the reactions themselves take about 1.75).</li>
 * <li>Cement: clinker ground with about 5 % gypsum (CEM I: 95–100 % clinker).</li>
 * </ul>
 */
public final class CementKiln {
    private CementKiln() {}

    public static final double CO2_PER_CAO = 44.01 / 56.08, CO2_PER_MGO = 44.01 / 40.30, LOSS_ON_IGNITION = 0.355;
    public static final double REACTION_GJ_PER_T = 1.75, GYPSUM_SHARE = 0.05;

    /** Kiln processes and their fuel per tonne of clinker (GJ). */
    public enum Process {
        WET(5.9), LONG_DRY(4.6), PREHEATER(3.6), PRECALCINER(3.2);
        public final double fuelGjPerT;
        Process(double fuelGjPerT) { this.fuelGjPerT = fuelGjPerT; }
    }

    /** A clinker's oxides (mass %). */
    public record Oxides(double cao, double sio2, double al2o3, double fe2o3, double mgo, double so3) {
        /** A typical ordinary Portland clinker. */
        public static final Oxides TYPICAL = new Oxides(65.6, 21.5, 5.2, 2.8, 1.5, 0.6);

        public double limeSaturation() { return cao / (2.8 * sio2 + 1.2 * al2o3 + 0.65 * fe2o3); }
        public double silicaModulus() { return sio2 / (al2o3 + fe2o3); }
        public double aluminaModulus() { return al2o3 / fe2o3; }

        /** Bogue's phases {C₃S, C₂S, C₃A, C₄AF} (mass %). */
        public double[] bogue() {
            double c3s = Math.max(0, 4.071 * cao - 7.600 * sio2 - 6.718 * al2o3 - 1.430 * fe2o3 - 2.852 * so3);
            double c2s = Math.max(0, 2.867 * sio2 - 0.7544 * c3s);
            double c3a = Math.max(0, 2.650 * al2o3 - 1.692 * fe2o3);
            double c4af = Math.max(0, 3.043 * fe2o3);
            return new double[]{c3s, c2s, c3a, c4af};
        }

        /** The heat of full hydration (J/kg of clinker) from Bogue's phases. */
        public double hydrationHeatJPerKg() {
            double[] p = bogue();
            return (500 * p[0] + 260 * p[1] + 866 * p[2] + 420 * p[3]) / 100 * 1000;
        }

        /** Calcination's CO₂ (kg per kg of clinker). */
        public double processCo2() { return (cao * CO2_PER_CAO + mgo * CO2_PER_MGO) / 100; }
    }

    /** Raw meal (kg) per kg of clinker. */
    public static double mealPerClinker() { return 1 / (1 - LOSS_ON_IGNITION); }

    /** Limestone (kg of pure CaCO₃) per kg of clinker, from its CaO. */
    public static double limestonePerClinker(Oxides o, double purity) { return o.cao() / 100 * (100.09 / 56.08) / purity; }

    /** Fuel energy (J) for a mass of clinker (kg) in a process. */
    public static double fuelJ(Process p, double clinkerKg) { return p.fuelGjPerT * 1e9 * clinkerKg / 1000; }
}
