package dev.mcmod.aerocore.api.engine;

/**
 * 0.45 M7: Sutton-Graves hypersonic convective stagnation heating, Stefan-Boltzmann radiative rejection,
 * ablative heat-shield pyrolysis rate, and plasma-sheath glow calculation.
 */
public final class ReentryHeat {
    /** Sutton-Graves constant for Earth air (W / (m^(3/2) * (kg/m^3)^(1/2) * (m/s)^3)). */
    public static final double SUTTON_GRAVES_AIR = 1.7415e-4;
    /** Stefan-Boltzmann constant (W / (m^2 * K^4)). */
    public static final double STEFAN_BOLTZMANN = 5.670374419e-8;
    /** Effective heat of ablation for phenolic-impregnated carbon ablator (PICA / Avcoat), J/kg. */
    public static final double PICA_HEAT_OF_ABLATION_J_KG = 1.8e7;

    private ReentryHeat() {}

    public record Sample(double heatFluxWPerM2, double radiativeFluxWPerM2, double ablationRateKgPerM2S,
                         double equilibriumTempK, float plasmaIntensity, boolean radioBlackout) {
        public static final Sample NONE = new Sample(0, 0, 0, 288.15, 0f, false);
    }

    /**
     * Evaluates stagnation-point reentry heating for a blunt heat shield of nose radius {@code noseRadiusM},
     * emissivity {@code emissivity}, moving at {@code speedMps} through air of density {@code airDensityKgM3}.
     * Set {@code gameScaleBoost} (e.g. {@code 1.0} real scale, or {@code 4.0..12.0} for scaled near-space velocities)
     * so gameplay reentries at Mach 3-8 exhibit authentic dramatic plasma glow and measurable ablation.
     */
    public static Sample evaluate(double airDensityKgM3, double speedMps, double noseRadiusM,
                                  double emissivity, double surfaceTempK, double ablationStartTempK,
                                  double gameScaleBoost) {
        if (!(airDensityKgM3 > 1e-8) || !(speedMps > 120.0)) { return Sample.NONE; }
        double rn = Math.max(0.05, noseRadiusM);
        double eps = Math.clamp(emissivity, 0.1, 0.98);
        double boost = Math.max(1.0, gameScaleBoost);
        double qConv = SUTTON_GRAVES_AIR * Math.sqrt(airDensityKgM3 / rn) * Math.pow(speedMps, 3.0) * boost;
        double qRad = eps * STEFAN_BOLTZMANN * Math.pow(Math.max(200.0, surfaceTempK), 4.0);
        double tEq = Math.pow(Math.max(0.0, qConv) / (eps * STEFAN_BOLTZMANN), 0.25);
        double ablRate = 0.0;
        if (surfaceTempK > ablationStartTempK && qConv > qRad) {
            ablRate = (qConv - qRad) / PICA_HEAT_OF_ABLATION_J_KG;
        }
        // Ionized plasma sheath becomes visibly luminous around 45 kW/m^2 and white-orange intense above 600 kW/m^2.
        float plasma = (float) Math.clamp((qConv - 35_000.0) / 520_000.0, 0.0, 1.0);
        boolean blackout = plasma > 0.45f;
        return new Sample(qConv, qRad, ablRate, tEq, plasma, blackout);
    }
}
