package dev.mcmod.aerocore.api.hydro;

/**
 * Hydraulic turbines (0.48): the power ρ g Q H η; the specific speed n_s = n √P / H^1.25 (rpm, kW, m) and the type it
 * calls for; the specific speed usual for a head (de Siervo and Lugaresi 1978 for Pelton wheels, Schweiger and Gregory
 * 1989 for Francis and Kaplan turbines); part-load efficiency curves typical of each type; Thoma's cavitation number by
 * de Siervo and de Leva (1976, 1977) and the setting it allows; the runaway speed; a generator's synchronous speed.
 * The correlations as given in ESHA's Layman's Guidebook on how to develop a small hydro site (Penche, 1998, ch. 6).
 */
public final class HydroTurbine {
    private HydroTurbine() {}

    public static final double WATER_DENSITY = 1000, G = OpenChannel.G;

    public enum Type {
        /** An impulse wheel: jets on buckets; high heads, small flows; a flat efficiency down to a tenth of its flow. */
        PELTON(new double[]{0.1, 0.2, 0.3, 0.4, 0.6, 0.8, 1.0}, new double[]{0.80, 0.86, 0.885, 0.895, 0.905, 0.91, 0.905}, 0.07, 1.85),
        /** A reaction turbine with a spiral case and wicket gates: medium heads; its efficiency falls fast below half flow. */
        FRANCIS(new double[]{0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0}, new double[]{0.60, 0.72, 0.81, 0.87, 0.91, 0.935, 0.94, 0.93}, 0.3, 2.0),
        /** A propeller turbine with adjustable blades and gates (double regulated): low heads, large flows. */
        KAPLAN(new double[]{0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0}, new double[]{0.80, 0.86, 0.89, 0.91, 0.92, 0.93, 0.92}, 0.15, 2.8);

        final double[] share, eta;
        /** The least share of its rated flow it runs on, and its runaway speed over its rated speed. */
        public final double minShare, runaway;

        Type(double[] share, double[] eta, double minShare, double runaway) {
            this.share = share;
            this.eta = eta;
            this.minShare = minShare;
            this.runaway = runaway;
        }

        /** Its best efficiency. */
        public double peakEfficiency() {
            double best = 0;
            for (double e : eta) { best = Math.max(best, e); }
            return best;
        }
    }

    /** The shaft power (W) from a flow (m³/s) under a net head (m) at an efficiency. */
    public static double powerW(double flowM3s, double headM, double efficiency) { return WATER_DENSITY * G * Math.max(flowM3s, 0) * Math.max(headM, 0) * efficiency; }

    /** The specific speed (metric: rpm, kW, m). */
    public static double specificSpeed(double rpm, double powerKw, double headM) { return rpm * Math.sqrt(powerKw) / Math.pow(headM, 1.25); }

    /** The speed (rpm) a specific speed gives at a power (kW) and head (m). */
    public static double rpmFor(double specificSpeed, double powerKw, double headM) { return specificSpeed * Math.pow(headM, 1.25) / Math.sqrt(powerKw); }

    /** The type a specific speed calls for: Pelton wheels below 40 (up to ~70 with several jets), Kaplan above 350. */
    public static Type forSpecificSpeed(double ns) { return ns < 40 ? Type.PELTON : ns <= 350 ? Type.FRANCIS : Type.KAPLAN; }

    /** The type usual for a head (m) and flow (m³/s): Pelton above 250 m (or above 80 m with little water), Kaplan below 25 m. */
    public static Type forHead(double headM, double flowM3s) {
        if (headM >= 250 || headM >= 80 && flowM3s < 0.5) { return Type.PELTON; }
        return headM < 25 ? Type.KAPLAN : Type.FRANCIS;
    }

    /** The specific speed usual for a type at a head (m): Pelton (one jet) 85.49 / H^0.243; Francis 3763 / H^0.854; Kaplan 2283 / H^0.486. */
    public static double typicalSpecificSpeed(Type type, double headM) {
        double h = Math.max(headM, 1);
        return switch (type) {
            case PELTON -> 85.49 / Math.pow(h, 0.243);
            case FRANCIS -> 3763 / Math.pow(h, 0.854);
            case KAPLAN -> 2283 / Math.pow(h, 0.486);
        };
    }

    /** Its efficiency at a share of its rated flow (none below its least share; linear between the curve's points). */
    public static double efficiency(Type type, double flowShare) {
        if (flowShare < type.minShare) { return 0; }
        double[] s = type.share, e = type.eta;
        if (flowShare <= s[0]) {
            // from nothing at its least share up to the curve's first point
            return e[0] * (flowShare - type.minShare) / Math.max(s[0] - type.minShare, 1e-9);
        }
        if (flowShare >= s[s.length - 1]) {
            // overloaded: a little less, falling off past 110 %
            double over = flowShare - s[s.length - 1];
            return Math.max(0, e[e.length - 1] - 0.3 * over * over - 0.02 * over);
        }
        int i = 0;
        while (flowShare > s[i + 1]) { i++; }
        double f = (flowShare - s[i]) / (s[i + 1] - s[i]);
        return e[i] + f * (e[i + 1] - e[i]);
    }

    /** Thoma's critical cavitation number at a specific speed: Francis 7.54e-5 n_s^1.41, Kaplan 6.40e-5 n_s^1.46, none for a Pelton wheel. */
    public static double thomaSigma(Type type, double ns) {
        return switch (type) {
            case PELTON -> 0;
            case FRANCIS -> 7.54e-5 * Math.pow(ns, 1.41);
            case KAPLAN -> 6.40e-5 * Math.pow(ns, 1.46);
        };
    }

    /** The atmosphere's pressure head (m of water) at an altitude (m). */
    public static double atmosphericHeadM(double altitudeM) { return 10.33 - 0.00122 * altitudeM; }

    /** Water's vapour pressure head (m) at a temperature (°C; Tetens' formula). */
    public static double vapourHeadM(double celsius) { return 610.78 * Math.exp(17.27 * celsius / (celsius + 237.3)) / (WATER_DENSITY * G); }

    /** The highest its runner may sit over the tailwater (m; negative: under it) without cavitating: H_atm − H_v − σ H. */
    public static double suctionHeadM(double sigma, double headM, double altitudeM, double celsius) {
        return atmosphericHeadM(altitudeM) - vapourHeadM(celsius) - sigma * headM;
    }

    /** A generator's synchronous speed (rpm) nearest a speed, at a grid frequency (Hz): 60 f / pole pairs. */
    public static double synchronousRpm(double rpm, double hz) {
        int pairs = (int) Math.max(1, Math.round(60 * hz / Math.max(rpm, 1e-9)));
        return 60 * hz / pairs;
    }
}
