package dev.mcmod.aerocore.api.engine;

import java.util.Objects;

/**
 * Crankshaft-driven mechanical supercharger (0.45): positive-displacement ({@link Type#ROOTS}, {@link Type#TWIN_SCREW})
 * and belt-driven dynamic ({@link Type#CENTRIFUGAL}) compressors.
 * <ul>
 *   <li>Unlike an exhaust {@link Turbocharger}, boost follows crank speed with zero exhaust lag and creates no exhaust
 *       back pressure, at the cost of real parasitic mechanical power taken directly off the crankshaft.</li>
 *   <li>A vacuum/electronic bypass valve opens at light throttle, dropping boost toward ambient and cutting parasitic
 *       load down to rotor windage and belt bearing drag.</li>
 *   <li>Compression temperature rise and work reuse {@link Turbomachinery#compressorWork} and
 *       {@link Turbomachinery#compressorExitTemperature}, cooled by an optional intercooler.</li>
 * </ul>
 */
public record Supercharger(Type type, double pulleyRatio, double polytropicEfficiency, double beltEfficiency,
                           double maxPressureRatio, double intercoolerEffectiveness, int lobes) {

    /** Mechanical supercharger family and characteristic efficiencies / rotor geometry. */
    public enum Type {
        /** Roots lobe blower: external compression, instant low-RPM boost, classic high-heat &amp; strong whine. */
        ROOTS(0.62, 0.94, 3),
        /** Twin-screw (Lysholm/Whipple): internal compression, flat high boost across RPM, cooler charge &amp; crisp whine. */
        TWIN_SCREW(0.74, 0.95, 5),
        /** Belt-driven centrifugal (ProCharger/Vortech): smooth RPM^2 boost curve, cool high-RPM efficiency. */
        CENTRIFUGAL(0.78, 0.96, 12);

        public final double defaultEfficiency;
        public final double defaultBeltEfficiency;
        public final int defaultLobes;

        Type(double defaultEfficiency, double defaultBeltEfficiency, int defaultLobes) {
            this.defaultEfficiency = defaultEfficiency;
            this.defaultBeltEfficiency = defaultBeltEfficiency;
            this.defaultLobes = defaultLobes;
        }

        public boolean positiveDisplacement() { return this != CENTRIFUGAL; }
    }

    public Supercharger {
        Objects.requireNonNull(type, "type");
        if (!(pulleyRatio > 0) || !(maxPressureRatio > 1) || lobes < 2) {
            throw new IllegalArgumentException("Supercharger: positive pulley ratio, pressure ratio > 1, at least 2 lobes");
        }
        if (!(polytropicEfficiency > 0 && polytropicEfficiency <= 1)
                || !(beltEfficiency > 0 && beltEfficiency <= 1)
                || !(intercoolerEffectiveness >= 0 && intercoolerEffectiveness < 1)) {
            throw new IllegalArgumentException("Supercharger efficiencies out of range");
        }
    }

    /** Full-load pressure ratio delivered at {@code rpm} for an engine with {@code revLimitRpm} (with zero exhaust lag). */
    public double fullLoadPressureRatio(double rpm, double revLimitRpm) {
        double r = Math.max(0, rpm);
        double redline = Math.max(1500, revLimitRpm);
        double span = maxPressureRatio - 1.0;
        double pulleyScale = Math.clamp(pulleyRatio / 2.0, 0.4, 2.0);
        if (type.positiveDisplacement()) {
            // Positive-displacement blowers leak slightly at cranking/idle, then deliver a flat plateau from ~1200 rpm up
            double seal = Math.clamp((r - 350.0) / 900.0, 0.0, 1.0);
            double volumetricCurve = seal * (0.86 + 0.14 * Math.sin(Math.PI * Math.clamp(r / redline, 0, 1)));
            double target = 1.0 + span * pulleyScale * volumetricCurve;
            return Math.min(maxPressureRatio, Math.max(1.0, target));
        }
        // Centrifugal compressor: head scales with impeller tip speed squared (rpm * pulleyRatio)^2
        double uNorm = (r / redline) * pulleyScale;
        return Math.min(maxPressureRatio, 1.0 + span * Math.min(1.0, uNorm * uNorm));
    }

    /** Target pressure ratio accounting for the light-throttle bypass valve ({@code throttle} in {@code [0, 1]}). */
    public double pressureRatioAt(double rpm, double revLimitRpm, double throttle) {
        double full = fullLoadPressureRatio(rpm, revLimitRpm);
        double t = Math.clamp(throttle, 0, 1);
        double bypassClose = Math.clamp((t - 0.20) / 0.55, 0, 1);
        return 1.0 + (full - 1.0) * bypassClose;
    }

    /** Charge temperature after compressor heating and optional intercooler, K. */
    public double chargeK(double ratio, double inletK, double coolantK) {
        double t2 = ratio <= 1 ? inletK : Turbomachinery.compressorExitTemperature(ratio, polytropicEfficiency, inletK);
        return t2 - intercoolerEffectiveness * Math.max(0, t2 - coolantK);
    }

    /**
     * Mechanical shaft power drawn from the crankshaft (W) at air flow {@code airKgPerS}, active pressure ratio
     * {@code ratio}, inlet temperature {@code inletK} and crank speed {@code rpm}. Includes parasitic unloaded windage
     * even when the bypass valve is open.
     */
    public double parasiticPowerW(double airKgPerS, double ratio, double inletK, double rpm) {
        double r = Math.max(0, rpm);
        double kr = r / 1000.0;
        // Unloaded rotor windage + belt/bearing friction (W)
        double windage = (type == Type.ROOTS ? 110.0 : type == Type.TWIN_SCREW ? 95.0 : 55.0) * pulleyRatio * kr * kr * 0.35;
        if (ratio <= 1.0 || airKgPerS <= 0.0) { return windage; }
        double workPerKg = Turbomachinery.compressorWork(ratio, polytropicEfficiency, inletK);
        return windage + airKgPerS * workPerKg / beltEfficiency;
    }

    /** Fundamental rotor lobe-passing / impeller whine frequency (Hz) at crank speed {@code rpm}. */
    public double whineHz(double rpm) {
        return Math.max(0, rpm) / 60.0 * pulleyRatio * lobes;
    }
}
