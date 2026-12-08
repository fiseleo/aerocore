package dev.mcmod.aerocore.api.engine;

import java.util.Objects;

/**
 * Pure two-stroke port scavenging correlations (0.45) after Heywood (1988, section 6.6) and Benson &amp; Whitehouse:
 * blends ideal displacement scavenging with isothermal perfect mixing ({@code 1 - exp(-Lambda)}) according to port layout,
 * plus scavenging blower / crankcase pumping parasitic MEP.
 * <ul>
 *   <li>{@link Mode#UNIFLOW}: opposed-piston or intake-port/exhaust-port straight-through flow with exhaust crank phase
 *       lead (e.g. Napier Deltic, ~20 deg lead): high purity, centrifugal/Roots scavenge blower driven off the crank.</li>
 *   <li>{@link Mode#SPLIT_SINGLE}: U-loop asymmetric port timing where twin parallel bores share one combustion chamber
 *       (Twingle, ~15 deg exhaust piston lead): markedly less fresh-charge short-circuiting than symmetric cross/loop ports.</li>
 * </ul>
 */
public final class TwoStrokeScavenging {
    private TwoStrokeScavenging() {}

    /** Port scavenging family and its displacement-vs-mixing weight and default exhaust crank lead (deg). */
    public enum Mode {
        /** Opposed-piston straight-through uniflow (e.g. Deltic): 70% displacement-like, ~20 deg exhaust phase lead. */
        UNIFLOW(0.70, 20.0, 0.88, 1.32),
        /** Twin-bore shared-chamber asymmetric U-loop (split-single / Twingle): 48% displacement-like, ~15 deg lead. */
        SPLIT_SINGLE(0.48, 15.0, 0.78, 1.15);

        public final double displacementWeight;
        public final double exhaustLeadDeg;
        public final double referencePeakFactor;
        public final double nominalDeliveryRatio;

        Mode(double displacementWeight, double exhaustLeadDeg, double referencePeakFactor, double nominalDeliveryRatio) {
            this.displacementWeight = displacementWeight;
            this.exhaustLeadDeg = exhaustLeadDeg;
            this.referencePeakFactor = referencePeakFactor;
            this.nominalDeliveryRatio = nominalDeliveryRatio;
        }
    }

    /**
     * Scavenging efficiency {@code eta_sc} (mass fraction of trapped cylinder charge that is fresh air/mixture), in {@code [0, 1]},
     * as a function of delivery ratio {@code Lambda = delivered / (rho_ref * V_d)}.
     */
    public static double scavengingEfficiency(Mode mode, double deliveryRatio) {
        Objects.requireNonNull(mode, "mode");
        double lam = Math.max(0, deliveryRatio);
        double idealDisplacement = Math.min(1.0, lam);
        double perfectMixing = 1.0 - Math.exp(-lam);
        double w = mode.displacementWeight;
        return Math.clamp(w * idealDisplacement + (1.0 - w) * perfectMixing, 0.0, 1.0);
    }

    /**
     * Trapping efficiency {@code eta_tr} (fraction of delivered charge retained inside the cylinder after port closure),
     * bounded in {@code (0, 1]}. For spark-ignition port/carburetted two-strokes, {@code 1 - eta_tr} represents fresh
     * charge lost down the exhaust before port closing.
     */
    public static double trappingEfficiency(Mode mode, double deliveryRatio) {
        double lam = Math.max(1e-6, deliveryRatio);
        return Math.clamp(scavengingEfficiency(mode, lam) / lam, 0.0, 1.0);
    }

    /**
     * Effective delivery ratio across load ({@code manifoldRatio}) and mean piston speed {@code meanPistonSpeedMps}:
     * peaks near mid-speed port resonance and rolls off at high piston speed due to reduced blowdown time-area.
     */
    public static double deliveryRatio(Mode mode, double meanPistonSpeedMps, double manifoldRatio) {
        Objects.requireNonNull(mode, "mode");
        double sp = Math.max(0.5, meanPistonSpeedMps);
        double load = Math.clamp(manifoldRatio, 0.15, 3.5);
        double speedOpt = mode == Mode.UNIFLOW ? 11.5 : 10.0;
        double width = mode == Mode.UNIFLOW ? 14.0 : 10.5;
        double speedCurve = Math.exp(-Math.pow((sp - speedOpt) / width, 2) * 0.45);
        double loadScale = mode == Mode.UNIFLOW ? 0.65 + 0.45 * Math.min(load, 2.5) : 0.35 + 0.65 * Math.min(load, 1.8);
        return Math.max(0.12, mode.nominalDeliveryRatio * speedCurve * loadScale);
    }

    /**
     * Ratio of two-stroke net IMEP per firing event to an equivalent four-stroke cycle baseline (accounts for effective
     * compression stroke lost to ports plus scavenging purity). Note that firing every crank revolution ({@code 2x} rate)
     * yields {@code ~1.45-1.75x} total specific output for uniflow and {@code ~1.30-1.55x} for split-single over a
     * naturally aspirated four-stroke of equal bore, stroke and cylinder count.
     */
    public static double imepFactor(Mode mode, double meanPistonSpeedMps, double manifoldRatio) {
        double lam = deliveryRatio(mode, meanPistonSpeedMps, manifoldRatio);
        double etaSc = scavengingEfficiency(mode, lam);
        // Port height reduces effective expansion/compression stroke (~15% uniflow, ~20% split-single)
        double strokeUtil = mode == Mode.UNIFLOW ? 0.85 : 0.80;
        return Math.clamp(strokeUtil * (0.20 + 0.88 * etaSc), 0.18, 1.0);
    }

    /**
     * Fuel-flow multiplier relative to trapped burned fuel: direct-injection / diesel two-strokes scavenge with pure air
     * (no short-circuited fuel = {@code 1.0}); premixed port/carburetted spark two-strokes lose a share of unburnt mixture
     * governed by {@link #trappingEfficiency}.
     */
    public static double fuelShortCircuitMultiplier(Mode mode, double deliveryRatio, boolean pureAirScavenge) {
        if (pureAirScavenge) { return 1.0; }
        double trap = Math.max(0.58, trappingEfficiency(mode, deliveryRatio));
        // Asymmetric port timing cuts short-circuit loss noticeably compared to symmetric ports
        return 1.0 + 0.45 * (1.0 / trap - 1.0);
    }

    /**
     * Parasitic scavenging blower or crankcase-pump mean effective pressure, Pa.
     * Uniflow diesels carry a crank-driven centrifugal/Roots blower (~25-75 kPa MEP depending on speed and pressure ratio);
     * split-single uses crankcase/piston-underside pumping (~14-42 kPa MEP).
     */
    public static double blowerMepPa(Mode mode, double meanPistonSpeedMps, double ambientPa) {
        Objects.requireNonNull(mode, "mode");
        double sp = Math.max(0, meanPistonSpeedMps);
        double pScale = Math.max(0.1, ambientPa / 101325.0);
        if (mode == Mode.UNIFLOW) {
            return pScale * (18_000.0 + 380.0 * sp * sp);
        }
        return pScale * (11_000.0 + 240.0 * sp * sp);
    }
}
