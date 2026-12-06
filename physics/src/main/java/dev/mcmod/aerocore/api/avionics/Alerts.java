package dev.mcmod.aerocore.api.avionics;

import dev.mcmod.aerocore.api.acoustics.Voice;

/**
 * Cockpit GPWS (Ground Proximity Warning System), stall and decision-height alert evaluator + procedural audio
 * warning tone synthesizer (0.44, M5).
 */
public final class Alerts {
    private Alerts() {}

    public enum Level { NONE, ADVISORY, CAUTION, WARNING }

    public enum Code {
        NONE(Level.NONE, ""),
        MINIMUMS(Level.ADVISORY, "MINIMUMS"),
        BANK_ANGLE(Level.CAUTION, "BANK ANGLE"),
        SINK_RATE(Level.CAUTION, "SINK RATE"),
        TERRAIN(Level.CAUTION, "TERRAIN"),
        STALL(Level.WARNING, "STALL"),
        PULL_UP(Level.WARNING, "PULL UP");

        public final Level level;
        public final String callout;

        Code(Level level, String callout) {
            this.level = level;
            this.callout = callout;
        }
    }

    /**
     * Evaluates highest-priority active warning (ICAO / TSO-C151 GPWS envelopes):
     * <ul>
     * <li>Mode 1 {@code PULL_UP} / {@code SINK_RATE}: excessive descent rate relative to radar AGL.</li>
     * <li>{@code STALL}: airborne below {@code stallSpeedMps * 1.08} or AoA exceeding {@code stallAoaDeg * 0.90}.</li>
     * <li>{@code BANK_ANGLE}: bank exceeding 40° below 150 m AGL (or 55° anywhere).</li>
     * <li>{@code MINIMUMS}: passing within ±3 m of decision height {@code decisionHeightM} while descending.</li>
     * </ul>
     */
    public static Code evaluate(boolean airborne, double aglM, double verticalSpeedMps, double iasMps,
                                double stallSpeedMps, double aoaDeg, double stallAoaDeg,
                                double bankDeg, double decisionHeightM) {
        if (!airborne || aglM < 2.5) { return Code.NONE; }
        double sinkMps = -verticalSpeedMps;
        // Mode 1 PULL UP envelope (severe time-to-impact < 6 s below 250 m AGL)
        if (aglM < 250.0 && sinkMps > 6.5 && (aglM / sinkMps) < 6.5) {
            return Code.PULL_UP;
        }
        // Stall warning (fixed-wing; pass stallSpeedMps = 0 for helicopters)
        if (stallSpeedMps > 0 && (iasMps < stallSpeedMps * 1.08 || Math.abs(aoaDeg) > stallAoaDeg * 0.90)) {
            return Code.STALL;
        }
        // Mode 1 SINK RATE caution
        if (aglM < 300.0 && sinkMps > 5.0 && (aglM / sinkMps) < 11.0) {
            return Code.SINK_RATE;
        }
        // Mode 2 low-altitude terrain proximity at cruise speed
        if (aglM < 35.0 && iasMps > 35.0 && sinkMps > 1.5) {
            return Code.TERRAIN;
        }
        // Excessive bank angle
        if (Math.abs(bankDeg) > (aglM < 150.0 ? 40.0 : 55.0)) {
            return Code.BANK_ANGLE;
        }
        // Decision height callout window
        if (decisionHeightM > 5.0 && verticalSpeedMps < -0.5 && Math.abs(aglM - decisionHeightM) <= 3.0) {
            return Code.MINIMUMS;
        }
        return Code.NONE;
    }

    /** Procedural cockpit warning horn / GPWS whoop-whoop / chime {@link Voice}. */
    public static final class WarningVoice implements Voice {
        private volatile Code active = Code.NONE;
        private double t = 0.0;
        private double phase = 0.0;

        public void setAlert(Code code) {
            this.active = code == null ? Code.NONE : code;
        }

        @Override public void render(float[] out, int offset, int n) {
            Code c = active;
            if (c == Code.NONE) {
                java.util.Arrays.fill(out, offset, offset + n, 0f);
                t = 0.0;
                return;
            }
            double dt = 1.0 / RATE;
            for (int i = 0; i < n; i++) {
                double cycle = t % 0.6;
                double freq, amp;
                switch (c) {
                    case PULL_UP -> {
                        // Classic rising GPWS "whoop-whoop" frequency sweep 650 -> 1450 Hz
                        double u = (t % 0.32) / 0.32;
                        freq = 650.0 + 800.0 * u;
                        amp = u < 0.82 ? 0.50 : 0.0;
                    }
                    case STALL -> {
                        // Pulsed dual-harmonic stall cricket horn (1050 Hz, 8 Hz gate)
                        freq = 1050.0;
                        amp = ((t % 0.125) < 0.065) ? 0.45 : 0.0;
                    }
                    case SINK_RATE, TERRAIN, BANK_ANGLE -> {
                        // Two-tone amber caution chime
                        freq = cycle < 0.22 ? 880.0 : 660.0;
                        amp = cycle < 0.44 ? 0.32 : 0.0;
                    }
                    case MINIMUMS -> {
                        freq = 1200.0;
                        amp = cycle < 0.18 ? 0.25 * Math.exp(-cycle * 10.0) : 0.0;
                    }
                    default -> { freq = 0; amp = 0; }
                }
                phase += 2.0 * Math.PI * freq * dt;
                if (phase > 2.0 * Math.PI * 1000) { phase -= 2.0 * Math.PI * 1000; }
                out[offset + i] = (float) (amp * (Math.sin(phase) + (c == Code.STALL ? 0.35 * Math.sin(2.0 * phase) : 0.0)));
                t += dt;
            }
        }
    }
}
