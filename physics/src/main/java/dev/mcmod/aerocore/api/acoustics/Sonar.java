package dev.mcmod.aerocore.api.acoustics;

import dev.mcmod.aerocore.api.Vec3d;

/**
 * Active and passive underwater sonar acoustics (0.44, M4).
 * <ul>
 * <li>Seawater sound absorption: <b>Thorp (1967)</b> empirical formula (dB/km vs frequency in kHz).</li>
 * <li>Transmission loss: spherical spreading {@code 20*log10(R)} transitioning smoothly to cylindrical spreading
 *     beyond {@code transitionM}, plus two-way or one-way Thorp absorption {@code alpha * R_km}.</li>
 * <li>Active echo level: {@code EL = SL - 2*TL + TS}; detection excess {@code SE = EL - (NL - DI) - DT}.</li>
 * <li>Passive signal-to-noise excess: {@code SE = SL_target - TL - (NL - DI) - DT}.</li>
 * <li>Synthesized active sonar ping {@link Voice} (decaying Gaussian-windowed sinusoid with optional faint echo).</li>
 * </ul>
 */
public final class Sonar {
    private Sonar() {}

    /** Nominal seawater sound speed (m/s). */
    public static final double SOUND_SPEED_MPS = 1_500.0;

    /** Thorp (1967) seawater attenuation coefficient (dB/km) as a function of frequency {@code freqKhz}. */
    public static double thorpDbPerKm(double freqKhz) {
        double f2 = Math.max(0.01, freqKhz);
        f2 *= f2;
        return 0.11 * f2 / (1.0 + f2)
                + 44.0 * f2 / (4100.0 + f2)
                + 2.75e-4 * f2
                + 0.003;
    }

    /** One-way acoustic transmission loss TL (dB) at range {@code rangeM} (&gt;= 1 m). */
    public static double transmissionLossDb(double rangeM, double freqKhz, double transitionM) {
        double r = Math.max(1.0, rangeM);
        double spread = transitionM > 1.0 && r > transitionM
                ? 20.0 * Math.log10(transitionM) + 10.0 * Math.log10(r / transitionM)
                : 20.0 * Math.log10(r);
        return spread + thorpDbPerKm(freqKhz) * (r * 0.001);
    }

    /** Active sonar equation: echo signal excess (dB; &gt;= 0 detected). */
    public static double activeSignalExcessDb(double sourceLevelDb, double targetStrengthDb, double noiseLevelDb,
                                              double directivityIndexDb, double detectionThresholdDb,
                                              double rangeM, double freqKhz, double transitionM) {
        double tl = transmissionLossDb(rangeM, freqKhz, transitionM);
        double echoLevel = sourceLevelDb - 2.0 * tl + targetStrengthDb;
        return echoLevel - (noiseLevelDb - directivityIndexDb) - detectionThresholdDb;
    }

    /** Passive sonar equation: narrowband/broadband signal excess (dB; &gt;= 0 detected). */
    public static double passiveSignalExcessDb(double targetSourceLevelDb, double noiseLevelDb,
                                               double directivityIndexDb, double detectionThresholdDb,
                                               double rangeM, double freqKhz, double transitionM) {
        double tl = transmissionLossDb(rangeM, freqKhz, transitionM);
        return targetSourceLevelDb - tl - (noiseLevelDb - directivityIndexDb) - detectionThresholdDb;
    }

    /** Contact returned by a sonar sweep (bearing in radians relative to sensor forward, clockwise positive). */
    public record Contact(String label, double rangeM, double bearingRad, double depthM,
                          double radialSpeedMps, double signalExcessDb, boolean active) {}

    /** Computes relative bearing (rad), range (m) and closing radial velocity (m/s, positive approaching). */
    public static Contact evaluateActive(String label, Vec3d sensorPos, Vec3d sensorVel, Vec3d sensorFwd, Vec3d sensorRight,
                                         Vec3d targetPos, Vec3d targetVel, double waterY,
                                         double sourceLevelDb, double targetStrengthDb, double noiseLevelDb,
                                         double directivityIndexDb, double freqKhz) {
        Vec3d d = targetPos.subtract(sensorPos);
        double range = d.length();
        double f = d.x() * sensorFwd.x() + d.z() * sensorFwd.z();
        double r = d.x() * sensorRight.x() + d.z() * sensorRight.z();
        double bearing = Math.atan2(r, f);
        double closing = range > 1e-6 ? sensorVel.subtract(targetVel).dot(d) / range : 0.0;
        double se = activeSignalExcessDb(sourceLevelDb, targetStrengthDb, noiseLevelDb, directivityIndexDb, 8.0, range, freqKhz, 250.0);
        return new Contact(label, range, bearing, Math.max(0.0, waterY - targetPos.y()), closing, se, true);
    }

    /** Two-way active Doppler frequency shift ratio {@code f_echo / f_tx} for closing speed {@code closingMps}. */
    public static double dopplerRatio(double closingMps) {
        double c = SOUND_SPEED_MPS;
        return (c + closingMps) / Math.max(100.0, c - closingMps);
    }

    /** Procedural active sonar ping {@link Voice} (call {@link #trigger(double)} when transmitting a pulse). */
    public static final class PingVoice implements Voice {
        private volatile double freqHz;
        private volatile double echoDelayS = -1.0;
        private volatile double echoGain = 0.0;
        private volatile int triggerSeq = 0;
        private int seenSeq = 0;
        private double ageS = 999.0;
        private double phase = 0.0;

        public PingVoice(double freqHz) {
            this.freqHz = Math.clamp(freqHz, 400.0, 12_000.0);
        }

        public void trigger(double echoRangeM, double echoStrength01) {
            this.echoDelayS = echoRangeM > 1.0 ? (2.0 * echoRangeM / SOUND_SPEED_MPS) : -1.0;
            this.echoGain = Math.clamp(echoStrength01, 0.0, 0.7);
            this.triggerSeq++;
        }

        @Override public void render(float[] out, int offset, int n) {
            int seq = triggerSeq;
            if (seq != seenSeq) {
                seenSeq = seq;
                ageS = 0.0;
                phase = 0.0;
            }
            double dt = 1.0 / RATE;
            double f = freqHz;
            double ed = echoDelayS;
            double eg = echoGain;
            for (int i = 0; i < n; i++) {
                float s = 0f;
                if (ageS < 1.2) {
                    double env = Math.min(1.0, ageS / 0.008) * Math.exp(-ageS * 4.8);
                    s += (float) (0.55 * env * Math.sin(phase));
                }
                if (ed > 0 && ageS >= ed && ageS < ed + 0.8) {
                    double t = ageS - ed;
                    double env = Math.min(1.0, t / 0.012) * Math.exp(-t * 6.0);
                    s += (float) (eg * 0.45 * env * Math.sin(phase * 1.003));
                }
                phase += 2.0 * Math.PI * f * dt;
                if (phase > 2.0 * Math.PI * 1000) { phase -= 2.0 * Math.PI * 1000; }
                ageS += dt;
                out[offset + i] = s;
            }
        }
    }
}
