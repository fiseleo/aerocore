package dev.mcmod.aerocore.api.acoustics;

/**
 * Procedural railway acoustic synthesizer (0.44, M6): steel wheel-on-rail rolling hum, periodic welded/jointed
 * rail-joint {@code clack-clack} at bogie wheelbase spacing, 3-chime locomotive air horn chord (C♯4–E4–A4, Nathan K3
 * inspired) and Westinghouse air-brake pipe release hiss.
 */
public final class RailNoise implements Voice {
    private volatile double speedMps;
    private volatile double railLengthM = 18.0;
    private volatile double horn;
    private volatile double brakeHiss;

    private double distM;
    private double clackAge = 1.0;
    private double humPhase;
    private double h1, h2, h3;
    private int rng = 0x1234567;

    public void set(double speedMps, double horn01, double brakeHiss01) {
        this.speedMps = Math.abs(speedMps);
        this.horn = Math.clamp(horn01, 0.0, 1.0);
        this.brakeHiss = Math.clamp(brakeHiss01, 0.0, 1.0);
    }

    public void setRailLengthM(double lenM) { this.railLengthM = Math.max(4.0, lenM); }

    private float noise() {
        rng = rng * 1664525 + 1013904223;
        return ((rng >> 9) & 0xFFFF) / 32768f - 1f;
    }

    @Override public void render(float[] out, int offset, int n) {
        double dt = 1.0 / RATE;
        double v = speedMps, rl = railLengthM, hn = horn, hs = brakeHiss;
        double humFreq = 55.0 + v * 3.8;
        double humAmp = Math.min(0.28, v * 0.008);
        for (int i = 0; i < n; i++) {
            float s = 0f;
            if (v > 0.3) {
                humPhase += 2.0 * Math.PI * humFreq * dt;
                s += (float) (humAmp * (0.65 * Math.sin(humPhase) + 0.35 * noise()));
                distM += v * dt;
                if (distM >= rl) {
                    distM -= rl;
                    clackAge = 0.0;
                }
                if (clackAge < 0.14) {
                    double doubleTap = (clackAge < 0.045) ? Math.exp(-clackAge * 90.0)
                            : (clackAge > 0.075 && clackAge < 0.12) ? Math.exp(-(clackAge - 0.075) * 90.0) : 0.0;
                    s += (float) (Math.min(0.45, v * 0.025) * doubleTap * (0.6 * noise() + 0.4 * Math.sin(clackAge * 1800.0)));
                    clackAge += dt;
                }
            }
            if (hn > 0.01) {
                h1 += 2.0 * Math.PI * 277.18 * dt; // C#4
                h2 += 2.0 * Math.PI * 329.63 * dt; // E4
                h3 += 2.0 * Math.PI * 440.00 * dt; // A4
                double chord = (Math.sin(h1) + Math.sin(h2) + Math.sin(h3)
                        + 0.25 * (Math.sin(2 * h1) + Math.sin(2 * h2) + Math.sin(2 * h3))) / 3.75;
                s += (float) (0.55 * hn * chord);
            }
            if (hs > 0.01) {
                s += (float) (0.28 * hs * noise());
            }
            out[offset + i] = Math.clamp(s, -1f, 1f);
        }
    }
}
