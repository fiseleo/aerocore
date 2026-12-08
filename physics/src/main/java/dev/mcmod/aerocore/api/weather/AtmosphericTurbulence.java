package dev.mcmod.aerocore.api.weather;

import dev.mcmod.aerocore.api.Vec3d;

/**
 * 0.45 M2: MIL-F-8785C inspired Dryden continuous atmospheric turbulence, crosswind decomposition,
 * and speed-of-sound thunder delay helpers.
 */
public final class AtmosphericTurbulence {
    private static final double GAMMA_R_AIR = 1.4 * 287.05287;

    private AtmosphericTurbulence() {}

    /** Instantaneous 3-axis turbulent gust velocity (m/s) and equivalent eddy shear rotation rate (rad/s). */
    public record Gust(Vec3d velocityMps, Vec3d eddyRateRadS) {
        public static final Gust ZERO = new Gust(Vec3d.ZERO, Vec3d.ZERO);
    }

    /** Runway / track wind components (m/s): headwind (+ ahead, - tailwind), crosswind (+ from starboard/right). */
    public record WindComponents(double headwindMps, double crosswindMps) {}

    /**
     * Evaluates deterministic frozen-field Dryden-spectrum turbulence (4 log-spaced spatial/temporal harmonics)
     * so both server vehicle dynamics and client camera/instrument vibration read identical gusts.
     */
    public static Gust sample(long seed, double x, double y, double z, double t,
                              double heightAglM, double meanWindMps, double stormSigmaMps) {
        double h = Math.clamp(heightAglM, 3.0, 2000.0);
        // MIL-F-8785C low-altitude vertical scale length Lw = h, lateral/longitudinal Lu = Lv = h / (0.177 + 0.000823*h)^1.2
        double lw = h < 305.0 ? h : 533.0;
        double denom = Math.pow(0.177 + 0.0027 * Math.min(h, 305.0), 1.2);
        double lu = h < 305.0 ? Math.min(533.0, h / Math.max(0.05, denom)) : 533.0;

        // Baseline mechanical boundary-layer sigma + convective storm turbulence sigma.
        double mechW = 0.08 * Math.max(0.0, meanWindMps) * (h < 305.0 ? 1.0 : Math.exp(-(h - 305.0) / 800.0));
        double sigmaW = Math.hypot(mechW, stormSigmaMps * 0.82);
        double sigmaH = Math.hypot(mechW / Math.max(0.45, Math.pow(0.177 + 0.0027 * Math.min(h, 305.0), 0.4)), stormSigmaMps);
        if (sigmaW < 0.05 && sigmaH < 0.05) { return Gust.ZERO; }

        double ux = 0, uy = 0, uz = 0;
        double rx = 0, ry = 0, rz = 0;
        double[] weights = {0.48, 0.30, 0.16, 0.09};
        double[] freqs = {1.0, 2.31, 5.17, 11.4};
        double p0 = (seed & 0xFFFFL) * 0.001;
        for (int k = 0; k < 4; k++) {
            double f = freqs[k];
            double w = weights[k];
            double kh = 2.0 * Math.PI * f / Math.max(22.0, lu * 0.35);
            double kv = 2.0 * Math.PI * f / Math.max(14.0, lw * 0.35);
            double wt = (0.55 + 0.06 * meanWindMps) * f * t;
            double ax = kh * x + 0.43 * kh * z + wt + p0 + k * 1.71;
            double az = kh * z - 0.37 * kh * x + 1.13 * wt + p0 * 1.3 + k * 2.53;
            double ay = kv * (0.7 * x + 0.7 * z) + 0.5 * kv * y + 1.29 * wt + p0 * 0.7 + k * 3.19;
            ux += w * Math.sin(ax);
            uz += w * Math.sin(az);
            uy += w * Math.sin(ay);
            // Curl-like angular eddy rate scales inversely with scale length (roll/pitch bumps for wings).
            double invL = f / Math.max(18.0, lw);
            rx += w * Math.cos(ay) * invL;
            ry += w * Math.cos(ax) * invL * 0.6;
            rz += w * Math.cos(az) * invL * 0.7;
        }
        // RMS normalization: sum(w^2 / 2) ~ 0.176 -> sqrt ~ 0.42
        double norm = 1.0 / 0.42;
        return new Gust(
                new Vec3d(ux * norm * sigmaH, uy * norm * sigmaW, uz * norm * sigmaH),
                new Vec3d(rx * norm * sigmaW * 0.35, ry * norm * sigmaH * 0.25, rz * norm * sigmaW * 0.30));
    }

    /** Decomposes horizontal wind (blowing-toward vector) relative to a heading (0 = +X, pi/2 = +Z). */
    public static WindComponents decompose(Vec3d windToward, double headingRad) {
        double fx = Math.cos(headingRad), fz = Math.sin(headingRad);
        double rx = -fz, rz = fx;
        // Wind blowing OPPOSITE our heading is positive headwind.
        double head = -(windToward.x() * fx + windToward.z() * fz);
        // Wind blowing FROM starboard (+r toward -r) is positive right crosswind.
        double cross = -(windToward.x() * rx + windToward.z() * rz);
        return new WindComponents(head, cross);
    }

    /** Speed-of-sound thunder propagation delay (s) for a lightning strike {@code distanceM} away at {@code temperatureK}. */
    public static double thunderDelaySeconds(double distanceM, double temperatureK) {
        double t = Math.clamp(temperatureK, 180.0, 340.0);
        double c = Math.sqrt(GAMMA_R_AIR * t);
        return Math.max(0.0, distanceM) / c;
    }
}
