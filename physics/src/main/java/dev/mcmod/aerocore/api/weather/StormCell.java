package dev.mcmod.aerocore.api.weather;

import dev.mcmod.aerocore.api.Vec3d;

import java.util.Objects;

/**
 * 0.45 M2: A single moving mesoscale weather cell (squall line, supercell thunderstorm, dense fog bank, or gale front).
 * Pure immutable math so server simulation, client fog/rain/lightning, weather radar, ATIS, and sea swell all evaluate
 * the exact same cell field at game time {@code t} (s).
 */
public record StormCell(long id, Kind kind,
                        double originX, double originZ,
                        double velocityX, double velocityZ,
                        double radiusM, double baseY, double topY,
                        double peakIntensity, double peakRainMmH, double peakWindMps,
                        double peakUpdraftMps, double minVisibilityM,
                        double spawnTimeS, double lifetimeS) {

    public enum Kind {
        /** Fast-moving convective rain shaft with leading gust front and moderate lightning. */
        SQUALL,
        /** Rotating severe thunderstorm with cyclonic winds, microburst shear, hail-core dBZ, heavy waves & lightning. */
        SUPERCELL,
        /** Low-altitude advection / radiation fog bank: calm winds, ultra-low visibility (40-150 m). */
        FOG_BANK,
        /** Broad strong wind & crosswind belt with vertical shear and large ocean swells. */
        GALE
    }

    /** Evaluated weather contribution of a cell (or combined field) at one world point and time. */
    public record Sample(Vec3d windDeltaMps, double verticalDeltaMps, double rainMmH, float reflectivityDbz,
                         double visibilityM, double turbulenceSigmaMps, double swellHsBonusM,
                         double pressureDropPa, double lightningPerMin, double windShearPerS, double intensity) {
        public static final Sample CLEAR = new Sample(Vec3d.ZERO, 0, 0, 0f, 20_000, 0, 0, 0, 0, 0, 0);

        /** Aviation-style severity tier 0 (clear) .. 4 (extreme supercell). */
        public int severity() {
            if (intensity < 0.08 && visibilityM > 4000) { return 0; }
            if (reflectivityDbz >= 50 || windDeltaMps.length() >= 22 || visibilityM < 80) { return 4; }
            if (reflectivityDbz >= 40 || windDeltaMps.length() >= 15 || visibilityM < 250) { return 3; }
            if (reflectivityDbz >= 25 || windDeltaMps.length() >= 9 || visibilityM < 900) { return 2; }
            return 1;
        }
    }

    public StormCell {
        Objects.requireNonNull(kind, "kind");
        if (!(radiusM > 10) || !Double.isFinite(radiusM)) { throw new IllegalArgumentException("radiusM must be > 10"); }
        if (!(peakIntensity >= 0 && peakIntensity <= 1.5) || !Double.isFinite(peakIntensity)) { throw new IllegalArgumentException("peakIntensity out of range"); }
        if (!(minVisibilityM >= 15) || !Double.isFinite(minVisibilityM)) { throw new IllegalArgumentException("minVisibilityM must be >= 15"); }
    }

    /** Convenience factory using realistic preset characteristics for a {@link Kind}. */
    public static StormCell preset(long id, Kind kind, double x, double z, double vx, double vz,
                                   double radiusM, double intensity, double spawnTimeS, double lifetimeS) {
        double k = Math.clamp(intensity, 0.1, 1.2);
        return switch (kind) {
            case SQUALL -> new StormCell(id, kind, x, z, vx, vz, radiusM, 90, 950,
                    k, 38 * k, 16 * k, 7 * k, Math.max(180, 900 - 650 * k), spawnTimeS, lifetimeS);
            case SUPERCELL -> new StormCell(id, kind, x, z, vx, vz, radiusM, 75, 1600,
                    k, 92 * k, 28 * k, 15 * k, Math.max(90, 600 - 480 * k), spawnTimeS, lifetimeS);
            case FOG_BANK -> new StormCell(id, kind, x, z, vx, vz, radiusM, -64, 230,
                    k, 0.2 * k, 1.2 * k, 0.2 * k, Math.max(38, 320 - 270 * k), spawnTimeS, lifetimeS);
            case GALE -> new StormCell(id, kind, x, z, vx, vz, radiusM, 0, 1200,
                    k, 12 * k, 24 * k, 3.5 * k, Math.max(450, 4000 - 3000 * k), spawnTimeS, lifetimeS);
        };
    }

    public double centerX(double t) { return originX + velocityX * (t - spawnTimeS); }
    public double centerZ(double t) { return originZ + velocityZ * (t - spawnTimeS); }
    public double driftSpeedMps() { return Math.hypot(velocityX, velocityZ); }

    /** Persistent cells use {@code lifetimeS <= 0}. */
    public boolean persistent() { return lifetimeS <= 0; }

    public boolean isAlive(double t) {
        if (persistent()) { return true; }
        double age = t - spawnTimeS;
        return age >= 0 && age < lifetimeS;
    }

    /** Smooth [0..1] lifecycle factor (ramp-up, mature plateau, decay). */
    public double lifeFactor(double t) {
        if (persistent()) { return 1.0; }
        double age = t - spawnTimeS;
        if (age <= 0 || age >= lifetimeS) { return 0.0; }
        double u = age / lifetimeS;
        return Math.pow(Math.sin(Math.PI * u), 0.55);
    }

    /** Marshall-Palmer radar reflectivity factor (dBZ) from rain rate R (mm/h). */
    public static float rainToDbz(double rainMmH) {
        if (rainMmH <= 0.05) { return 0f; }
        double z = 200.0 * Math.pow(rainMmH, 1.6);
        return (float) Math.clamp(10.0 * Math.log10(z), 0.0, 70.0);
    }

    /** Evaluates this cell's weather contribution at world coordinates {@code (x, y, z)} and time {@code t} (s). */
    public Sample sample(double x, double y, double z, double t, double clearVisibilityM) {
        double life = lifeFactor(t);
        if (life <= 1e-4) { return Sample.CLEAR; }
        double dx = x - centerX(t);
        double dz = z - centerZ(t);
        double rNorm = Math.hypot(dx, dz) / radiusM;
        if (rNorm >= 1.85) { return Sample.CLEAR; }

        // Vertical containment factor: fades smoothly above storm top (and above fog layer cap).
        double vert = verticalEnvelope(y);
        if (vert <= 1e-4) { return Sample.CLEAR; }

        double core = Math.exp(-2.1 * rNorm * rNorm);
        double envelope = rNorm < 1.85 ? Math.pow(Math.max(0.0, 1.0 - Math.pow(rNorm / 1.85, 2)), 1.5) : 0.0;
        double strength = peakIntensity * life * vert;

        // Drift direction unit vector (fallback +X when stationary).
        double dLen = Math.hypot(velocityX, velocityZ);
        double fx = dLen > 1e-4 ? velocityX / dLen : 1.0;
        double fz = dLen > 1e-4 ? velocityZ / dLen : 0.0;

        // Radial unit vector outward from cell centre.
        double dist = Math.hypot(dx, dz);
        double rx = dist > 1e-4 ? dx / dist : fx;
        double rz = dist > 1e-4 ? dz / dist : fz;

        double wx = 0, wz = 0, wy = 0, shear = 0, turb = 0, swell = 0, pDrop = 0, lightning = 0;
        double rain = peakRainMmH * life * core * precipitationVertical(y);

        switch (kind) {
            case SQUALL -> {
                // Outflow gust front peaking near r = 0.55..0.85 ahead of the rain shaft.
                double ahead = dx * fx + dz * fz;
                double frontBoost = ahead > 0 ? 1.0 + 0.45 * Math.exp(-Math.pow((rNorm - 0.65) / 0.35, 2)) : 0.75;
                double wMag = peakWindMps * life * envelope * frontBoost * vert;
                double outShare = 0.35 * Math.sin(Math.min(1.0, rNorm) * Math.PI);
                wx = wMag * (fx * (1 - outShare) + rx * outShare);
                wz = wMag * (fz * (1 - outShare) + rz * outShare);
                // Leading warm updraft + cold downdraft under rain core.
                wy = peakUpdraftMps * life * vert * (ahead > 0.25 * radiusM ? 0.65 * envelope : -0.85 * core);
                turb = 4.8 * strength * (0.4 * envelope + 0.6 * core);
                swell = 2.6 * peakIntensity * life * Math.max(core, 0.55 * envelope);
                pDrop = 450 * peakIntensity * life * core;
                lightning = 4.5 * peakIntensity * life * core;
                shear = 0.045 * peakIntensity * life * envelope;
            }
            case SUPERCELL -> {
                // Cyclonic Rankine vortex (CCW in northern hemisphere) + microburst radial outflow near ground.
                double rCore = 0.42;
                double tangFactor = rNorm <= rCore ? (rNorm / rCore) : Math.pow(rCore / rNorm, 0.85) * envelope;
                double tx = -rz, tz = rx;
                double wTang = peakWindMps * life * tangFactor * vert;
                double lowFactor = y < baseY + 60 ? 1.0 - Math.clamp((y - baseY) / 120.0, 0.0, 1.0) : 0.0;
                double wOut = 0.48 * peakWindMps * life * lowFactor * Math.sin(Math.min(1.0, rNorm) * Math.PI);
                wx = wTang * tx + wOut * rx + 0.28 * velocityX * core * life;
                wz = wTang * tz + wOut * rz + 0.28 * velocityZ * core * life;
                // Strong central updraft aloft, intense downdraft ring / microburst below cloud base.
                if (rNorm < 0.45 && y >= baseY * 0.6) {
                    wy = peakUpdraftMps * life * (1.0 - rNorm / 0.45) * vert;
                } else {
                    wy = -0.80 * peakUpdraftMps * life * Math.exp(-Math.pow((rNorm - 0.58) / 0.35, 2)) * vert;
                }
                turb = 8.5 * strength * (0.45 * envelope + 0.75 * core);
                swell = 4.8 * peakIntensity * life * Math.max(core, 0.65 * envelope);
                pDrop = 1350 * peakIntensity * life * core;
                lightning = 14.0 * peakIntensity * life * core;
                shear = 0.095 * peakIntensity * life * Math.max(tangFactor, core);
            }
            case FOG_BANK -> {
                wx = peakWindMps * life * envelope * fx * vert;
                wz = peakWindMps * life * envelope * fz * vert;
                wy = 0.0;
                turb = 0.35 * strength * envelope;
                swell = 0.0;
                pDrop = 60 * peakIntensity * life * core;
                lightning = 0.0;
                shear = 0.005 * peakIntensity * life * envelope;
            }
            case GALE -> {
                // Strong broad belt with altitude shear (stronger aloft).
                double altBoost = 1.0 + 0.35 * Math.clamp((y - 64.0) / 400.0, 0.0, 1.0);
                double wMag = peakWindMps * life * envelope * altBoost * vert;
                wx = wMag * fx;
                wz = wMag * fz;
                wy = peakUpdraftMps * life * 0.35 * Math.sin(rNorm * Math.PI * 2.0) * envelope * vert;
                turb = 4.2 * strength * envelope;
                swell = 3.8 * peakIntensity * life * envelope;
                pDrop = 750 * peakIntensity * life * envelope;
                lightning = 0.6 * peakIntensity * life * core;
                shear = 0.055 * peakIntensity * life * envelope;
            }
        }

        // Logarithmic optical visibility inside the cell (broad plateau inside fog banks).
        double fogProfile = kind == Kind.FOG_BANK ? Math.pow(envelope, 0.65) : Math.max(core, 0.35 * envelope);
        double visBlend = Math.clamp(fogProfile * life * vert * Math.min(1.0, peakIntensity), 0.0, 1.0);
        double logVis = Math.log(clearVisibilityM) + visBlend * (Math.log(minVisibilityM) - Math.log(clearVisibilityM));
        double vis = Math.exp(logVis);

        double localIntensity = Math.clamp(strength * (kind == Kind.FOG_BANK || kind == Kind.GALE ? envelope : Math.max(core, 0.45 * envelope)), 0.0, 1.2);
        return new Sample(new Vec3d(wx, 0, wz), wy, rain, rainToDbz(rain), vis, turb, swell, pDrop, lightning, shear, localIntensity);
    }

    private double verticalEnvelope(double y) {
        if (y > topY + 250) { return 0.0; }
        if (y > topY) { return Math.max(0.0, 1.0 - (y - topY) / 250.0); }
        if (kind == Kind.FOG_BANK && y > topY - 40) { return Math.clamp((topY - y) / 40.0, 0.0, 1.0); }
        return 1.0;
    }

    private double precipitationVertical(double y) {
        // Rain falls beneath and inside the lower two-thirds of the storm column.
        double precipTop = baseY + 0.72 * Math.max(100, topY - baseY);
        if (y <= precipTop) { return 1.0; }
        return Math.max(0.0, 1.0 - (y - precipTop) / 180.0);
    }
}
