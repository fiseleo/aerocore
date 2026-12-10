package dev.mcmod.aerocore.api.tunnel;

/**
 * Longitudinal ventilation of a road tunnel (0.48), after PIARC's Road Tunnels: Vehicle Emissions and Air Demand for
 * Ventilation (2019) and its design thresholds: what the traffic gives off (by the fuel it burns), the CO and visibility
 * limits, the air's flow along the tunnel in one dimension (jet fans' thrust, the traffic's piston effect and natural
 * draught against wall friction and the portals' losses), the transport of what is in the air from cell to cell, and
 * Kennedy's critical velocity that keeps a fire's smoke from backing up against the flow (Kennedy 1996, as in NFPA 502).
 * SI units: Pa, m/s, kg/m³, g/m³, W.
 */
public final class Ventilation {
    private Ventilation() {}

    /** PIARC's design limits: CO (ppm) in fluid traffic and to close the tunnel; the extinction coefficient K (1/m) in fluid and congested traffic and to close it. */
    public static final double CO_PPM_FLUID = 70, CO_PPM_CLOSE = 200, K_FLUID = 0.005, K_CONGESTED = 0.007, K_CLOSE = 0.012;
    /** The specific extinction of vehicle smoke (m²/g): K = 4.7 × PM (g/m³). */
    public static final double SPECIFIC_EXTINCTION = 4.7;
    public static final double AIR_DENSITY = 1.2, AIR_CP = 1005, G = 9.81;

    /** What a kilogram of fuel burnt gives off (g): CO, NOx, particulate matter. */
    public record Emission(double coG, double noxG, double pmG) {}

    /** Approximate factors for a modern fleet in tunnel driving (g per kg of fuel). */
    public enum Fuel {
        PETROL(new Emission(20, 1.5, 0.05)),
        DIESEL_CAR(new Emission(5, 10, 0.1)),
        DIESEL_TRUCK(new Emission(3, 6, 0.05)),
        /** An engine with no exhaust treatment: an old car's or a machine's. */
        UNTREATED(new Emission(150, 25, 1.5));

        public final Emission perKg;

        Fuel(Emission perKg) { this.perKg = perKg; }
    }

    /** CO's volume fraction (ppm) from its mass concentration (g/m³) at a temperature (K) and pressure (Pa). */
    public static double coPpm(double gPerM3, double temperatureK, double pressurePa) {
        return gPerM3 / 28.01 * 8.314462 * temperatureK / pressurePa * 1e6;
    }

    /** The extinction coefficient (1/m) of a concentration of particulate matter (g/m³). */
    public static double extinction(double pmGPerM3) { return SPECIFIC_EXTINCTION * pmGPerM3; }

    /** How far one sees (m) through an extinction coefficient: 3 / K, where the contrast falls to 5 %. */
    public static double visibilityM(double extinction) { return extinction <= 0 ? Double.POSITIVE_INFINITY : 3 / extinction; }

    /** A jet fan's thrust (N) installed: η ρ A_j v_j (v_j − v), its outlet area (m²) and jet speed, the tunnel's air speed, η its installation factor (0.7 to 0.9). */
    public static double jetFanThrustN(double density, double outletM2, double jetMs, double airMs, double installation) {
        return installation * density * outletM2 * jetMs * (jetMs - airMs);
    }

    /** The pressure (Pa) the wall's friction and the portals take from air at a speed: (ζ_in + ζ_out + λ L / D_h) ρ v |v| / 2. */
    public static double lossesPa(double density, double airMs, double lengthM, double hydraulicDiameterM, double friction, double entry, double exit) {
        return (entry + exit + friction * lengthM / hydraulicDiameterM) * density * airMs * Math.abs(airMs) / 2;
    }

    /** The traffic's piston effect (Pa): Σ ρ/2 (C_d A / A_t) (u − v)|u − v| over the vehicles (drag areas m², speeds m/s along the tunnel). */
    public static double pistonPa(double density, double airMs, double[] dragAreasM2, double[] speedsMs, double tunnelAreaM2) {
        double p = 0;
        for (int i = 0; i < dragAreasM2.length; i++) {
            double rel = speedsMs[i] - airMs;
            p += density / 2 * dragAreasM2[i] / tunnelAreaM2 * rel * Math.abs(rel);
        }
        return p;
    }

    /** The tunnel's air as one column: its length, section and hydraulic diameter (m), friction factor λ, portal loss coefficients. */
    public record Tube(double lengthM, double areaM2, double hydraulicDiameterM, double friction, double entry, double exit) {
        /** A typical road tunnel's: λ 0.02, an entry 0.5, an exit 1. */
        public static Tube road(double lengthM, double areaM2, double perimeterM) { return new Tube(lengthM, areaM2, 4 * areaM2 / perimeterM, 0.02, 0.5, 1.0); }
    }

    /**
     * The net push on the column (Pa) at an air speed: the fans' thrust over the section, the traffic, a natural draught
     * (positive along +x), less the losses.
     */
    public static double netPa(Tube t, double density, double airMs, double fanThrustN, double[] dragAreasM2, double[] speedsMs, double naturalPa) {
        return fanThrustN / t.areaM2() + pistonPa(density, airMs, dragAreasM2, speedsMs, t.areaM2()) + naturalPa
                - lossesPa(density, airMs, t.lengthM(), t.hydraulicDiameterM(), t.friction(), t.entry(), t.exit());
    }

    /** The steady air speed (m/s) the pushes settle at (bisection between −30 and 30 m/s). */
    public static double steadyMs(Tube t, double density, double fanThrustN, double[] dragAreasM2, double[] speedsMs, double naturalPa) {
        double lo = -30, hi = 30;
        for (int i = 0; i < 100; i++) {
            double mid = (lo + hi) / 2;
            if (netPa(t, density, mid, fanThrustN, dragAreasM2, speedsMs, naturalPa) > 0) { lo = mid; } else { hi = mid; }
        }
        return (lo + hi) / 2;
    }

    /** The column's air speed after a step (s): ρ L dv/dt = the net push (semi-implicit in the losses, stable at any step). */
    public static double step(Tube t, double density, double airMs, double dtS, double fanThrustN, double[] dragAreasM2, double[] speedsMs, double naturalPa) {
        double drive = netPa(t, density, airMs, fanThrustN, dragAreasM2, speedsMs, naturalPa)
                + lossesPa(density, airMs, t.lengthM(), t.hydraulicDiameterM(), t.friction(), t.entry(), t.exit());
        double k = (t.entry() + t.exit() + t.friction() * t.lengthM() / t.hydraulicDiameterM()) * density / 2;
        double mass = density * t.lengthM();
        // (v' - v) m / dt = drive - k |v| v'
        return (mass / dtS * airMs + drive) / (mass / dtS + k * Math.abs(airMs));
    }

    /**
     * Moves what is in the air along a tunnel of cells (g/m³ each, cellM long, section areaM2) for a step: first-order
     * upwind at the air's speed (the step split to keep the Courant number under 1), each cell's sources (g/s) added,
     * fresh air (inflow g/m³) coming in at the upwind portal. Returns the new concentrations.
     */
    public static double[] transport(double[] c, double cellM, double areaM2, double airMs, double dtS, double[] sourcesGPerS, double inflow) {
        int n = c.length, sub = Math.max(1, (int) Math.ceil(Math.abs(airMs) * dtS / cellM / 0.9));
        double dt = dtS / sub, cfl = Math.abs(airMs) * dt / cellM, add = dt / (cellM * areaM2);
        double[] a = c.clone(), b = new double[n];
        for (int s = 0; s < sub; s++) {
            for (int i = 0; i < n; i++) {
                double up = airMs >= 0 ? (i == 0 ? inflow : a[i - 1]) : (i == n - 1 ? inflow : a[i + 1]);
                b[i] = a[i] + cfl * (up - a[i]) + (sourcesGPerS == null ? 0 : sourcesGPerS[i] * add);
            }
            double[] t = a; a = b; b = t;
        }
        return a;
    }

    /**
     * Kennedy's critical velocity (m/s) for a fire of convective heat Q (W) in a tunnel of height H and section A, the
     * air at T₀ (K), on a grade (%; negative downhill along the flow): v_c = K_g K₁ (g H Q / (ρ c_p A T_f))^⅓,
     * T_f = Q / (ρ c_p A v_c) + T₀, K₁ = 0.606, K_g = 1 + 0.0374 |grade|^0.8 downhill (fixed point).
     */
    public static double criticalVelocityMs(double heatW, double heightM, double areaM2, double ambientK, double gradePct) {
        double kg = gradePct < 0 ? 1 + 0.0374 * Math.pow(-gradePct, 0.8) : 1, v = 3;
        for (int i = 0; i < 200; i++) {
            double tf = heatW / (AIR_DENSITY * AIR_CP * areaM2 * v) + ambientK;
            double next = kg * 0.606 * Math.cbrt(G * heightM * heatW / (AIR_DENSITY * AIR_CP * areaM2 * tf));
            if (Math.abs(next - v) < 1e-12) { v = next; break; }
            v = 0.5 * (v + next);
        }
        return v;
    }
}
