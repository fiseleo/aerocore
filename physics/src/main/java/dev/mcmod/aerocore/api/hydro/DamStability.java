package dev.mcmod.aerocore.api.hydro;

/**
 * A concrete gravity dam's stability (0.48), a metre of its length, after USACE EM 1110-2-2200 (Gravity Dam Design, 1995)
 * and EM 1110-2-2100 (Stability Analysis of Concrete Structures, 2005): its weight, the water's thrust up- and downstream
 * and its weight on the sloping faces, the uplift under its base (linear from the pool's head at the heel to the
 * tailwater's at the toe, cut at a drain line by the drains' effectiveness), the sliding factor (c B + N tan φ) / ΣH,
 * the overturning factor about the toe, where the resultant meets the base and the pressures at heel and toe (no tension:
 * past the middle third the base lifts). Also an arch dam's thin-ring thickness γ h R / σ.
 */
public final class DamStability {
    private DamStability() {}

    public static final double CONCRETE_DENSITY = 2400, WATER_DENSITY = 1000, G = OpenChannel.G;

    /** A load case's least sliding factor and the share of the base, about its middle, the resultant must fall in. */
    public enum Condition {
        USUAL(2.0, 1.0 / 3), UNUSUAL(1.7, 0.5), EXTREME(1.3, 1.0);

        public final double slidingFs, baseShare;

        Condition(double slidingFs, double baseShare) {
            this.slidingFs = slidingFs;
            this.baseShare = baseShare;
        }
    }

    /**
     * A section: its height (m), its crest's width (m), its upstream face's batter and its downstream face's slope
     * (horizontal a metre of height, from the crest's downstream edge down to the toe).
     */
    public record Section(double heightM, double crestWidthM, double upstreamBatter, double downstreamSlope) {
        public double baseM() { return upstreamBatter * heightM + crestWidthM + downstreamSlope * heightM; }

        /** Its area (m²). */
        public double areaM2() { return heightM * (0.5 * upstreamBatter * heightM + crestWidthM + 0.5 * downstreamSlope * heightM); }
    }

    /**
     * What loads it: the pool and the tailwater over its base (m), the drains' effectiveness (0 none, 0.5 usual) and the
     * drain line's distance from the heel (m), the base's cohesion (Pa) and friction angle (°).
     */
    public record Loads(double poolM, double tailwaterM, double drainEffectiveness, double drainFromHeelM, double cohesionPa, double frictionDeg) {}

    /** The forces (N a metre), the factors, where the resultant meets the base (m from the toe) and the base's pressures (Pa). */
    public record Result(double weightN, double waterWeightN, double thrustN, double upliftN, double normalN,
                         double slidingFs, double overturningFs, double resultantFromToeM, double heelPa, double toePa, double baseM) {
        /** How far the resultant lies from the base's middle, over half the base (0 central, 1 at an edge). */
        public double eccentricityShare() { return Math.abs(baseM / 2 - resultantFromToeM) / (baseM / 2); }

        public boolean safe(Condition c) { return slidingFs >= c.slidingFs && eccentricityShare() <= c.baseShare + 1e-12 && normalN > 0; }
    }

    public static Result check(Section s, Loads l) {
        double h = Math.max(0, l.poolM()), t = Math.max(0, Math.min(l.tailwaterM(), h)), height = s.heightM();
        double bu = s.upstreamBatter() * height, c = s.crestWidthM(), bd = s.downstreamSlope() * height, base = bu + c + bd;
        double gc = CONCRETE_DENSITY * G, gw = WATER_DENSITY * G;
        // moments about the toe (x measured from the heel: an arm about the toe is base − x)
        double w = 0, mw = 0;
        double a1 = 0.5 * bu * height, a2 = c * height, a3 = 0.5 * bd * height;
        w += gc * a1; mw += gc * a1 * (base - 2 * bu / 3);
        w += gc * a2; mw += gc * a2 * (base - (bu + c / 2));
        w += gc * a3; mw += gc * a3 * (base - (bu + c + bd / 3));
        // the water's weight on the battered upstream face (up to the pool) and on the downstream slope (up to the tailwater)
        double ww = 0, mww = 0;
        if (bu > 0 && h > 0) {
            double hh = Math.min(h, height), xw = bu * hh / height;
            double tri = 0.5 * xw * hh, over = xw * Math.max(0, h - height);   // (and over its top when the pool overtops it)
            ww += gw * (tri + over); mww += gw * (tri * (base - xw / 3) + over * (base - xw / 2));
        }
        if (bd > 0 && t > 0) {
            double xt = s.downstreamSlope() * Math.min(t, height), area = 0.5 * xt * Math.min(t, height);
            ww += gw * area; mww += gw * area * (xt / 3);
        }
        // the thrusts on its faces (up to its top: an overtopping pool presses γ(h − y) down from h): the pool's
        // overturns, the tailwater's resists
        double yUp = Math.min(h, height), yDown = Math.min(t, height);
        double fUp = gw * (h * yUp - 0.5 * yUp * yUp), fDown = gw * (t * yDown - 0.5 * yDown * yDown);
        double thrust = fUp - fDown;
        double mOver = gw * (0.5 * h * yUp * yUp - yUp * yUp * yUp / 3), mResistWater = gw * (0.5 * t * yDown * yDown - yDown * yDown * yDown / 3);
        // the uplift: heads h at the heel, t at the toe, and at the drain line t + (1 − E)(h − t)(B − X)/B
        double x = Math.max(0, Math.min(base, l.drainFromHeelM())), e = Math.max(0, Math.min(1, l.drainEffectiveness()));
        double hd = t + (1 - e) * (h - t) * (base - x) / Math.max(base, 1e-9);
        double u1 = gw * 0.5 * (h + hd) * x, u2 = gw * 0.5 * (hd + t) * (base - x);
        // each trapezoid's centroid from its left end: L (a + 2b) / (3 (a + b))
        double c1 = (h + hd) > 0 ? x * (h + 2 * hd) / (3 * (h + hd)) : x / 2;
        double c2 = (hd + t) > 0 ? (base - x) * (hd + 2 * t) / (3 * (hd + t)) : (base - x) / 2;
        double uplift = u1 + u2;
        double mUplift = u1 * (base - c1) + u2 * (base - x - c2);
        double normal = w + ww - uplift;
        double friction = Math.tan(Math.toRadians(l.frictionDeg()));
        double sliding = thrust <= 0 ? Double.POSITIVE_INFINITY : normal <= 0 ? 0 : (l.cohesionPa() * base + normal * friction) / thrust;
        double resisting = mw + mww + mResistWater, overturning = mOver + mUplift;
        double overFs = overturning <= 0 ? Double.POSITIVE_INFINITY : resisting / overturning;
        double fromToe = normal <= 0 ? 0 : (resisting - overturning) / normal;
        double heel, toe;
        if (normal <= 0) { heel = toe = 0; }
        else {
            double ecc = base / 2 - fromToe;   // positive: toward the toe
            if (Math.abs(ecc) <= base / 6) {
                heel = normal / base * (1 - 6 * ecc / base);
                toe = normal / base * (1 + 6 * ecc / base);
            } else if (ecc > 0) {
                heel = 0;
                toe = fromToe > 0 ? 2 * normal / (3 * fromToe) : Double.POSITIVE_INFINITY;
            } else {
                double fromHeel = base - fromToe;
                toe = 0;
                heel = fromHeel > 0 ? 2 * normal / (3 * fromHeel) : Double.POSITIVE_INFINITY;
            }
        }
        return new Result(w, ww, thrust, uplift, normal, sliding, overFs, fromToe, heel, toe, base);
    }

    /** An arch dam's thickness (m) at a depth (m) under the pool for its radius (m) at an allowed stress (Pa): γ h R / σ. */
    public static double archThicknessM(double depthM, double radiusM, double allowedPa) { return WATER_DENSITY * G * depthM * radiusM / allowedPa; }

    /** An arch ring's stress (Pa) at a depth (m), radius and thickness (m). */
    public static double archStressPa(double depthM, double radiusM, double thicknessM) { return WATER_DENSITY * G * depthM * radiusM / thicknessM; }
}
