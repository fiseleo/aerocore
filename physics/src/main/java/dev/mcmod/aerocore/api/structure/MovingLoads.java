package dev.mcmod.aerocore.api.structure;

import java.util.ArrayList;
import java.util.List;

/**
 * Traffic loads on bridges (0.48) and the envelope of a response as they cross.
 * <ul>
 * <li>EN 1991-2 Load Model 1 (4.3.2, α factors 1): notional lanes 3 m wide (4.2.3: a carriageway under 5.4 m holds one,
 * 5.4–6 m two of half its width, wider int(w / 3)); lane 1 a tandem of two 300 kN axles 1.2 m apart (wheels 2 m
 * across) and 9 kN/m², lane 2 2 × 200 kN and 2.5 kN/m², lane 3 2 × 100 kN and 2.5, further lanes and the remaining
 * area 2.5 kN/m². The tandem's values include the dynamic amplification.</li>
 * <li>AASHTO LRFD HL-93 (3.6.1.2): the design truck 35, 145, 145 kN, 4.3 m then 4.3–9.0 m apart, or the design tandem
 * 2 × 110 kN 1.2 m apart, with the lane load 9.3 kN/m over 3 m; the truck and tandem raised by IM = 33 % (3.6.2); the
 * lanes loaded together scaled by the multiple presence factors 1.2, 1.0, 0.85, 0.65 (3.6.1.1.2).</li>
 * <li>An envelope: the greatest and least of a response whose influence line (its value under a unit load at each
 * station) is known, as a train of axles crosses either way, plus a uniform load over the stretches where it adds.</li>
 * </ul>
 */
public final class MovingLoads {
    private MovingLoads() {}

    /** An axle: its distance behind the train's front (m) and its load (N). */
    public record Axle(double offsetM, double loadN) {}

    /** Notional lanes: how many, each one's width (m), and the remaining area's width (m). */
    public record Lanes(int count, double widthM, double remainingM) {}

    public static final double LANE_M = 3.0, LM1_REMAINING_PA = 2.5e3;
    public static final double HL93_LANE_NPM = 9.3e3, HL93_IMPACT = 0.33;

    public static Lanes notionalLanes(double carriagewayM) {
        if (!(carriagewayM > 0)) { throw new IllegalArgumentException("A carriageway has a width"); }
        if (carriagewayM < 5.4) { return new Lanes(1, Math.min(LANE_M, carriagewayM), Math.max(0, carriagewayM - LANE_M)); }
        if (carriagewayM < 6) { return new Lanes(2, carriagewayM / 2, 0); }
        int n = (int) Math.floor(carriagewayM / LANE_M);
        return new Lanes(n, LANE_M, carriagewayM - n * LANE_M);
    }

    /** LM1's tandem axle load (N) in lane i (0 the first). */
    public static double lm1AxleN(int lane) { return lane == 0 ? 300e3 : lane == 1 ? 200e3 : lane == 2 ? 100e3 : 0; }

    /** LM1's uniform load (Pa) in lane i. */
    public static double lm1UdlPa(int lane) { return lane == 0 ? 9e3 : 2.5e3; }

    /** LM1's tandem in lane i: two axles 1.2 m apart. */
    public static List<Axle> lm1Tandem(int lane) { double p = lm1AxleN(lane); return List.of(new Axle(0, p), new Axle(1.2, p)); }

    /** The HL-93 design truck with a rear axle spacing (4.3–9.0 m; the shortest gives the greatest moments). */
    public static List<Axle> hl93Truck(double rearSpacingM) {
        if (!(rearSpacingM >= 4.3 && rearSpacingM <= 9.0)) { throw new IllegalArgumentException("The rear spacing is 4.3 to 9.0 m"); }
        return List.of(new Axle(0, 35e3), new Axle(4.3, 145e3), new Axle(4.3 + rearSpacingM, 145e3));
    }

    public static List<Axle> hl93Tandem() { return List.of(new Axle(0, 110e3), new Axle(1.2, 110e3)); }

    /** The multiple presence factor for a number of loaded lanes. */
    public static double multiplePresence(int lanes) { return lanes <= 1 ? 1.2 : lanes == 2 ? 1.0 : lanes == 3 ? 0.85 : 0.65; }

    /** A train scaled (IM, a lane's factor). */
    public static List<Axle> scaled(List<Axle> train, double factor) {
        List<Axle> out = new ArrayList<>(train.size());
        for (Axle a : train) { out.add(new Axle(a.offsetM(), a.loadN() * factor)); }
        return out;
    }

    /** The greatest and least response. */
    public record Envelope(double max, double min) {}

    /** The influence line's ordinate at x: linear between stations, 0 off them. */
    public static double ordinate(double[] stationsM, double[] ordinates, double x) {
        int n = stationsM.length;
        if (n == 0 || x < stationsM[0] || x > stationsM[n - 1]) { return 0; }
        int lo = 0, hi = n - 1;
        while (hi - lo > 1) { int mid = (lo + hi) >>> 1; if (stationsM[mid] <= x) { lo = mid; } else { hi = mid; } }
        double span = stationsM[hi] - stationsM[lo];
        if (span <= 0) { return ordinates[lo]; }
        double t = (x - stationsM[lo]) / span;
        return ordinates[lo] + t * (ordinates[hi] - ordinates[lo]);
    }

    /**
     * The envelope of a response with an influence line (stations ascending, m; ordinates per newton) under a train of
     * axles crossing either way (each axle put on each station in turn) and a uniform load (N/m) on the stretches where
     * it adds (the positive parts for the greatest, the negative for the least; split where the line crosses zero).
     */
    public static Envelope envelope(double[] stationsM, double[] ordinates, List<Axle> train, double uniformNpm) {
        if (stationsM.length != ordinates.length) { throw new IllegalArgumentException("One ordinate per station"); }
        for (int i = 1; i < stationsM.length; i++) { if (!(stationsM[i] >= stationsM[i - 1])) { throw new IllegalArgumentException("Stations ascend"); } }
        double max = 0, min = 0;
        for (int dir = -1; dir <= 1; dir += 2) {
            for (Axle lead : train) {
                for (double station : stationsM) {
                    double front = station - dir * lead.offsetM(), sum = 0;
                    for (Axle a : train) { sum += a.loadN() * ordinate(stationsM, ordinates, front + dir * a.offsetM()); }
                    max = Math.max(max, sum); min = Math.min(min, sum);
                }
            }
        }
        double pos = 0, neg = 0;
        for (int i = 1; i < stationsM.length; i++) {
            double x0 = stationsM[i - 1], x1 = stationsM[i], y0 = ordinates[i - 1], y1 = ordinates[i];
            if (y0 >= 0 && y1 >= 0) { pos += 0.5 * (y0 + y1) * (x1 - x0); }
            else if (y0 <= 0 && y1 <= 0) { neg += 0.5 * (y0 + y1) * (x1 - x0); }
            else {
                double xc = x0 + (x1 - x0) * y0 / (y0 - y1);
                double a0 = 0.5 * y0 * (xc - x0), a1 = 0.5 * y1 * (x1 - xc);
                if (a0 > 0) { pos += a0; } else { neg += a0; }
                if (a1 > 0) { pos += a1; } else { neg += a1; }
            }
        }
        return new Envelope(max + uniformNpm * pos, min + uniformNpm * neg);
    }
}
