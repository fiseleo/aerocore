package dev.mcmod.aerocore.api.construction;

/**
 * Crushing and grinding (0.48): the energy to reduce a feed to a product and the product's size distribution.
 * <ul>
 * <li>Bond's third theory (1952): W = 10 W_i (1 / sqrt(P80) - 1 / sqrt(F80)) kWh per tonne, F80 and P80 the sizes
 * (µm) 80 % of the feed and the product pass. Work indices (kWh/t, Allis-Chalmers' table after Bond 1961): limestone
 * 11.61, cement raw meal 10.57, clinker 13.49, gypsum rock 8.16, granite 14.39, basalt 20.41, quartzite 12.18,
 * sandstone 11.53, gravel 25.17, hematite 12.68, coal 11.37, slag 15.76.</li>
 * <li>Gaudin–Schuhmann: the share passing a size x is (x / k)^m up to the top size k; with P80 known, k = P80 / 0.8^(1/m)
 * (m about 0.7 for a jaw crusher's product, 1 for a ball mill's).</li>
 * </ul>
 */
public final class Crushing {
    private Crushing() {}

    /** Bond work indices (kWh/t). */
    public enum Rock {
        LIMESTONE(11.61), RAW_MEAL(10.57), CLINKER(13.49), GYPSUM(8.16), GRANITE(14.39), BASALT(20.41), QUARTZITE(12.18),
        SANDSTONE(11.53), GRAVEL(25.17), HEMATITE(12.68), COAL(11.37), SLAG(15.76);
        public final double workIndexKwhPerT;
        Rock(double workIndexKwhPerT) { this.workIndexKwhPerT = workIndexKwhPerT; }
    }

    /** Bond's specific energy (kWh/t) from F80 to P80 (µm). */
    public static double energyKwhPerT(double workIndexKwhPerT, double feed80Um, double product80Um) {
        if (!(feed80Um > 0) || !(product80Um > 0) || product80Um > feed80Um) { throw new IllegalArgumentException("0 < P80 <= F80"); }
        return 10 * workIndexKwhPerT * (1 / Math.sqrt(product80Um) - 1 / Math.sqrt(feed80Um));
    }

    /** The power (W) to crush a throughput (kg/s) from F80 to P80. */
    public static double powerW(Rock rock, double feed80Um, double product80Um, double kgPerS) {
        return energyKwhPerT(rock.workIndexKwhPerT, feed80Um, product80Um) * 3.6e6 / 1000 * kgPerS;
    }

    /** The share (0–1) of a Gaudin–Schuhmann product passing a size (µm), its P80 and modulus m. */
    public static double passing(double sizeUm, double product80Um, double modulus) {
        double top = product80Um / Math.pow(0.8, 1 / modulus);
        return sizeUm >= top ? 1 : Math.pow(sizeUm / top, modulus);
    }

    /** The shares of a product between sieves (µm, ascending): {below s0, s0–s1, …, above the last}. */
    public static double[] split(double[] sievesUm, double product80Um, double modulus) {
        double[] out = new double[sievesUm.length + 1];
        double below = 0;
        for (int i = 0; i < sievesUm.length; i++) {
            double p = passing(sievesUm[i], product80Um, modulus);
            out[i] = p - below;
            below = p;
        }
        out[sievesUm.length] = 1 - below;
        return out;
    }
}
