package dev.mcmod.aerocore.api.road;

/**
 * The Fresnel integrals C(x) = ∫₀ˣ cos(π t² / 2) dt and S(x) = ∫₀ˣ sin(π t² / 2) dt (0.48), for a clothoid's points: by
 * their power series for |x| ≤ 1.5 and by the continued fraction of the complementary error function beyond (Numerical
 * Recipes, 3rd ed., §6.8.1; Abramowitz and Stegun 7.3), to about 1e-15 everywhere. Both are odd; both tend to 1/2.
 */
public final class Fresnel {
    private Fresnel() {}

    private static final double EPS = 1e-16, FPMIN = 1e-300, XMIN = 1.5;
    private static final int MAXIT = 200;

    /** {C(x), S(x)}. */
    public static double[] cs(double x) {
        double ax = Math.abs(x), c, s;
        if (ax < Math.sqrt(FPMIN)) {
            c = ax;
            s = 0;
        } else if (ax <= XMIN) {
            // the series: C = Σ (-1)^k (π/2)^(2k) x^(4k+1) / ((2k)! (4k+1)), S = Σ (-1)^k (π/2)^(2k+1) x^(4k+3) / ((2k+1)! (4k+3)),
            // their terms built one after another (each the last times (π x² / 2) / n, alternately for C and S)
            double sum = 0, sums = 0, sumc = ax, sign = 1, fact = Math.PI / 2 * ax * ax, term = ax;
            boolean odd = true;
            int n = 3;
            for (int k = 1; k <= MAXIT; k++) {
                term *= fact / k;
                sum += sign * term / n;
                double test = Math.abs(sum) * EPS;
                if (odd) { sign = -sign; sums = sum; sum = sumc; } else { sumc = sum; sum = sums; }
                if (term < test) { break; }
                odd = !odd;
                n += 2;
            }
            s = sums;
            c = sumc;
        } else {
            // erfc's continued fraction in z = (1 - i) √π x / 2 by the modified Lentz method (complex numbers as pairs)
            double pix2 = Math.PI * ax * ax;
            double bRe = 1, bIm = -pix2;
            double ccRe = 1 / FPMIN, ccIm = 0;
            double[] d = inv(bRe, bIm);
            double dRe = d[0], dIm = d[1], hRe = dRe, hIm = dIm;
            int n = -1;
            for (int k = 2; k <= MAXIT; k++) {
                n += 2;
                double a = -n * (n + 1);
                bRe += 4;
                // d = 1 / (a d + b)
                d = inv(a * dRe + bRe, a * dIm + bIm);
                dRe = d[0];
                dIm = d[1];
                // cc = b + a / cc
                double[] q = inv(ccRe, ccIm);
                ccRe = bRe + a * q[0];
                ccIm = bIm + a * q[1];
                // del = cc d; h = h del
                double delRe = ccRe * dRe - ccIm * dIm, delIm = ccRe * dIm + ccIm * dRe;
                double h2Re = hRe * delRe - hIm * delIm, h2Im = hRe * delIm + hIm * delRe;
                hRe = h2Re;
                hIm = h2Im;
                if (Math.abs(delRe - 1) + Math.abs(delIm) < EPS) { break; }
            }
            // h (ax - i ax)
            double tRe = hRe * ax + hIm * ax, tIm = hIm * ax - hRe * ax;
            // cs = (1 + i)/2 (1 - e^{i pix2 / 2} h')
            double eRe = Math.cos(0.5 * pix2), eIm = Math.sin(0.5 * pix2);
            double uRe = 1 - (eRe * tRe - eIm * tIm), uIm = -(eRe * tIm + eIm * tRe);
            c = 0.5 * (uRe - uIm);
            s = 0.5 * (uRe + uIm);
        }
        if (x < 0) { c = -c; s = -s; }
        return new double[]{c, s};
    }

    private static double[] inv(double re, double im) {
        double m = re * re + im * im;
        return new double[]{re / m, -im / m};
    }
}
