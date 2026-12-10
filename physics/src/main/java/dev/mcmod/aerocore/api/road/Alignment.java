package dev.mcmod.aerocore.api.road;

import java.util.ArrayList;
import java.util.List;

/**
 * A road's line (0.48): its horizontal alignment, a chain of straights, circular arcs and clothoid spirals, and its
 * vertical profile, grades joined by parabolic curves. Stations are metres along the line from its start.
 * <p>Plan coordinates are a right-handed plane (x, y) with headings in radians from +x, counter-clockwise; a curvature
 * is positive turning left (1/m). An element's curvature changes linearly along it (a clothoid, κ = κ₀ + (κ₁ − κ₀) s / L),
 * so a straight and an arc are its special cases; a clothoid's points come from the Fresnel integrals, an arc's in
 * closed form (AASHTO, A Policy on Geometric Design of Highways and Streets, 2018; Baass, The use of clothoid
 * templates in highway design). A vertical curve is the parabola y = E_BVC + g₁ x + (g₂ − g₁) x² / 2L (AASHTO).
 */
public final class Alignment {
    /** A point of the line: where it is and which way it runs (rad from +x, counter-clockwise). */
    public record Point(double x, double y, double heading) {}

    /** An element: its length (m) and its curvature at its start and end (1/m, positive to the left). */
    public record Element(double lengthM, double startCurvature, double endCurvature) {
        public Element {
            if (!(lengthM > 0) || !Double.isFinite(startCurvature) || !Double.isFinite(endCurvature)) {
                throw new IllegalArgumentException("An element needs a length and finite curvatures");
            }
        }

        /** A straight. */
        public static Element line(double lengthM) { return new Element(lengthM, 0, 0); }

        /** A circular arc of a radius (m, positive turning left, negative right). */
        public static Element arc(double lengthM, double radiusM) { return new Element(lengthM, 1 / radiusM, 1 / radiusM); }

        /** A clothoid from one radius to another (m, signed; infinite for a straight's end). */
        public static Element spiral(double lengthM, double fromRadiusM, double toRadiusM) {
            return new Element(lengthM, Double.isInfinite(fromRadiusM) ? 0 : 1 / fromRadiusM, Double.isInfinite(toRadiusM) ? 0 : 1 / toRadiusM);
        }

        /** Its curvature s metres in. */
        public double curvature(double s) { return startCurvature + (endCurvature - startCurvature) * s / lengthM; }

        /** Its heading change s metres in (rad). */
        public double turn(double s) { return startCurvature * s + (endCurvature - startCurvature) * s * s / (2 * lengthM); }

        /** Its clothoid parameter A = √(L / |Δκ|) (m); infinite for a straight or an arc. */
        public double parameter() {
            double dk = Math.abs(endCurvature - startCurvature);
            return dk == 0 ? Double.POSITIVE_INFINITY : Math.sqrt(lengthM / dk);
        }
    }

    private final Element[] elements;
    private final double[] stations;
    private final Point[] starts;

    /** A line starting at a point, running a way, along its elements in order. */
    public Alignment(Point start, List<Element> elements) {
        if (elements.isEmpty()) { throw new IllegalArgumentException("An alignment needs an element"); }
        this.elements = elements.toArray(new Element[0]);
        this.stations = new double[this.elements.length + 1];
        this.starts = new Point[this.elements.length + 1];
        starts[0] = start;
        for (int i = 0; i < this.elements.length; i++) {
            stations[i + 1] = stations[i] + this.elements[i].lengthM();
            starts[i + 1] = along(starts[i], this.elements[i], this.elements[i].lengthM());
        }
    }

    public double lengthM() { return stations[stations.length - 1]; }

    public List<Element> elements() { return List.of(elements); }

    /** The element at a station (the last one past the end). */
    public int elementAt(double station) {
        int i = 0;
        while (i < elements.length - 1 && station >= stations[i + 1]) { i++; }
        return i;
    }

    /** The station where an element starts. */
    public double startOf(int element) { return stations[element]; }

    /** The line's point at a station (clamped to the line). */
    public Point at(double station) {
        double s = Math.clamp(station, 0, lengthM());
        int i = elementAt(s);
        return along(starts[i], elements[i], s - stations[i]);
    }

    /** The point a distance to the left of the line (negative: right) at a station: a lane's edge, a kerb. */
    public Point offset(double station, double leftM) {
        Point p = at(station);
        return new Point(p.x() - leftM * Math.sin(p.heading()), p.y() + leftM * Math.cos(p.heading()), p.heading());
    }

    /** The curvature at a station (1/m, positive to the left). */
    public double curvature(double station) {
        double s = Math.clamp(station, 0, lengthM());
        int i = elementAt(s);
        return elements[i].curvature(s - stations[i]);
    }

    /**
     * The station nearest a point and its offset to the left (m): {station, offset}. Each element is sampled every
     * metre or so, the nearest sample refined by golden sections; a point beyond the ends projects onto them.
     */
    public double[] project(double x, double y) {
        double best = 0, bestD = Double.POSITIVE_INFINITY;
        for (int i = 0; i < elements.length; i++) {
            int n = Math.max(2, (int) Math.ceil(elements[i].lengthM()));
            for (int k = 0; k <= n; k++) {
                double s = stations[i] + elements[i].lengthM() * k / n;
                Point p = at(s);
                double d = (p.x() - x) * (p.x() - x) + (p.y() - y) * (p.y() - y);
                if (d < bestD) { bestD = d; best = s; }
            }
        }
        double step = 1.5, lo = Math.max(0, best - step), hi = Math.min(lengthM(), best + step);
        double g = (Math.sqrt(5) - 1) / 2;
        for (int it = 0; it < 80; it++) {
            double a = hi - g * (hi - lo), b = lo + g * (hi - lo);
            if (dist2(a, x, y) < dist2(b, x, y)) { hi = b; } else { lo = a; }
        }
        double s = (lo + hi) / 2;
        Point p = at(s);
        double off = -(x - p.x()) * Math.sin(p.heading()) + (y - p.y()) * Math.cos(p.heading());
        return new double[]{s, off};
    }

    private double dist2(double s, double x, double y) {
        Point p = at(s);
        return (p.x() - x) * (p.x() - x) + (p.y() - y) * (p.y() - y);
    }

    /** The point s metres along an element from its start. */
    public static Point along(Point start, Element e, double s) {
        double h = start.heading(), k0 = e.startCurvature(), dk = e.endCurvature() - k0;
        double heading = h + e.turn(s);
        if (Math.abs(dk) * e.lengthM() * e.lengthM() < 1e-6) {
            // a straight or an arc (its curvature the mean, for a spiral that changes too little to matter: off by at most Δκ L² / 12, under 0.1 µm)
            double k = k0 + dk / 2;
            if (Math.abs(k * s) < 1e-9) {
                double m = h + k * s / 2;
                return new Point(start.x() + s * Math.cos(m), start.y() + s * Math.sin(m), heading);
            }
            return new Point(start.x() + (Math.sin(h + k * s) - Math.sin(h)) / k, start.y() + (Math.cos(h) - Math.cos(h + k * s)) / k, heading);
        }
        // a stretch of the clothoid κ = c u from u_a = κ₀ / c: its chord in the clothoid's own frame, turned to the start's heading
        double c = dk / e.lengthM(), ua = k0 / c;
        double[] qa = clothoid(c, ua), qb = clothoid(c, ua + s);
        double dx = qb[0] - qa[0], dy = qb[1] - qa[1];
        double r = h - c * ua * ua / 2, cos = Math.cos(r), sin = Math.sin(r);
        return new Point(start.x() + dx * cos - dy * sin, start.y() + dx * sin + dy * cos, heading);
    }

    /** The clothoid κ = c u from its inflection (u = 0, heading 0) at arc length u: {x, y}. */
    static double[] clothoid(double c, double u) {
        double a = Math.sqrt(Math.PI / Math.abs(c));
        double[] f = Fresnel.cs(u / a);
        return new double[]{a * f[0], Math.signum(c) * a * f[1]};
    }

    // ------------------------------------------------------------------------------------------------ vertical

    /** A point of intersection of the grades: its station (m), elevation (m) and its vertical curve's length (m; 0: none). */
    public record Pvi(double station, double elevationM, double curveLengthM) {}

    /** A vertical profile: grades between PVIs, each PVI's grades joined by a parabola centred on it. */
    public static final class Profile {
        private final Pvi[] pvis;
        private final double[] grades;

        public Profile(List<Pvi> pvis) {
            if (pvis.size() < 2) { throw new IllegalArgumentException("A profile needs two PVIs or more"); }
            this.pvis = pvis.toArray(new Pvi[0]);
            this.grades = new double[this.pvis.length - 1];
            for (int i = 0; i < grades.length; i++) {
                double run = this.pvis[i + 1].station() - this.pvis[i].station();
                if (!(run > 0)) { throw new IllegalArgumentException("PVIs go up in station"); }
                grades[i] = (this.pvis[i + 1].elevationM() - this.pvis[i].elevationM()) / run;
            }
            for (int i = 1; i < this.pvis.length - 1; i++) {
                double half = this.pvis[i].curveLengthM() / 2;
                double before = this.pvis[i - 1].station() + (i - 1 > 0 ? this.pvis[i - 1].curveLengthM() / 2 : 0);
                double after = this.pvis[i + 1].station() - (i + 1 < this.pvis.length - 1 ? this.pvis[i + 1].curveLengthM() / 2 : 0);
                if (this.pvis[i].station() - half < before - 1e-9 || this.pvis[i].station() + half > after + 1e-9) {
                    throw new IllegalArgumentException("Vertical curves overlap at PVI " + i);
                }
            }
        }

        /** The grades between the PVIs (m/m). */
        public double[] grades() { return grades.clone(); }

        /** The elevation at a station (m; the end grades run on past the ends). */
        public double elevation(double station) { return eval(station)[0]; }

        /** The grade at a station (m/m). */
        public double grade(double station) { return eval(station)[1]; }

        private double[] eval(double s) {
            for (int i = 1; i < pvis.length - 1; i++) {
                double l = pvis[i].curveLengthM();
                if (l <= 0) { continue; }
                double bvc = pvis[i].station() - l / 2;
                if (s >= bvc && s <= bvc + l) {
                    double g1 = grades[i - 1], g2 = grades[i], x = s - bvc, e0 = pvis[i].elevationM() - g1 * l / 2;
                    return new double[]{e0 + g1 * x + (g2 - g1) * x * x / (2 * l), g1 + (g2 - g1) * x / l};
                }
            }
            int i = 0;
            while (i < grades.length - 1 && s > pvis[i + 1].station()) { i++; }
            return new double[]{pvis[i].elevationM() + grades[i] * (s - pvis[i].station()), grades[i]};
        }

        /** The high or low point of a vertical curve (station, elevation), or null when it is not within it. */
        public double[] turningPoint(int pvi) {
            double l = pvis[pvi].curveLengthM(), g1 = grades[pvi - 1], g2 = grades[pvi];
            if (l <= 0 || g1 == g2) { return null; }
            double x = -g1 * l / (g2 - g1);
            if (x < 0 || x > l) { return null; }
            double s = pvis[pvi].station() - l / 2 + x;
            return new double[]{s, elevation(s)};
        }
    }

    /** A value given at stations, linear between them and level beyond: a superelevation run's cross slope (m/m), a width. */
    public static double interpolate(double[] stations, double[] values, double station) {
        if (stations.length != values.length || stations.length == 0) { throw new IllegalArgumentException("Stations and values pair up"); }
        if (station <= stations[0]) { return values[0]; }
        for (int i = 1; i < stations.length; i++) {
            if (station <= stations[i]) {
                double t = (station - stations[i - 1]) / (stations[i] - stations[i - 1]);
                return values[i - 1] + t * (values[i] - values[i - 1]);
            }
        }
        return values[values.length - 1];
    }

    /**
     * A symmetric curve between two straights: a spiral in, an arc, a spiral out (each spiral Ls long, turning Ls / 2R; the
     * arc the rest of the deflection). The radius is signed (positive turning left); the deflection is how far it turns (rad).
     */
    public static List<Element> spiralledCurve(double radiusM, double spiralM, double deflectionRad) {
        double r = Math.abs(radiusM), theta = spiralM / (2 * r), arc = (Math.abs(deflectionRad) - 2 * theta) * r;
        if (arc < -1e-9) { throw new IllegalArgumentException("The spirals turn more than the curve's deflection"); }
        List<Element> out = new ArrayList<>();
        if (spiralM > 0) { out.add(Element.spiral(spiralM, Double.POSITIVE_INFINITY, radiusM)); }
        if (arc > 1e-9) { out.add(Element.arc(arc, radiusM)); }
        if (spiralM > 0) { out.add(Element.spiral(spiralM, radiusM, Double.POSITIVE_INFINITY)); }
        return out;
    }
}
