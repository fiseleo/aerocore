package dev.mcmod.aerocore.api.road;

/**
 * Earthwork quantities along a road (0.48): a cross section's cut or fill area, the volume between sections by the
 * average end area and the prismoidal formula, and the totals with the mass-haul ordinates (cumulative cut less fill
 * corrected for shrinkage) a haul is planned from (Wright and Dixon, Highway Engineering, ch. 9; Garber and Hoel,
 * Traffic and Highway Engineering, §16.5).
 */
public final class CutFill {
    private CutFill() {}

    /** A level section's area (m²): a cut or fill of depth h (m) under a road bed b wide with side slopes s horizontal to 1 vertical. */
    public static double levelSectionM2(double bedWidthM, double depthM, double sideSlope) {
        double h = Math.abs(depthM);
        return h * (bedWidthM + sideSlope * h);
    }

    /** The volume between two sections L apart by the average end area: L (A₁ + A₂) / 2 (m³). */
    public static double averageEndAreaM3(double area1, double area2, double lengthM) { return lengthM * (area1 + area2) / 2; }

    /** The prismoidal volume: L (A₁ + 4 A_m + A₂) / 6, A_m the section's area half-way (m³); exact for a frustum. */
    public static double prismoidalM3(double area1, double middleArea, double area2, double lengthM) {
        return lengthM * (area1 + 4 * middleArea + area2) / 6;
    }

    /** A run of sections' totals: cut and fill (m³) and the mass-haul ordinate at each station (m³, cut positive). */
    public record Earthwork(double cutM3, double fillM3, double[] massOrdinates) {}

    /**
     * The totals along stations of cut and fill areas (m²) by the average end area; fill counts as fillFactor times its
     * volume of cut (1.1 to 1.3 for soil compacted harder than it lay).
     */
    public static Earthwork earthwork(double[] stations, double[] cutAreas, double[] fillAreas, double fillFactor) {
        if (stations.length != cutAreas.length || stations.length != fillAreas.length) { throw new IllegalArgumentException("A section a station"); }
        double cut = 0, fill = 0;
        double[] mass = new double[stations.length];
        for (int i = 1; i < stations.length; i++) {
            double l = stations[i] - stations[i - 1];
            double c = averageEndAreaM3(cutAreas[i - 1], cutAreas[i], l), f = averageEndAreaM3(fillAreas[i - 1], fillAreas[i], l);
            cut += c;
            fill += f;
            mass[i] = mass[i - 1] + c - fillFactor * f;
        }
        return new Earthwork(cut, fill, mass);
    }
}
