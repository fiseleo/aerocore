package dev.mcmod.aerocore.api.avionics;

import dev.mcmod.aerocore.api.AirData;
import dev.mcmod.aerocore.api.Vec3d;

/**
 * VHF/UHF radio navigation physics (0.44, M5):
 * <ul>
 * <li><b>ILS Localizer (LOC)</b>: ICAO Annex 10 {@code ±2.5°} full-scale lateral angular deviation mapped to
 *     {@code [-1, +1]} (positive = fly right / aircraft is left of extended centreline).</li>
 * <li><b>ILS Glideslope (GS)</b>: nominal {@code 3.0°} descent path, {@code ±0.7°} full-scale vertical angular
 *     deviation mapped to {@code [-1, +1]} (positive = fly up / aircraft is below glidepath).</li>
 * <li><b>VOR</b>: magnetic/true bearing radial from station ({@code 0..360°}), CDI deflection ({@code ±10°} full
 *     scale) and TO/FROM/OFF ambiguity flag.</li>
 * <li><b>DME</b>: slant range in metres and nautical miles ({@code 1 nm = 1852 m}).</li>
 * </ul>
 */
public final class RadioNav {
    private RadioNav() {}

    public static final double METRES_PER_NM = 1_852.0;
    /** ICAO Annex 10 standard ILS sensitivities and nominal glide slope. */
    public static final double LOC_FULL_SCALE_DEG = 2.5;
    public static final double GS_NOMINAL_DEG = 3.0;
    public static final double GS_FULL_SCALE_DEG = 0.7;
    public static final double VOR_FULL_SCALE_DEG = 10.0;

    public enum Flag { OFF, TO, FROM }

    /** ILS localizer + glideslope receiver output. */
    public record IlsSignal(boolean locAlive, boolean gsAlive, double locDeflection, double gsDeflection,
                            double locErrorDeg, double gsErrorDeg, double dmeSlantM, double alongTrackM,
                            double crossTrackM) {
        public static final IlsSignal NONE = new IlsSignal(false, false, 0, 0, 0, 0, Double.NaN, Double.NaN, Double.NaN);
        public double dmeNm() { return Double.isFinite(dmeSlantM) ? dmeSlantM / METRES_PER_NM : Double.NaN; }
    }

    /** VOR/DME receiver output relative to a pilot-selected omni-bearing (OBS) course in degrees. */
    public record VorSignal(boolean alive, double radialDeg, double bearingToDeg, double cdiDeflection,
                            Flag flag, double dmeSlantM) {
        public static final VorSignal NONE = new VorSignal(false, 0, 0, 0, Flag.OFF, Double.NaN);
        public double dmeNm() { return Double.isFinite(dmeSlantM) ? dmeSlantM / METRES_PER_NM : Double.NaN; }
    }

    /** Wraps an angle in degrees into {@code (-180, +180]}. */
    public static double wrapSignedDeg(double deg) {
        double r = ((deg + 180.0) % 360.0 + 360.0) % 360.0 - 180.0;
        return r == -180.0 ? 180.0 : r;
    }

    /** Wraps a compass bearing in degrees into {@code [0, 360)}. */
    public static double wrapCompassDeg(double deg) {
        double r = ((deg % 360.0) + 360.0) % 360.0;
        return r == 360.0 ? 0.0 : r;
    }

    /**
     * Evaluates ILS localizer &amp; glideslope guidance for an aircraft at {@code aircraftPos} approaching a runway
     * whose landing threshold is {@code threshold}, runway unit inbound direction is {@code inboundDir} (horizontal),
     * localizer antenna sits {@code runwayLengthM} beyond threshold, and glideslope touchdown point is
     * {@code tdOffsetM} past threshold (typically 150–300 m).
     */
    public static IlsSignal ils(Vec3d aircraftPos, Vec3d threshold, Vec3d inboundDir, double runwayLengthM,
                                double tdOffsetM, double glideSlopeDeg, double rangeLimitM) {
        Vec3d fwd = new Vec3d(inboundDir.x(), 0, inboundDir.z());
        double fl = fwd.length();
        if (fl < 1e-6) { return IlsSignal.NONE; }
        fwd = fwd.scale(1.0 / fl);
        // Starboard right perpendicular in Minecraft right-handed axes (+X east, +Y up, +Z south): fwd x up
        Vec3d right = new Vec3d(-fwd.z(), 0, fwd.x());

        Vec3d rel = aircraftPos.subtract(threshold);
        double along = rel.x() * fwd.x() + rel.z() * fwd.z(); // negative when approaching prior to threshold
        double cross = rel.x() * right.x() + rel.z() * right.z(); // positive right of centreline
        double height = aircraftPos.y() - threshold.y();

        double distFromLoc = runwayLengthM - along;
        double dme = rel.length();
        if (distFromLoc <= 1.0 || dme > rangeLimitM) { return IlsSignal.NONE; }

        // Localizer angular deviation: negative cross (left of line) -> positive fly-right needle
        double locErrDeg = Math.toDegrees(Math.atan2(-cross, distFromLoc));
        boolean locAlive = Math.abs(locErrDeg) <= 35.0;
        double locDefl = locAlive ? Math.clamp(locErrDeg / LOC_FULL_SCALE_DEG, -1.0, 1.0) : 0.0;

        // Glideslope antenna beside touchdown zone
        double distFromGs = tdOffsetM - along;
        boolean gsAlive = locAlive && distFromGs > 10.0 && Math.abs(locErrDeg) <= 8.0 && height >= -5.0 && dme <= rangeLimitM * 0.65;
        double elevDeg = distFromGs > 1.0 ? Math.toDegrees(Math.atan2(height, distFromGs)) : 0.0;
        double gsErrDeg = glideSlopeDeg - elevDeg; // positive when aircraft is below glidepath (fly UP)
        double gsDefl = gsAlive ? Math.clamp(gsErrDeg / GS_FULL_SCALE_DEG, -1.0, 1.0) : 0.0;

        return new IlsSignal(locAlive, gsAlive, locDefl, gsDefl, locErrDeg, gsErrDeg, dme, along, cross);
    }

    /** Evaluates VOR radial, CDI deflection for selected {@code obsDeg}, TO/FROM flag and slant DME. */
    public static VorSignal vor(Vec3d aircraftPos, Vec3d stationPos, double obsDeg, double rangeLimitM) {
        Vec3d fromStation = aircraftPos.subtract(stationPos);
        double slant = fromStation.length();
        double horiz = Math.hypot(fromStation.x(), fromStation.z());
        if (slant > rangeLimitM || horiz < 1.0) { return VorSignal.NONE; }
        double radial = wrapCompassDeg(AirData.compassDeg(fromStation.x(), fromStation.z()));
        double bearingTo = wrapCompassDeg(radial + 180.0);
        double diffTo = wrapSignedDeg(bearingTo - obsDeg);
        Flag flag;
        double errDeg;
        if (Math.abs(diffTo) <= 88.0) {
            flag = Flag.TO;
            errDeg = diffTo;
        } else if (Math.abs(diffTo) >= 92.0) {
            flag = Flag.FROM;
            errDeg = wrapSignedDeg(radial - obsDeg);
        } else {
            flag = Flag.OFF;
            errDeg = 0.0;
        }
        double cdi = flag == Flag.OFF ? 0.0 : Math.clamp(errDeg / VOR_FULL_SCALE_DEG, -1.0, 1.0);
        return new VorSignal(true, radial, bearingTo, cdi, flag, slant);
    }
}
