package dev.mcmod.aerocore.api.avionics;

import dev.mcmod.aerocore.api.Vec3d;

/**
 * Discrete PID + <b>Park–Deyst–How (2004) L1</b> nonlinear lateral guidance autopilot for fixed-wing aircraft and
 * helicopters (0.44, M5). Supports:
 * <ul>
 * <li>Lateral modes: {@link LateralMode#OFF}, {@link LateralMode#HDG}, {@link LateralMode#NAV} (L1 waypoint track),
 *     {@link LateralMode#APP} (coupled ILS localizer).</li>
 * <li>Vertical modes: {@link VerticalMode#OFF}, {@link VerticalMode#ALT}, {@link VerticalMode#VS},
 *     {@link VerticalMode#APP} (coupled ILS glideslope).</li>
 * <li>Autothrottle ({@code autoThrottle}) holding selected IAS ({@code targetSpeedMps}).</li>
 * <li>Helicopter hover / position hold ({@code hoverHold}): cyclic pitch/roll damping &amp; collective altitude hold.</li>
 * </ul>
 * When all modes are disengaged, {@link #isEngaged()} is {@code false} and {@link #step} incurs zero computation.
 */
public final class Autopilot {
    public enum LateralMode { OFF, HDG, NAV, APP }
    public enum VerticalMode { OFF, ALT, VS, APP }

    /** Aircraft sensor snapshot passed into the autopilot each physics tick. */
    public record State(Vec3d position, Vec3d velocity, double headingDeg, double pitchRad, double rollRad,
                        double indicatedAirspeedMps, double verticalSpeedMps, double yawRateRadPerS,
                        FlightPlan.Guidance nav, RadioNav.IlsSignal ils) {}

    /** Normalized flight-control deflections produced by the autopilot ({@code NaN} on axes left to pilot). */
    public record Output(double roll, double pitch, double yaw, double throttle, double collective,
                         double targetBankDeg, double targetPitchDeg) {
        public static final Output DISENGAGED = new Output(Double.NaN, Double.NaN, Double.NaN, Double.NaN, Double.NaN, 0, 0);
    }

    private LateralMode lateral = LateralMode.OFF;
    private VerticalMode vertical = VerticalMode.OFF;
    private boolean autoThrottle;
    private boolean hoverHold;
    private double targetHeadingDeg;
    private double targetAltitudeM = 120.0;
    private double targetVsMps;
    private double targetSpeedMps = 45.0;
    private Vec3d hoverAnchor = Vec3d.ZERO;

    private double pitchInt, throttleInt, collInt, locInt;
    private double maxBankDeg = 28.0;
    private double maxPitchDeg = 14.0;
    private double l1PeriodS = 14.0;
    private double l1Damping = 0.75;

    public LateralMode lateral() { return lateral; }
    public VerticalMode vertical() { return vertical; }
    public boolean autoThrottle() { return autoThrottle; }
    public boolean hoverHold() { return hoverHold; }
    public double targetHeadingDeg() { return targetHeadingDeg; }
    public double targetAltitudeM() { return targetAltitudeM; }
    public double targetVsMps() { return targetVsMps; }
    public double targetSpeedMps() { return targetSpeedMps; }
    public Vec3d hoverAnchor() { return hoverAnchor; }
    public boolean isEngaged() { return lateral != LateralMode.OFF || vertical != VerticalMode.OFF || autoThrottle || hoverHold; }

    public void setLateral(LateralMode m) { this.lateral = m; locInt = 0; }
    public void setVertical(VerticalMode m) { this.vertical = m; pitchInt = 0; }
    public void setAutoThrottle(boolean on) { this.autoThrottle = on; if (!on) { throttleInt = 0; } }
    public void setHoverHold(boolean on, Vec3d anchor, double headingDeg) {
        this.hoverHold = on;
        if (on) {
            this.hoverAnchor = anchor;
            this.targetAltitudeM = anchor.y();
            this.targetHeadingDeg = RadioNav.wrapCompassDeg(headingDeg);
            this.collInt = 0.55;
        }
    }
    public void setTargetHeadingDeg(double deg) { this.targetHeadingDeg = RadioNav.wrapCompassDeg(deg); }
    public void setTargetAltitudeM(double altM) { this.targetAltitudeM = altM; }
    public void setTargetVsMps(double vsMps) { this.targetVsMps = Math.clamp(vsMps, -15.0, 15.0); }
    public void setTargetSpeedMps(double iasMps) { this.targetSpeedMps = Math.max(5.0, iasMps); }
    public void setLimits(double maxBankDeg, double maxPitchDeg) {
        this.maxBankDeg = Math.clamp(maxBankDeg, 10.0, 45.0);
        this.maxPitchDeg = Math.clamp(maxPitchDeg, 5.0, 25.0);
    }
    public void disengageAll() {
        lateral = LateralMode.OFF;
        vertical = VerticalMode.OFF;
        autoThrottle = false;
        hoverHold = false;
        pitchInt = throttleInt = locInt = 0;
    }

    /**
     * Park–Deyst–How (2004) L1 lateral acceleration demand (m/s^2, positive = turn right):
     * {@code a_cmd = 2 * V_g^2 / L1 * sin(eta)}, with {@code L1 = (1/pi) * zeta * T * V_g}.
     */
    public double l1BankAngleDeg(double groundSpeedMps, double crossTrackErrorM, double trackErrorDeg) {
        double vg = Math.max(8.0, groundSpeedMps);
        double l1 = Math.max(25.0, (l1Damping * l1PeriodS * vg) / Math.PI);
        double xteRatio = Math.clamp(-crossTrackErrorM / l1, -0.85, 0.85);
        double eta = Math.toRadians(RadioNav.wrapSignedDeg(trackErrorDeg)) + Math.asin(xteRatio);
        eta = Math.clamp(eta, -Math.PI * 0.45, Math.PI * 0.45);
        double aCmd = (2.0 * vg * vg / l1) * Math.sin(eta);
        double bankDeg = Math.toDegrees(Math.atan(aCmd / 9.80665));
        return Math.clamp(bankDeg, -maxBankDeg, maxBankDeg);
    }

    public Output step(State s, double dt) {
        if (!isEngaged() || !(dt > 0)) { return Output.DISENGAGED; }
        if (hoverHold) { return stepHover(s, dt); }

        double vg = Math.hypot(s.velocity().x(), s.velocity().z());
        double rollCmd = Double.NaN, targetBank = 0.0;
        if (lateral != LateralMode.OFF) {
            targetBank = switch (lateral) {
                case HDG -> Math.clamp(RadioNav.wrapSignedDeg(targetHeadingDeg - s.headingDeg()) * 1.15, -maxBankDeg, maxBankDeg);
                case NAV -> {
                    if (s.nav() == null || s.nav().active() == null || s.nav().completed()) { yield 0.0; }
                    double trkErr = RadioNav.wrapSignedDeg(s.nav().desiredTrackDeg() - s.headingDeg());
                    yield l1BankAngleDeg(vg, s.nav().crossTrackErrorM(), trkErr);
                }
                case APP -> {
                    if (s.ils() != null && s.ils().locAlive()) {
                        locInt = Math.clamp(locInt + s.ils().locDeflection() * dt, -0.4, 0.4);
                        double interceptDeg = Math.clamp(s.ils().locDeflection() * 28.0 + locInt * 12.0, -30.0, 30.0);
                        double desired = RadioNav.wrapCompassDeg(targetHeadingDeg + interceptDeg);
                        yield Math.clamp(RadioNav.wrapSignedDeg(desired - s.headingDeg()) * 1.1, -maxBankDeg, maxBankDeg);
                    }
                    yield Math.clamp(RadioNav.wrapSignedDeg(targetHeadingDeg - s.headingDeg()) * 1.1, -maxBankDeg, maxBankDeg);
                }
                case OFF -> 0.0;
            };
            double bankErr = Math.toRadians(targetBank) - s.rollRad();
            rollCmd = Math.clamp(bankErr * 2.2, -1.0, 1.0);
        }

        double pitchCmd = Double.NaN, targetPitch = 0.0;
        if (vertical != VerticalMode.OFF) {
            double desiredVs = switch (vertical) {
                case ALT -> Math.clamp((targetAltitudeM - s.position().y()) * 0.28, -8.0, 8.0);
                case VS -> targetVsMps;
                case APP -> {
                    if (s.ils() != null && s.ils().gsAlive()) {
                        double nomVs = -Math.max(15.0, vg) * Math.tan(Math.toRadians(RadioNav.GS_NOMINAL_DEG));
                        yield Math.clamp(nomVs + s.ils().gsDeflection() * 3.8, -9.0, 4.0);
                    }
                    yield Math.clamp((targetAltitudeM - s.position().y()) * 0.25, -6.0, 6.0);
                }
                case OFF -> 0.0;
            };
            double vsErr = desiredVs - s.verticalSpeedMps();
            pitchInt = Math.clamp(pitchInt + vsErr * dt * 0.18, -8.0, 8.0);
            targetPitch = Math.clamp(vsErr * 1.8 + pitchInt, -maxPitchDeg, maxPitchDeg);
            double pitchErr = Math.toRadians(targetPitch) - s.pitchRad();
            pitchCmd = Math.clamp(pitchErr * 2.8, -1.0, 1.0);
        }

        double thrCmd = Double.NaN;
        if (autoThrottle) {
            double spdTarget = (lateral == LateralMode.NAV && s.nav() != null && s.nav().active() != null && s.nav().active().speedMps() > 5.0)
                    ? s.nav().active().speedMps() : targetSpeedMps;
            double spdErr = spdTarget - s.indicatedAirspeedMps();
            throttleInt = Math.clamp(throttleInt + spdErr * dt * 0.045, 0.0, 1.0);
            thrCmd = Math.clamp(0.45 + spdErr * 0.06 + throttleInt, 0.0, 1.0);
        }

        return new Output(rollCmd, pitchCmd, Double.NaN, thrCmd, Double.NaN, targetBank, targetPitch);
    }

    /** Helicopter AFCS 4-axis hover hold (position &amp; velocity damping, altitude collective, heading yaw). */
    private Output stepHover(State s, double dt) {
        double hdgRad = Math.toRadians(s.headingDeg());
        double fx = Math.sin(hdgRad), fz = -Math.cos(hdgRad);
        double rx = -fz, rz = fx;
        Vec3d posErr = hoverAnchor.subtract(s.position());
        double errFwd = posErr.x() * fx + posErr.z() * fz;
        double errRight = posErr.x() * rx + posErr.z() * rz;
        double velFwd = s.velocity().x() * fx + s.velocity().z() * fz;
        double velRight = s.velocity().x() * rx + s.velocity().z() * rz;

        // Desired horizontal velocities capped smoothly for crisp hover capture
        double wantFwd = Math.clamp(errFwd * 0.45, -6.0, 6.0);
        double wantRight = Math.clamp(errRight * 0.45, -6.0, 6.0);
        // Pitch nose-down (negative) accelerates forward; bank right (positive) accelerates starboard
        double targetPitchDeg = Math.clamp(-(wantFwd - velFwd) * 2.8, -12.0, 12.0);
        double targetBankDeg = Math.clamp((wantRight - velRight) * 2.8, -12.0, 12.0);
        double pitchCmd = Math.clamp((Math.toRadians(targetPitchDeg) - s.pitchRad()) * 2.4, -0.7, 0.7);
        double rollCmd = Math.clamp((Math.toRadians(targetBankDeg) - s.rollRad()) * 2.4, -0.7, 0.7);

        double altErr = targetAltitudeM - s.position().y();
        double wantVs = Math.clamp(altErr * 0.65, -4.0, 4.0);
        double vsErr = wantVs - s.verticalSpeedMps();
        collInt = Math.clamp(collInt + vsErr * dt * 0.14, 0.15, 0.92);
        double collective = Math.clamp(collInt + vsErr * 0.16, 0.0, 1.0);

        double hdgErr = Math.toRadians(RadioNav.wrapSignedDeg(targetHeadingDeg - s.headingDeg()));
        double yawCmd = Math.clamp(hdgErr * 1.4 - s.yawRateRadPerS() * 0.65, -1.0, 1.0);
        return new Output(rollCmd, pitchCmd, yawCmd, Double.NaN, collective, targetBankDeg, targetPitchDeg);
    }

    /** Short glass-cockpit Flight Mode Annunciator string (e.g. {@code "NAV | ALT | AT"} or {@code "HVR"}). */
    public String fmaText() {
        if (!isEngaged()) { return "MAN"; }
        if (hoverHold) { return "HVR"; }
        StringBuilder sb = new StringBuilder();
        if (lateral != LateralMode.OFF) { sb.append(lateral.name()); }
        if (vertical != VerticalMode.OFF) {
            if (!sb.isEmpty()) { sb.append(" | "); }
            sb.append(vertical == VerticalMode.APP ? "GS" : vertical.name());
        }
        if (autoThrottle) {
            if (!sb.isEmpty()) { sb.append(" | "); }
            sb.append("AT");
        }
        return sb.toString();
    }
}
