package dev.mcmod.aerocore.api.manufacture;

import dev.mcmod.aerocore.api.handling.MotionProfile;

/**
 * A tandem press line's rate (0.47): presses in a row, a transfer (robot or feeder) carrying each part from one die to
 * the next. A part can only be carried while both dies are open, a share of each press's cycle, so the line runs no
 * faster than the presses themselves and no faster than the transfer allows:
 * cycle = max(60 / n_press, t_transfer / open share), t_transfer the transfer's move over the press pitch (a
 * trapezoid under its speed and acceleration) plus picking and placing.
 */
public final class PressLine {
    private PressLine() {}

    /**
     * Strokes a minute of a line of presses that can each run a rate (strokes/min), a pitch between them (m), a transfer
     * of a speed (m/s) and acceleration (m/s^2) that spends a time picking and placing (s), and the share of a press's
     * cycle its die is open (0-1).
     */
    public static double strokesPerMin(double pressStrokesPerMin, double pitchM, double transferSpeedMps, double transferAccelMps2,
                                       double pickPlaceS, double openShare) {
        if (!(pressStrokesPerMin > 0) || !(pitchM > 0) || !(pickPlaceS >= 0) || !(openShare > 0 && openShare <= 1)) {
            throw new IllegalArgumentException("Press rate and pitch must be positive, the open share in (0, 1]");
        }
        double transfer = MotionProfile.trapezoid(pitchM, transferSpeedMps, transferAccelMps2).durationS() + pickPlaceS;
        double cycle = Math.max(60 / pressStrokesPerMin, transfer / openShare);
        return 60 / cycle;
    }
}
