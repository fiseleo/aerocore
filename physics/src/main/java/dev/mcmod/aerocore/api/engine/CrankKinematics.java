package dev.mcmod.aerocore.api.engine;

/**
 * Exact slider-crank kinematics of one cylinder (no pin offset): bore B, stroke S (crank radius a = S/2), connecting
 * rod length l centre to centre, clearance volume V_c. Crank angle theta in radians from top dead centre. Volume
 * V = V_c + (pi B^2 / 4)(l + a - s), s = a cos(theta) + sqrt(l^2 - a^2 sin^2(theta)) (Heywood 1988, eq. 2.4-2.6).
 */
public record CrankKinematics(double boreM, double strokeM, double rodM, double clearanceM3) {
    public CrankKinematics {
        if (!(boreM > 0) || !(strokeM > 0) || !(clearanceM3 > 0)) { throw new IllegalArgumentException("Bore, stroke and clearance must be positive"); }
        if (!(rodM > strokeM / 2)) { throw new IllegalArgumentException("Rod must be longer than the crank radius"); }
    }

    public double crankRadius() { return strokeM / 2; }
    public double pistonArea() { return Math.PI * boreM * boreM / 4; }
    public double displacement() { return pistonArea() * strokeM; }
    public double compressionRatio() { return (displacement() + clearanceM3) / clearanceM3; }

    /** Distance from the crank axis to the piston pin, m. */
    public double pinHeight(double theta) {
        double a = crankRadius(), sin = Math.sin(theta);
        return a * Math.cos(theta) + Math.sqrt(rodM * rodM - a * a * sin * sin);
    }
    /** Cylinder volume, m^3. */
    public double volume(double theta) { return clearanceM3 + pistonArea() * (rodM + crankRadius() - pinHeight(theta)); }
    /** dV/dtheta, m^3/rad. */
    public double volumeRate(double theta) {
        double a = crankRadius(), sin = Math.sin(theta), cos = Math.cos(theta);
        return pistonArea() * a * sin * (1 + a * cos / Math.sqrt(rodM * rodM - a * a * sin * sin));
    }
    /** Cylinder liner area exposed above the piston (crown at the deck at TDC), m^2. */
    public double exposedLiner(double theta) { return Math.PI * boreM * (rodM + crankRadius() - pinHeight(theta)); }

    /** Piston acceleration along the bore (positive away from the crank) per unit crank speed squared, m/rad^2. */
    public double accelerationPerOmegaSquared(double theta) {
        double a = crankRadius(), sin = Math.sin(theta), cos = Math.cos(theta);
        double root = Math.sqrt(rodM * rodM - a * a * sin * sin);
        double cos2 = cos * cos - sin * sin;
        return -a * cos - a * a * cos2 / root - Math.pow(a, 4) * sin * sin * cos * cos / (root * root * root);
    }

    /**
     * Swept volume of an opposed-piston cylinder where two identical pistons share one liner (0.45, e.g. Deltic), m^3.
     * With a non-zero crank phase lead {@code phaseRad}, the minimum volume occurs mid-way between the two individual TDCs,
     * reducing effective swept volume slightly by {@code cos(phaseRad / 2)} to first order.
     */
    public double opposedDisplacement(double phaseRad) {
        return 2 * pistonArea() * strokeM * Math.abs(Math.cos(phaseRad * 0.5));
    }

    /**
     * Instantaneous volume (m^3) of an opposed-piston cylinder whose exhaust piston leads the intake piston by
     * {@code phaseRad} radians (positive phase lead opens and closes exhaust ports before intake ports for uniflow scavenging).
     */
    public double opposedVolume(double theta, double phaseRad) {
        double travelA = rodM + crankRadius() - pinHeight(theta);
        double travelB = rodM + crankRadius() - pinHeight(theta + phaseRad);
        return clearanceM3 + pistonArea() * (travelA + travelB);
    }

    /**
     * Pin height along a secondary cylinder bank driven by an articulated (slave) rod pinned to a master rod at radius
     * {@code knuckleRadiusM} and angle {@code knuckleAngleRad} from the master rod axis (0.45, e.g. X-engine and split-single).
     * {@code masterTheta} is crank angle past the master bank's TDC; {@code bankAngleRad} is the secondary bank angle from the master bank.
     */
    public double articulatedPinHeight(double masterTheta, double bankAngleRad, double knuckleRadiusM, double knuckleAngleRad, double slaveRodM) {
        double a = crankRadius();
        double sinPhi = Math.clamp(a * Math.sin(masterTheta) / rodM, -0.9999, 0.9999);
        double phi = Math.asin(sinPhi);
        // Crankpin in master-bank frame (y along master bore, z across)
        double py = a * Math.cos(masterTheta), pz = a * Math.sin(masterTheta);
        // Wrist-pin knuckle on master rod rotated by (knuckleAngleRad - phi) around +X from the rod line toward master TDC
        double ka = knuckleAngleRad - phi;
        double ky = py + knuckleRadiusM * Math.cos(ka), kz = pz + knuckleRadiusM * Math.sin(ka);
        // Rotate knuckle into secondary bank frame rotated by bankAngleRad
        double cb = Math.cos(bankAngleRad), sb = Math.sin(bankAngleRad);
        double sy = ky * cb + kz * sb;
        double sz = -ky * sb + kz * cb;
        double rem = Math.max(1e-12, slaveRodM * slaveRodM - sz * sz);
        return sy + Math.sqrt(rem);
    }

    /**
     * Typical helical phasing/coupling gear-mesh torque loss fraction for multi-crankshaft engines (0.45):
     * 0 for a single crankshaft, ~1.8% for 2 coupled cranks (H / U), ~2.8% for 3 delta-coupled cranks (Deltic).
     */
    public static double couplingGearLossFraction(int crankshafts) {
        if (crankshafts <= 1) { return 0; }
        if (crankshafts == 2) { return 0.018; }
        return Math.min(0.08, 0.018 + 0.010 * (crankshafts - 2));
    }
}
