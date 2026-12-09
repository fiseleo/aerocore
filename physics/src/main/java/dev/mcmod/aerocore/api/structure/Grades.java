package dev.mcmod.aerocore.api.structure;

import dev.mcmod.aerocore.api.frame.FrameMaterial;

/**
 * Construction materials by their standard grades (0.48), characteristic values (MPa written as Pa).
 * <ul>
 * <li>Structural steel, EN 10025-2 and -4 as EN 1993-1-1 Table 3.1: yield and ultimate strength for elements up to 40 mm
 * and 40–80 mm thick; E 210 GPa, G 81 GPa, 7850 kg/m³.</li>
 * <li>Reinforcing steel: B500B (EN 1992-1-1 Annex C, f_yk 500 MPa, k ≥ 1.08) and ASTM A615 Grade 60 (420 MPa yield,
 * 620 MPa tensile); E_s 200 GPa.</li>
 * <li>Prestressing strand: Y1860S7 (EN 10138-3; AASHTO M203 Grade 270): f_pk 1860 MPa, f_p0.1k 1640 MPa, E_p 195 GPa;
 * the 15.7 mm strand's 150 mm² and the 12.5 mm's 93 mm².</li>
 * <li>Concrete, EN 1992-1-1 Table 3.1, C12/15 to C50/60: f_ck (cylinder), f_cm = f_ck + 8, f_ctm = 0.30 f_ck^(2/3),
 * E_cm = 22 (f_cm / 10)^0.3 GPa, Poisson 0.2; 2400 kg/m³ plain, 2500 reinforced.</li>
 * <li>Glued laminated timber GL24h (EN 14080): f_m,k 24 MPa, f_t,0,k 19.2, f_c,0,k 24, f_v,k 3.5, E_0,mean 11.5 GPa,
 * G_mean 0.65 GPa, 420 kg/m³ mean.</li>
 * </ul>
 * frame() gives each as a FrameMaterial for FrameAnalysis, its "yield" the strength its usage is measured against (steel's
 * yield; concrete's f_ck, which only fits members in compression; timber's bending strength).
 */
public final class Grades {
    private Grades() {}

    public static final double STEEL_DENSITY = 7850, STEEL_MODULUS_PA = 210e9, STEEL_SHEAR_MODULUS_PA = 81e9;
    public static final double REBAR_MODULUS_PA = 200e9, STRAND_MODULUS_PA = 195e9;
    public static final double CONCRETE_DENSITY = 2400, REINFORCED_DENSITY = 2500, CONCRETE_POISSON = 0.2;
    /** The ultimate compressive strain of the rectangular block (EN 1992-1-1 Table 3.1, up to C50/60). */
    public static final double CONCRETE_ULTIMATE_STRAIN = 0.0035;

    /** Structural steel. */
    public enum Steel {
        S235(235, 360, 215, 360), S275(275, 430, 255, 410), S355(355, 490, 335, 470), S420(420, 520, 390, 520), S460(460, 540, 430, 530);

        private final double fy40, fu40, fy80, fu80;

        Steel(double fy40, double fu40, double fy80, double fu80) { this.fy40 = fy40 * 1e6; this.fu40 = fu40 * 1e6; this.fy80 = fy80 * 1e6; this.fu80 = fu80 * 1e6; }

        /** Yield strength (Pa) of an element of a thickness (m; up to 80 mm by the table, thicker taken as 80). */
        public double yieldPa(double thicknessM) { return thicknessM <= 0.040 ? fy40 : fy80; }
        public double ultimatePa(double thicknessM) { return thicknessM <= 0.040 ? fu40 : fu80; }
        public double yieldPa() { return fy40; }
        public FrameMaterial frame(double thicknessM) { return new FrameMaterial(STEEL_DENSITY, STEEL_MODULUS_PA, STEEL_SHEAR_MODULUS_PA, yieldPa(thicknessM)); }
        public FrameMaterial frame() { return frame(0.02); }
    }

    /** Reinforcing bar. */
    public enum Rebar {
        B500B(500, 540), GR60(420, 620);

        private final double fyk, ftk;

        Rebar(double fyk, double ftk) { this.fyk = fyk * 1e6; this.ftk = ftk * 1e6; }

        public double yieldPa() { return fyk; }
        public double tensilePa() { return ftk; }
        public double modulusPa() { return REBAR_MODULUS_PA; }
        /** A bar's area (m²) from its diameter (m). */
        public static double barAreaM2(double diameterM) { return Math.PI * diameterM * diameterM / 4; }
    }

    /** Prestressing strand (7-wire, low relaxation). */
    public enum Strand {
        Y1860(1860, 1640);

        private final double fpk, fp01k;

        Strand(double fpk, double fp01k) { this.fpk = fpk * 1e6; this.fp01k = fp01k * 1e6; }

        public double tensilePa() { return fpk; }
        public double proofPa() { return fp01k; }
        public double modulusPa() { return STRAND_MODULUS_PA; }
        public static final double AREA_15_7_M2 = 150e-6, AREA_12_5_M2 = 93e-6;
        /** The stress a strand may be jacked to: min(0.8 f_pk, 0.9 f_p0.1k) (EN 1992-1-1 5.10.2.1). */
        public double jackingPa() { return Math.min(0.8 * fpk, 0.9 * fp01k); }
    }

    /** Concrete strength classes. */
    public enum Concrete {
        C12_15(12, 15), C16_20(16, 20), C20_25(20, 25), C25_30(25, 30), C30_37(30, 37), C35_45(35, 45), C40_50(40, 50), C45_55(45, 55), C50_60(50, 60);

        private final double fck, cube;

        Concrete(double fck, double cube) { this.fck = fck * 1e6; this.cube = cube * 1e6; }

        /** Characteristic cylinder strength f_ck (Pa). */
        public double characteristicPa() { return fck; }
        public double cubePa() { return cube; }
        /** Mean compressive strength f_cm = f_ck + 8 MPa. */
        public double meanPa() { return fck + 8e6; }
        /** Mean tensile strength f_ctm = 0.30 f_ck^(2/3) (MPa). */
        public double tensilePa() { return 0.30 * Math.pow(fck / 1e6, 2.0 / 3) * 1e6; }
        /** Secant modulus E_cm = 22 (f_cm / 10)^0.3 GPa. */
        public double modulusPa() { return 22e9 * Math.pow(meanPa() / 1e6 / 10, 0.3); }
        public double shearModulusPa() { return modulusPa() / (2 * (1 + CONCRETE_POISSON)); }
        public String label() { return name().replace('_', '/'); }
        public FrameMaterial frame(boolean reinforced) {
            return new FrameMaterial(reinforced ? REINFORCED_DENSITY : CONCRETE_DENSITY, modulusPa(), shearModulusPa(), fck);
        }

        /** The highest class whose f_ck a cylinder strength (Pa) reaches; null below C12/15. */
        public static Concrete reached(double cylinderPa) {
            Concrete best = null;
            for (Concrete c : values()) { if (cylinderPa >= c.fck) { best = c; } }
            return best;
        }
    }

    /** Glued laminated timber. */
    public enum Timber {
        GL24H(24, 19.2, 24, 3.5, 11.5e3, 650, 420);

        private final double fm, ft, fc, fv, e, g, density;

        Timber(double fm, double ft, double fc, double fv, double eMpa, double gMpa, double density) {
            this.fm = fm * 1e6; this.ft = ft * 1e6; this.fc = fc * 1e6; this.fv = fv * 1e6; this.e = eMpa * 1e6; this.g = gMpa * 1e6; this.density = density;
        }

        public double bendingPa() { return fm; }
        public double tensionPa() { return ft; }
        public double compressionPa() { return fc; }
        public double shearPa() { return fv; }
        public double modulusPa() { return e; }
        public double shearModulusPa() { return g; }
        public double densityKgM3() { return density; }
        public FrameMaterial frame() { return new FrameMaterial(density, e, g, fm); }
    }
}
