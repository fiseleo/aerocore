package dev.mcmod.aerocore.api.earthmoving;

import java.util.Objects;

/**
 * Forestry cutting, felling, wood-chipping and stump-grinding mechanics (0.44, M3), using specific kerf cutting energy
 * after Kivimaa (1950) &amp; Koch (1964, <i>Wood Machining Processes</i>) and NREL/ASABE biomass comminution data.
 */
public final class Forestry {
    private Forestry() {}

    /** Bulk swell factor from solid green wood (m³) to loose woodchips (m³), typically 2.5–2.8. */
    public static final double CHIP_SWELL = 2.6;

    /** Representative green timber species groups with density (kg/m³), kerf specific energy (J/m³) and chipper energy (J/kg). */
    public enum Wood {
        /** Spruce / pine / fir (Minecraft spruce, pale softwoods). */
        SOFTWOOD(500.0, 32.0e6, 14_000.0),
        /** Birch / cherry / bamboo-like light hardwoods. */
        MEDIUM_HARDWOOD(640.0, 48.0e6, 19_000.0),
        /** Oak / dark oak / beech / maple. */
        HARDWOOD(760.0, 62.0e6, 24_000.0),
        /** Jungle / acacia / mangrove dense tropical timber. */
        DENSE_TROPICAL(880.0, 78.0e6, 30_000.0);

        public final double densityKgM3;
        /** Specific cross-grain kerf cutting energy (J/m³ of wood turned into sawdust). */
        public final double specificCutJPerM3;
        /** Specific comminution energy to chip whole logs to 20–30 mm fuel chips (J/kg green wood). */
        public final double chipEnergyJPerKg;

        Wood(double densityKgM3, double specificCutJPerM3, double chipEnergyJPerKg) {
            this.densityKgM3 = densityKgM3;
            this.specificCutJPerM3 = specificCutJPerM3;
            this.chipEnergyJPerKg = chipEnergyJPerKg;
        }
    }

    /** Result of a continuous chainsaw or circular felling-disc kerf cut. */
    public record SawCut(double tangentialForceN, double feedForceN, double powerW, double torqueNm, double chipRateM3PerS) {}

    /** Result of a rotary drum/disc wood chipper or stump grinder under load. */
    public record ChipLoad(double torqueNm, double powerW, double looseChipM3PerS) {}

    /**
     * Hydraulic harvester / feller-buncher chainsaw bar cut.
     *
     * @param wood          timber group
     * @param kerfM         saw chain kerf width (m, typically 0.008–0.012 m)
     * @param stemDiameterM stem width currently engaged by bar (m)
     * @param chainSpeedMps linear chain speed (m/s, typically 30–45 m/s on harvester heads)
     * @param feedSpeedMps  bar plunge speed into the trunk (m/s)
     * @param sprocketRadiusM drive sprocket pitch radius (m, for motor torque)
     */
    public static SawCut chainsaw(Wood wood, double kerfM, double stemDiameterM, double chainSpeedMps,
                                  double feedSpeedMps, double sprocketRadiusM) {
        Objects.requireNonNull(wood, "wood");
        double vChain = Math.max(0.0, Math.abs(chainSpeedMps));
        double vFeed = Math.max(0.0, Math.abs(feedSpeedMps));
        if (kerfM <= 0 || stemDiameterM <= 0 || vChain < 0.1 || vFeed <= 1e-6) {
            return new SawCut(0, 0, 0, 0, 0);
        }
        double solidRemovedM3PerS = kerfM * stemDiameterM * vFeed;
        // Include ~18 % guide-bar friction loss alongside chip-removal specific cutting energy.
        double cutPowerW = solidRemovedM3PerS * wood.specificCutJPerM3 * 1.18;
        double fTan = cutPowerW / vChain;
        double fFeed = 0.42 * fTan; // Kivimaa radial-to-main force ratio for slightly worn chisel teeth
        double torque = fTan * Math.max(0.015, sprocketRadiusM);
        return new SawCut(fTan, fFeed, cutPowerW, torque, solidRemovedM3PerS * CHIP_SWELL);
    }

    /**
     * High-speed hot-saw circular felling disc (feller-buncher).
     */
    public static SawCut fellingDisc(Wood wood, double discRadiusM, double kerfM, double stemDiameterM,
                                     double omegaRadPerS, double feedSpeedMps) {
        double r = Math.max(0.1, discRadiusM);
        double w = Math.abs(omegaRadPerS);
        double rimSpeed = r * w;
        if (rimSpeed < 0.5 || feedSpeedMps <= 1e-6 || stemDiameterM <= 0 || kerfM <= 0) {
            return new SawCut(0, 0, 0, 0, 0);
        }
        double solidM3PerS = kerfM * Math.min(stemDiameterM, 1.4 * r) * Math.abs(feedSpeedMps);
        // Windage + kerf cutting (carbide teeth have ~10 % lower friction than bar chains).
        double cutW = solidM3PerS * wood.specificCutJPerM3 * 1.08;
        double fTan = cutW / rimSpeed;
        return new SawCut(fTan, 0.35 * fTan, cutW, fTan * r, solidM3PerS * CHIP_SWELL);
    }

    /**
     * Time (s) required to sever a circular log at given power budget (W).
     */
    public static double severTimeS(Wood wood, double logDiameterM, double kerfM, double availablePowerW) {
        Objects.requireNonNull(wood, "wood");
        if (logDiameterM <= 0 || kerfM <= 0) { return 0.0; }
        if (availablePowerW <= 1.0) { return Double.POSITIVE_INFINITY; }
        double areaM2 = 0.25 * Math.PI * logDiameterM * logDiameterM;
        double energyJ = areaM2 * kerfM * wood.specificCutJPerM3 * 1.18;
        return energyJ / availablePowerW;
    }

    /**
     * PTO- or engine-driven rotary wood chipper load.
     */
    public static ChipLoad chipper(Wood wood, double feedKgPerS, double omegaRadPerS) {
        Objects.requireNonNull(wood, "wood");
        double feed = Math.max(0.0, feedKgPerS);
        double w = Math.max(0.5, Math.abs(omegaRadPerS));
        if (feed <= 1e-6) {
            return new ChipLoad(0, 0, 0);
        }
        // 85 % mechanical efficiency for blower/drum windage + knives
        double powerW = feed * wood.chipEnergyJPerKg / 0.85;
        double looseM3PerS = (feed / wood.densityKgM3) * CHIP_SWELL;
        return new ChipLoad(powerW / w, powerW, looseM3PerS);
    }

    /**
     * Hydraulic/PTO stump grinder wheel load.
     */
    public static ChipLoad stumpGrinder(Wood wood, double kerfWidthM, double cutDepthM, double sweepSpeedMps, double omegaRadPerS) {
        Objects.requireNonNull(wood, "wood");
        double w = Math.max(0.5, Math.abs(omegaRadPerS));
        double solidM3PerS = Math.max(0.0, kerfWidthM) * Math.max(0.0, cutDepthM) * Math.max(0.0, Math.abs(sweepSpeedMps));
        if (solidM3PerS <= 1e-8) { return new ChipLoad(0, 0, 0); }
        // Root/stump wood with soil grit uses ~1.35x nominal specific cutting energy.
        double powerW = solidM3PerS * wood.specificCutJPerM3 * 1.35;
        return new ChipLoad(powerW / w, powerW, solidM3PerS * CHIP_SWELL);
    }
}
