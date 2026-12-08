package dev.mcmod.aerocore.neoforge.client;

import com.mojang.blaze3d.vertex.PoseStack;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.mesh.Mesh;
import dev.mcmod.aerocore.api.mesh.MeshBaker;

/**
 * 0.45 M3/M7: Reusable additive shell renderers for transonic Prandtl-Glauert condensation vapor cones
 * (Mach 0.94..1.08) and hypersonic reentry plasma bow-shock sheaths around blunt capsules/heat shields.
 */
public final class VaporConeRenderer {
    private static final int SEGMENTS = 28;

    private VaporConeRenderer() {}

    /**
     * Draws a crisp multi-layered Prandtl-Glauert vapor cone centered at {@code xCenter} along the vehicle's +X axis.
     *
     * @param strength condensation intensity [0..1] (peaks near Mach 1.0)
     * @param radiusM  base skirt radius of the vapor disc (typically ~0.45 * wingspan)
     * @param lengthM  axial cone length (m)
     */
    public static void drawVaporCone(PartLayers layers, PoseStack stack, double xCenter, double radiusM, double lengthM,
                                     double strength, double seconds) {
        if (!(strength > 0.03) || !(radiusM > 0.2)) { return; }
        double s = Math.clamp(strength, 0.0, 1.0);
        double pulse = 1.0 + 0.04 * Math.sin(seconds * 29.0);
        double r = radiusM * pulse;
        double l = Math.max(0.4, lengthM);
        int aRim = (int) Math.round(145 * s);
        int aMid = (int) Math.round(195 * s);
        int white0 = 0x00f0f6ff;
        int whiteMid = (aMid << 24) | 0xeaf4ff;
        int whiteRim = (aRim << 24) | 0xdceeff;

        Mesh m = new Mesh();
        // Outer translucent condensation skirt curving back from fuselage shock front
        m.lathe(new Vec3d(xCenter + 0.55 * l, 0, 0), new Vec3d(xCenter - 0.55 * l, 0, 0),
                new double[]{0.0, 0.45, 0.78, 1.0},
                new double[]{0.08 * r, 0.55 * r, r, 1.04 * r},
                new int[]{white0, whiteMid, whiteRim, white0}, SEGMENTS, whiteMid, false);
        // Tight bright inner Prandtl-Glauert shock disc right at the throat
        m.lathe(new Vec3d(xCenter + 0.16 * l, 0, 0), new Vec3d(xCenter - 0.14 * l, 0, 0),
                new double[]{0.0, 0.5, 1.0},
                new double[]{0.12 * r, 0.72 * r, 0.16 * r},
                new int[]{white0, whiteMid, white0}, SEGMENTS, whiteMid, false);
        layers.glow(MeshBaker.bake(m, null), stack, 0xffffffff, false);
    }

    /**
     * Draws an incandescent hypersonic reentry plasma bow-shock sheath enveloping a forward/bottom heat shield.
     * Axis points into the velocity direction; local origin at stagnation face, plasma trails along {@code -Y} or {@code -X}.
     */
    public static void drawPlasmaSheath(PartLayers layers, PoseStack stack, Vec3d noseLocal, Vec3d trailDir,
                                        double radiusM, double lengthM, float intensity, double seconds) {
        if (!(intensity > 0.04f) || !(radiusM > 0.15)) { return; }
        double s = Math.clamp(intensity, 0.0, 1.0);
        double flicker = 1.0 + 0.07 * Math.sin(seconds * 43.0) + 0.04 * Math.cos(seconds * 71.0);
        Vec3d dir = trailDir.lengthSquared() > 1e-6 ? trailDir.normalized() : new Vec3d(-1, 0, 0);
        Vec3d tip = noseLocal.add(dir.scale(lengthM * flicker));
        int core = ((int) Math.round(210 * s) << 24) | 0xfff0c2;
        int mid = ((int) Math.round(175 * s) << 24) | 0xff7b29;
        int tail = ((int) Math.round(80 * s) << 24) | 0xd93878;
        int clear = 0x00b02060;
        Mesh m = new Mesh();
        m.lathe(noseLocal, tip,
                new double[]{0.0, 0.16, 0.45, 0.80, 1.0},
                new double[]{0.15 * radiusM, 1.12 * radiusM, 1.38 * radiusM, 1.25 * radiusM, 0.45 * radiusM},
                new int[]{core, core, mid, tail, clear}, 24, mid, false);
        layers.glow(MeshBaker.bake(m, null), stack, 0xffffffff, false);
    }
}
