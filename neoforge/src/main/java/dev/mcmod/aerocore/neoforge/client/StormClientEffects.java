package dev.mcmod.aerocore.neoforge.client;

import dev.mcmod.aerocore.api.weather.AtmosphericTurbulence;
import dev.mcmod.aerocore.api.weather.StormCell;
import dev.mcmod.aerocore.neoforge.AeroCore;
import dev.mcmod.aerocore.neoforge.MinecraftUnits;
import dev.mcmod.aerocore.neoforge.probe.WorldStorms;
import net.minecraft.client.Minecraft;
import net.minecraft.client.multiplayer.ClientLevel;
import net.minecraft.core.particles.ParticleTypes;
import net.minecraft.sounds.SoundEvents;
import net.minecraft.sounds.SoundSource;
import net.neoforged.api.distmarker.Dist;
import net.neoforged.bus.api.SubscribeEvent;
import net.neoforged.fml.common.EventBusSubscriber;
import net.neoforged.neoforge.client.event.ClientPlayerNetworkEvent;
import net.neoforged.neoforge.client.event.ClientTickEvent;

import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import java.util.Random;

/**
 * 0.45 M2: Local client-side effects inside and near moving {@link StormCell}s:
 * wind-slanted rain & dense mist particles (even when vanilla global weather is clear),
 * sky lightning flashes, and speed-of-sound delayed thunder rumbles.
 */
@EventBusSubscriber(modid = AeroCore.MOD_ID, value = Dist.CLIENT)
public final class StormClientEffects {
    private record PendingThunder(long playTick, double x, double y, double z, float volume, float pitch) {}

    private static final Random RNG = new Random();
    private static final List<PendingThunder> PENDING = new ArrayList<>();
    private static float flashNow, flashPrev;

    private StormClientEffects() {}

    /** Current interpolated sky lightning flash brightness [0..1]. */
    public static float lightningFlash(float partialTick) {
        return flashPrev + (flashNow - flashPrev) * partialTick;
    }

    @SubscribeEvent public static void onDisconnect(ClientPlayerNetworkEvent.LoggingOut event) {
        WorldStorms.clearClient();
        PENDING.clear();
        flashNow = flashPrev = 0f;
    }

    @SubscribeEvent public static void onClientTick(ClientTickEvent.Post event) {
        flashPrev = flashNow;
        flashNow *= 0.62f;
        if (flashNow < 0.01f) { flashNow = 0f; }

        Minecraft mc = Minecraft.getInstance();
        ClientLevel level = mc.level;
        if (level == null || mc.isPaused() || mc.player == null) { return; }

        long tick = level.getGameTime();
        // Play speed-of-sound delayed thunder rumbles when their shockwave reaches the player
        Iterator<PendingThunder> it = PENDING.iterator();
        while (it.hasNext()) {
            PendingThunder pt = it.next();
            if (tick >= pt.playTick()) {
                level.playLocalSound(pt.x(), pt.y(), pt.z(), SoundEvents.LIGHTNING_BOLT_THUNDER,
                        SoundSource.WEATHER, pt.volume(), pt.pitch(), false);
                it.remove();
            }
        }

        if (WorldStorms.field(level).isEmpty()) { return; }
        var cam = mc.gameRenderer.getMainCamera().getPosition();
        double t = tick * MinecraftUnits.TICK_SECONDS;
        StormCell.Sample s = WorldStorms.sample(level, cam.x, cam.y, cam.z, t, 20_000.0);

        // Local wind-driven rain streaks inside a moving squall or supercell
        if (s.rainMmH() > 2.0) {
            int drops = Math.clamp((int) (s.rainMmH() * 0.45), 2, 36);
            double wx = s.windDeltaMps().x() * 0.06, wz = s.windDeltaMps().z() * 0.06;
            for (int i = 0; i < drops; i++) {
                double px = cam.x + (RNG.nextDouble() - 0.5) * 28.0;
                double py = cam.y + 4.0 + RNG.nextDouble() * 14.0;
                double pz = cam.z + (RNG.nextDouble() - 0.5) * 28.0;
                if (level.canSeeSky(net.minecraft.core.BlockPos.containing(px, py, pz))) {
                    level.addParticle(ParticleTypes.RAIN, px, py, pz, wx, -0.85, wz);
                }
            }
            if (s.rainMmH() > 25.0 && tick % 2 == 0) {
                for (int i = 0; i < 4; i++) {
                    double px = cam.x + (RNG.nextDouble() - 0.5) * 20.0;
                    double pz = cam.z + (RNG.nextDouble() - 0.5) * 20.0;
                    int hy = level.getHeight(net.minecraft.world.level.levelgen.Heightmap.Types.MOTION_BLOCKING, (int) px, (int) pz);
                    level.addParticle(ParticleTypes.SPLASH, px, hy + 0.05, pz, 0, 0.1, 0);
                }
            }
        }

        // Drifting low-visibility mist puffs inside dense fog banks
        if (s.visibilityM() < 260.0 && tick % 2 == 0) {
            int puffs = s.visibilityM() < 90.0 ? 5 : 2;
            for (int i = 0; i < puffs; i++) {
                double px = cam.x + (RNG.nextDouble() - 0.5) * 24.0;
                double py = cam.y + (RNG.nextDouble() - 0.3) * 6.0;
                double pz = cam.z + (RNG.nextDouble() - 0.5) * 24.0;
                level.addParticle(ParticleTypes.CLOUD, px, py, pz,
                        s.windDeltaMps().x() * 0.015, 0.004, s.windDeltaMps().z() * 0.015);
            }
        }

        // Lightning flash & speed-of-sound delayed thunder rumble from nearby convective cores
        StormCell nearest = WorldStorms.field(level).nearest(cam.x, cam.z, t, 2200.0);
        if (nearest != null && (nearest.kind() == StormCell.Kind.SUPERCELL || nearest.kind() == StormCell.Kind.SQUALL)) {
            double ratePerTick = (nearest.kind() == StormCell.Kind.SUPERCELL ? 10.0 : 3.2)
                    * nearest.peakIntensity() * nearest.lifeFactor(t) / (60.0 * 20.0);
            if (RNG.nextDouble() < ratePerTick && PENDING.size() < 6) {
                double sx = nearest.centerX(t) + (RNG.nextDouble() - 0.5) * nearest.radiusM();
                double sz = nearest.centerZ(t) + (RNG.nextDouble() - 0.5) * nearest.radiusM();
                double dist = Math.hypot(sx - cam.x, sz - cam.z);
                float strength = (float) Math.clamp(1.0 - dist / 2200.0, 0.12, 1.0);
                flashNow = Math.max(flashNow, strength * (0.65f + 0.35f * RNG.nextFloat()));
                double delayS = AtmosphericTurbulence.thunderDelaySeconds(dist, 285.0);
                long playTick = tick + Math.max(1L, Math.round(delayS * 20.0));
                PENDING.add(new PendingThunder(playTick, cam.x + (sx - cam.x) * 0.02, cam.y + 8, cam.z + (sz - cam.z) * 0.02,
                        strength * 1.4f, 0.72f + 0.28f * RNG.nextFloat()));
            }
        }
    }
}
