package dev.mcmod.aerocore.neoforge.probe;

import dev.mcmod.aerocore.api.weather.StormCell;
import dev.mcmod.aerocore.api.weather.StormField;
import dev.mcmod.aerocore.neoforge.AeroCore;
import dev.mcmod.aerocore.neoforge.MinecraftUnits;
import net.minecraft.core.HolderLookup;
import net.minecraft.nbt.CompoundTag;
import net.minecraft.nbt.ListTag;
import net.minecraft.nbt.Tag;
import net.minecraft.network.FriendlyByteBuf;
import net.minecraft.network.codec.StreamCodec;
import net.minecraft.network.protocol.common.custom.CustomPacketPayload;
import net.minecraft.resources.ResourceKey;
import net.minecraft.resources.ResourceLocation;
import net.minecraft.server.level.ServerLevel;
import net.minecraft.server.level.ServerPlayer;
import net.minecraft.world.level.Level;
import net.minecraft.world.level.saveddata.SavedData;
import net.neoforged.bus.api.SubscribeEvent;
import net.neoforged.fml.common.EventBusSubscriber;
import net.neoforged.neoforge.event.entity.player.PlayerEvent;
import net.neoforged.neoforge.event.tick.LevelTickEvent;
import net.neoforged.neoforge.network.PacketDistributor;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

/**
 * 0.45 M2: Per-dimension dynamic moving storm cells ({@link StormCell} / {@link StormField}), persisted on the server
 * in {@link SavedData} and mirrored to clients via {@link StormsPayload} so physics, sea swell, weather radar, ATIS,
 * fog, local rain, and lightning/thunder all agree on every tick.
 */
@EventBusSubscriber(modid = AeroCore.MOD_ID)
public final class WorldStorms {
    public static final int MAX_CELLS = 16;
    private static final int TICK_INTERVAL = 40;
    private static final double MIN_SPAWN_INTERVAL_S = 180.0;
    private static final boolean GAMETESTS = Boolean.getBoolean("aerocore.gametests");

    private static final Map<ResourceKey<Level>, StormField> CLIENT = new ConcurrentHashMap<>();

    private WorldStorms() {}

    /** Network mirror packet carrying all active moving storm cells for one dimension. */
    public record StormsPayload(ResourceLocation dimension, List<StormCell> cells) implements CustomPacketPayload {
        public static final Type<StormsPayload> TYPE = new Type<>(ResourceLocation.fromNamespaceAndPath(AeroCore.MOD_ID, "world_storms"));
        public static final StreamCodec<FriendlyByteBuf, StormsPayload> STREAM_CODEC = StreamCodec.of(
                (buf, p) -> {
                    buf.writeResourceLocation(p.dimension());
                    int n = Math.min(p.cells().size(), MAX_CELLS);
                    buf.writeVarInt(n);
                    for (int i = 0; i < n; i++) { writeCell(buf, p.cells().get(i)); }
                },
                buf -> {
                    ResourceLocation dim = buf.readResourceLocation();
                    int n = Math.clamp(buf.readVarInt(), 0, MAX_CELLS);
                    List<StormCell> list = new ArrayList<>(n);
                    for (int i = 0; i < n; i++) { list.add(readCell(buf)); }
                    return new StormsPayload(dim, list);
                });
        public StormsPayload { cells = List.copyOf(cells); }
        @Override public Type<StormsPayload> type() { return TYPE; }
    }

    /** Client network receiver called from {@link WaveNetwork}. */
    public static void accept(StormsPayload payload) {
        ResourceKey<Level> key = ResourceKey.create(net.minecraft.core.registries.Registries.DIMENSION, payload.dimension());
        CLIENT.put(key, payload.cells().isEmpty() ? StormField.EMPTY : new StormField(payload.cells()));
    }

    public static void clearClient() { CLIENT.clear(); }

    /** Current active storm field for a dimension (server SavedData or synced client mirror). */
    public static StormField field(Level level) {
        if (level == null) { return StormField.EMPTY; }
        if (level.isClientSide()) { return CLIENT.getOrDefault(level.dimension(), StormField.EMPTY); }
        if (level instanceof ServerLevel server) { return Saved.of(server).field(); }
        return StormField.EMPTY;
    }

    /** Evaluates the combined moving storm field at {@code (x, y, z)} now, layered atop vanilla base visibility. */
    public static StormCell.Sample sample(Level level, double x, double y, double z) {
        return sample(level, x, y, z, level.getGameTime() * MinecraftUnits.TICK_SECONDS, WorldAir.visibilityM(level));
    }

    public static StormCell.Sample sample(Level level, double x, double y, double z, double t, double baseVisibilityM) {
        StormField f = field(level);
        if (f.isEmpty()) {
            return new StormCell.Sample(dev.mcmod.aerocore.api.Vec3d.ZERO, 0, 0, 0f, baseVisibilityM, 0, 0, 0, 0, 0, 0);
        }
        return f.sample(x, y, z, t, baseVisibilityM);
    }

    /**
     * Smooth 3-component directional ocean swell elevation (m) raised locally by active storm cells.
     * Returns strictly {@code 0} when no storms influence {@code (x, z)} so calm water & existing tests stay unchanged.
     */
    public static double swellElevation(Level level, double x, double z, double t) {
        StormField f = field(level);
        if (f.isEmpty()) { return 0.0; }
        StormCell.Sample s = f.sample(x, level.getSeaLevel(), z, t, WorldAir.CLEAR_M);
        double hs = s.swellHsBonusM();
        if (hs <= 0.05) { return 0.0; }
        double wx = s.windDeltaMps().x(), wz = s.windDeltaMps().z();
        double wLen = Math.hypot(wx, wz);
        double dx = wLen > 0.5 ? wx / wLen : 1.0, dz = wLen > 0.5 ? wz / wLen : 0.0;
        // 3 Gerstner-like deep-water linear swell harmonics (wavelengths ~42 m, 27 m, 17 m; omega = sqrt(g * k)).
        double a = hs * 0.28;
        double e1 = 0.58 * Math.sin(0.149 * (x * dx + z * dz) - 1.21 * t);
        double e2 = 0.28 * Math.sin(0.233 * (x * (dx * 0.92 - dz * 0.39) + z * (dz * 0.92 + dx * 0.39)) - 1.51 * t + 1.1);
        double e3 = 0.14 * Math.sin(0.369 * (x * (dx * 0.92 + dz * 0.39) + z * (dz * 0.92 - dx * 0.39)) - 1.90 * t + 2.4);
        return a * (e1 + e2 + e3);
    }

    /** Maximum extra sea elevation amplitude active anywhere in a level (for SeaSurface reach bounds). */
    public static double maxSwellBonus(Level level) {
        StormField f = field(level);
        if (f.isEmpty()) { return 0.0; }
        double max = 0.0;
        for (StormCell c : f.cells()) {
            double bonus = switch (c.kind()) {
                case SUPERCELL -> 4.8 * c.peakIntensity();
                case GALE -> 3.8 * c.peakIntensity();
                case SQUALL -> 2.6 * c.peakIntensity();
                case FOG_BANK -> 0.0;
            };
            max = Math.max(max, bonus * 0.30);
        }
        return max;
    }

    /** Spawns a custom or preset storm cell and syncs all players in the dimension immediately. */
    public static StormCell spawn(ServerLevel level, StormCell.Kind kind, double x, double z,
                                  double vx, double vz, double radiusM, double intensity, double lifetimeS) {
        Saved saved = Saved.of(level);
        double now = level.getGameTime() * MinecraftUnits.TICK_SECONDS;
        StormCell cell = StormCell.preset(saved.nextId++, kind, x, z, vx, vz, radiusM, intensity, now, lifetimeS);
        while (saved.cells.size() >= MAX_CELLS) { saved.cells.remove(0); }
        saved.cells.add(cell);
        saved.rebuild();
        sync(level);
        return cell;
    }

    /** Clears all active moving storm cells in a dimension. */
    public static int clear(ServerLevel level) {
        Saved saved = Saved.of(level);
        int count = saved.cells.size();
        if (count > 0) {
            saved.cells.clear();
            saved.rebuild();
            sync(level);
        }
        return count;
    }

    public static void setNatural(ServerLevel level, boolean enabled) {
        Saved saved = Saved.of(level);
        saved.natural = enabled;
        saved.setDirty();
    }

    public static boolean isNatural(ServerLevel level) { return Saved.of(level).natural; }

    public static void sync(ServerLevel level) {
        PacketDistributor.sendToPlayersInDimension(level, new StormsPayload(level.dimension().location(), Saved.of(level).cells));
    }

    private static void syncTo(ServerPlayer player) {
        if (player.level() instanceof ServerLevel server) {
            PacketDistributor.sendToPlayer(player, new StormsPayload(server.dimension().location(), Saved.of(server).cells));
        }
    }

    @SubscribeEvent public static void onLevelTick(LevelTickEvent.Post event) {
        if (!(event.getLevel() instanceof ServerLevel level)) { return; }
        if (level.getGameTime() % TICK_INTERVAL != 0) { return; }
        Saved saved = Saved.of(level);
        double now = level.getGameTime() * MinecraftUnits.TICK_SECONDS;
        boolean dirty = false;
        int before = saved.cells.size();
        if (before > 0) {
            List<StormCell> alive = StormField.prune(saved.cells, now);
            if (alive.size() != before) {
                saved.cells.clear();
                saved.cells.addAll(alive);
                dirty = true;
            }
        }
        if (!GAMETESTS && saved.natural && level.dimensionType().hasSkyLight() && !level.dimensionType().hasCeiling()
                && !level.players().isEmpty()) {
            double rain = level.getRainLevel(1f), thunder = level.getThunderLevel(1f);
            int target = thunder > 0.3 ? 4 : rain > 0.2 ? 3 : 2;
            if (saved.cells.size() < target && (now - saved.lastNaturalSpawnS) >= MIN_SPAWN_INTERVAL_S) {
                ServerPlayer anchor = level.players().get((int) Math.floorMod(saved.nextId, level.players().size()));
                WorldWind.Reference ref = WorldWind.reference(level);
                StormCell created = StormField.spawnNatural(saved.nextId++, level.getSeed(),
                        anchor.getX(), anchor.getZ(), ref.directionRadians(), Math.max(5.0, ref.speedMps()), rain, thunder, now);
                saved.cells.add(created);
                saved.lastNaturalSpawnS = now;
                dirty = true;
            }
        }
        if (dirty) {
            saved.rebuild();
            sync(level);
        }
    }

    @SubscribeEvent public static void onLogin(PlayerEvent.PlayerLoggedInEvent event) {
        if (event.getEntity() instanceof ServerPlayer p) { syncTo(p); }
    }

    @SubscribeEvent public static void onDimChange(PlayerEvent.PlayerChangedDimensionEvent event) {
        if (event.getEntity() instanceof ServerPlayer p) { syncTo(p); }
    }

    @SubscribeEvent public static void onRespawn(PlayerEvent.PlayerRespawnEvent event) {
        if (event.getEntity() instanceof ServerPlayer p) { syncTo(p); }
    }

    private static void writeCell(FriendlyByteBuf buf, StormCell c) {
        buf.writeVarLong(c.id());
        buf.writeVarInt(c.kind().ordinal());
        buf.writeDouble(c.originX()); buf.writeDouble(c.originZ());
        buf.writeDouble(c.velocityX()); buf.writeDouble(c.velocityZ());
        buf.writeDouble(c.radiusM()); buf.writeDouble(c.baseY()); buf.writeDouble(c.topY());
        buf.writeDouble(c.peakIntensity()); buf.writeDouble(c.peakRainMmH()); buf.writeDouble(c.peakWindMps());
        buf.writeDouble(c.peakUpdraftMps()); buf.writeDouble(c.minVisibilityM());
        buf.writeDouble(c.spawnTimeS()); buf.writeDouble(c.lifetimeS());
    }

    private static StormCell readCell(FriendlyByteBuf buf) {
        long id = buf.readVarLong();
        StormCell.Kind[] kinds = StormCell.Kind.values();
        StormCell.Kind kind = kinds[Math.floorMod(buf.readVarInt(), kinds.length)];
        return new StormCell(id, kind,
                buf.readDouble(), buf.readDouble(), buf.readDouble(), buf.readDouble(),
                Math.max(15.0, buf.readDouble()), buf.readDouble(), buf.readDouble(),
                Math.clamp(buf.readDouble(), 0.0, 1.5), Math.max(0.0, buf.readDouble()), Math.max(0.0, buf.readDouble()),
                buf.readDouble(), Math.max(15.0, buf.readDouble()),
                buf.readDouble(), buf.readDouble());
    }

    private static final class Saved extends SavedData {
        private static final String NAME = "aerocore_storms";
        final List<StormCell> cells = new ArrayList<>();
        boolean natural = true;
        long nextId = 1;
        double lastNaturalSpawnS = -1e6;
        private StormField cached = StormField.EMPTY;

        static Saved of(ServerLevel level) {
            return level.getDataStorage().computeIfAbsent(new Factory<>(Saved::new, Saved::load), NAME);
        }

        StormField field() { return cached; }

        void rebuild() {
            cached = cells.isEmpty() ? StormField.EMPTY : new StormField(cells);
            setDirty();
        }

        static Saved load(CompoundTag tag, HolderLookup.Provider registries) {
            Saved s = new Saved();
            s.natural = !tag.contains("Natural") || tag.getBoolean("Natural");
            s.nextId = Math.max(1L, tag.getLong("NextId"));
            s.lastNaturalSpawnS = tag.contains("LastSpawn") ? tag.getDouble("LastSpawn") : -1e6;
            StormCell.Kind[] kinds = StormCell.Kind.values();
            for (Tag t : tag.getList("Cells", Tag.TAG_COMPOUND)) {
                CompoundTag c = (CompoundTag) t;
                try {
                    StormCell.Kind kind = kinds[Math.floorMod(c.getInt("Kind"), kinds.length)];
                    s.cells.add(new StormCell(c.getLong("Id"), kind,
                            c.getDouble("OX"), c.getDouble("OZ"), c.getDouble("VX"), c.getDouble("VZ"),
                            Math.max(15.0, c.getDouble("R")), c.getDouble("BY"), c.getDouble("TY"),
                            Math.clamp(c.getDouble("I"), 0.0, 1.5), c.getDouble("Rain"), c.getDouble("Wind"),
                            c.getDouble("Up"), Math.max(15.0, c.getDouble("Vis")),
                            c.getDouble("T0"), c.getDouble("Life")));
                } catch (RuntimeException ignored) { }
            }
            s.cached = s.cells.isEmpty() ? StormField.EMPTY : new StormField(s.cells);
            return s;
        }

        @Override public CompoundTag save(CompoundTag tag, HolderLookup.Provider registries) {
            tag.putBoolean("Natural", natural);
            tag.putLong("NextId", nextId);
            tag.putDouble("LastSpawn", lastNaturalSpawnS);
            ListTag list = new ListTag();
            for (StormCell c : cells) {
                CompoundTag ct = new CompoundTag();
                ct.putLong("Id", c.id());
                ct.putInt("Kind", c.kind().ordinal());
                ct.putDouble("OX", c.originX()); ct.putDouble("OZ", c.originZ());
                ct.putDouble("VX", c.velocityX()); ct.putDouble("VZ", c.velocityZ());
                ct.putDouble("R", c.radiusM()); ct.putDouble("BY", c.baseY()); ct.putDouble("TY", c.topY());
                ct.putDouble("I", c.peakIntensity()); ct.putDouble("Rain", c.peakRainMmH()); ct.putDouble("Wind", c.peakWindMps());
                ct.putDouble("Up", c.peakUpdraftMps()); ct.putDouble("Vis", c.minVisibilityM());
                ct.putDouble("T0", c.spawnTimeS()); ct.putDouble("Life", c.lifetimeS());
                list.add(ct);
            }
            tag.put("Cells", list);
            return tag;
        }
    }
}
