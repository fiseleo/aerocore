package dev.mcmod.aerocore.neoforge.vehicle;

import dev.mcmod.aerocore.api.ground.Terrain;
import it.unimi.dsi.fastutil.longs.Long2ObjectOpenHashMap;
import net.minecraft.core.BlockPos;
import net.minecraft.world.level.Level;
import net.minecraft.world.level.block.state.BlockState;

import java.util.Objects;

/**
 * 0.43: the world's blocks as Terrain for vehicles' tools (Part.tools). Which block is what material is a vehicle
 * mod's rule: it registers a resolver (BlockState and position to a Terrain.Cell, or null for none); with none
 * registered nothing is diggable ground and tools find nothing. Blocks in chunks that are not loaded are nothing (it
 * never loads a chunk). Cells are kept until clear() (PartVehicle clears them every tick, as WorldGround's).
 * 0.44: uses Long2ObjectOpenHashMap and a reusable MutableBlockPos to avoid boxing Long/BlockPos per tool sample.
 * 0.48: a resolver may also be told which vehicle's tools ask (VehicleResolver: a machine's own rules, its grade control
 * holding the design level); each vehicle's terrain caches its own cells, so two machines may see a cell differently.
 */
public final class WorldTerrain implements Terrain {
    /** What a block is to a tool: its material, or null (air, water, a plant). */
    @FunctionalInterface
    public interface Resolver { Terrain.Cell resolve(Level level, BlockPos pos, BlockState state); }

    /** 0.48: what a block is to one vehicle's tools (by: the vehicle asking, or null for none). */
    @FunctionalInterface
    public interface VehicleResolver { Terrain.Cell resolve(Level level, BlockPos pos, BlockState state, PartVehicle by); }

    private static volatile VehicleResolver resolver;

    /** A vehicle mod's rule for what blocks are (the last registered wins). */
    public static void register(Resolver r) {
        Objects.requireNonNull(r, "resolver");
        resolver = (level, pos, state, by) -> r.resolve(level, pos, state);
    }

    /** 0.48: a rule that also knows the vehicle asking (the last registered of either kind wins). */
    public static void register(VehicleResolver r) { resolver = Objects.requireNonNull(r, "resolver"); }
    /** Whether a mod has said what blocks are. */
    public static boolean active() { return resolver != null; }

    private final Level level;
    private final PartVehicle by;
    private final Long2ObjectOpenHashMap<Terrain.Cell> cells = new Long2ObjectOpenHashMap<>();
    private final BlockPos.MutableBlockPos cursor = new BlockPos.MutableBlockPos();
    private static final Terrain.Cell NONE = new Terrain.Cell("", dev.mcmod.aerocore.api.earthmoving.Material.LOAM, false, 1);

    public WorldTerrain(Level level) { this(level, null); }

    /** 0.48: the terrain one vehicle's tools see. */
    public WorldTerrain(Level level, PartVehicle by) { this.level = level; this.by = by; }

    /** Forgets the cells seen so far (the blocks may have changed). */
    public void clear() { cells.clear(); }

    @Override public Terrain.Cell cell(int x, int y, int z) {
        VehicleResolver r = resolver;
        if (r == null) { return null; }
        long key = BlockPos.asLong(x, y, z);
        Terrain.Cell c = cells.get(key);
        if (c == null) {
            cursor.set(x, y, z);
            if (!level.isLoaded(cursor)) {
                c = null;
            } else {
                BlockState state = level.getBlockState(cursor);
                c = state.isAir() ? null : r.resolve(level, cursor.immutable(), state, by);
            }
            cells.put(key, c == null ? NONE : c);
            return c;
        }
        return c == NONE ? null : c;
    }
}
