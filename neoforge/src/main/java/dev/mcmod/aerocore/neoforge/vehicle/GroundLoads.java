package dev.mcmod.aerocore.neoforge.vehicle;

import dev.mcmod.aerocore.api.AppliedForce;
import dev.mcmod.aerocore.api.Vec3d;
import it.unimi.dsi.fastutil.longs.Long2IntOpenHashMap;
import it.unimi.dsi.fastutil.longs.Long2ObjectOpenHashMap;
import net.minecraft.core.BlockPos;
import net.minecraft.resources.ResourceKey;
import net.minecraft.world.level.Level;
import net.neoforged.bus.api.SubscribeEvent;
import net.neoforged.fml.common.EventBusSubscriber;
import net.neoforged.neoforge.event.server.ServerStoppedEvent;

import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Where vehicles press on the world (0.48), for structures that carry them: a mod watches block cells (a bridge's deck,
 * a road's surface) and reads, after each tick, the force each vehicle put on each watched cell (PartVehicle.groundLoads).
 * <p>Every CONTACT force of a vehicle's substep (its wheels' and tracks' forces at their patches, the contact solver's at
 * its touching points) is turned round and put on the cell it pushes into: the cell holding its point moved 5 cm against
 * the force and 2 cm down (so a tyre's sideways grip at a block's top face still lands in that block). The forces are
 * averaged over the tick's substeps (a vehicle asleep at rest keeps its last). A rider's weight on its seat pushes up into the vehicle and lands nowhere watched;
 * it reaches the ground through the wheels like the rest.
 * <p>Read only: nothing here changes the step. With no cell watched in a level its vehicles do no work for this.
 * Watching counts: two owners of a cell each unwatch it. Server thread only; cleared when the server stops (owners watch
 * again when their structures load).
 */
@EventBusSubscriber(modid = dev.mcmod.aerocore.neoforge.AeroCore.MOD_ID)
public final class GroundLoads {
    private GroundLoads() {}

    private static final Map<ResourceKey<Level>, Long2IntOpenHashMap> WATCHED = new HashMap<>();

    /** How far a force's point is moved against it, and down, to find the cell it pushes (m). */
    static final double INTO_M = 0.05, DOWN_M = 0.02;

    public static void watch(Level level, BlockPos cell) { watch(level, cell.asLong()); }

    public static void watch(Level level, long cell) {
        WATCHED.computeIfAbsent(level.dimension(), k -> new Long2IntOpenHashMap()).addTo(cell, 1);
    }

    public static void unwatch(Level level, BlockPos cell) { unwatch(level, cell.asLong()); }

    public static void unwatch(Level level, long cell) {
        Long2IntOpenHashMap m = WATCHED.get(level.dimension());
        if (m == null) { return; }
        int left = m.addTo(cell, -1) - 1;
        if (left <= 0) { m.remove(cell); }
        if (m.isEmpty()) { WATCHED.remove(level.dimension()); }
    }

    public static boolean watched(Level level, long cell) {
        Long2IntOpenHashMap m = WATCHED.get(level.dimension());
        return m != null && m.containsKey(cell);
    }

    /** Whether any cell is watched in a level. */
    public static boolean watching(Level level) {
        Long2IntOpenHashMap m = WATCHED.get(level.dimension());
        return m != null && !m.isEmpty();
    }

    /** How many cells are watched in a level. */
    public static int count(Level level) {
        Long2IntOpenHashMap m = WATCHED.get(level.dimension());
        return m == null ? 0 : m.size();
    }

    @SubscribeEvent
    static void stopped(ServerStoppedEvent event) { WATCHED.clear(); }

    /** The cell a force at a world point pushes into. */
    static long cell(Vec3d point, Vec3d force) {
        double len = force.length();
        double nx = len > 0 ? force.x() / len : 0, ny = len > 0 ? force.y() / len : 0, nz = len > 0 ? force.z() / len : 0;
        return BlockPos.asLong((int) Math.floor(point.x() - INTO_M * nx), (int) Math.floor(point.y() - INTO_M * ny - DOWN_M), (int) Math.floor(point.z() - INTO_M * nz));
    }

    /** One vehicle's sums over a tick's substeps. */
    static final class Tally {
        private final Long2ObjectOpenHashMap<double[]> sums = new Long2ObjectOpenHashMap<>();
        private int substeps;
        private Map<Long, Vec3d> last = Map.of();

        /** A substep's forces (offsets from origin, world axes). */
        void add(Level level, Vec3d origin, List<AppliedForce> forces) {
            substeps++;
            if (!watching(level)) { return; }
            for (AppliedForce f : forces) {
                if (f.kind() != AppliedForce.Kind.CONTACT) { continue; }
                Vec3d force = f.force();
                if (force.x() == 0 && force.y() == 0 && force.z() == 0) { continue; }
                long cell = cell(origin.add(f.offset()), force);
                if (!watched(level, cell)) { continue; }
                double[] s = sums.computeIfAbsent(cell, k -> new double[3]);
                s[0] -= force.x(); s[1] -= force.y(); s[2] -= force.z();
            }
        }

        /**
         * Ends the tick: the averages become the vehicle's ground loads. A tick it did not step (asleep at rest) keeps the
         * last: a parked vehicle still weighs on its cells.
         */
        void publish() {
            if (substeps == 0) { return; }
            if (sums.isEmpty()) {
                last = Map.of();
            } else {
                Map<Long, Vec3d> out = new HashMap<>(sums.size() * 2);
                double inv = 1.0 / Math.max(1, substeps);
                for (Long2ObjectOpenHashMap.Entry<double[]> e : sums.long2ObjectEntrySet()) {
                    double[] s = e.getValue();
                    out.put(e.getLongKey(), new Vec3d(s[0] * inv, s[1] * inv, s[2] * inv));
                }
                last = Collections.unmodifiableMap(out);
                sums.clear();
            }
            substeps = 0;
        }

        Map<Long, Vec3d> last() { return last; }

        void clear() { sums.clear(); substeps = 0; last = Map.of(); }
    }
}
