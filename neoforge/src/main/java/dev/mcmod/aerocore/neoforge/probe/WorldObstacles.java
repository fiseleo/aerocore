package dev.mcmod.aerocore.neoforge.probe;

import dev.mcmod.aerocore.api.CollisionSphere;
import dev.mcmod.aerocore.api.ContactMaterial;
import dev.mcmod.aerocore.api.RigidBodyProperties;
import dev.mcmod.aerocore.api.RigidBodyState;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.WorldBox;
import it.unimi.dsi.fastutil.longs.LongOpenHashSet;
import net.minecraft.core.BlockPos;
import net.minecraft.util.Mth;
import net.minecraft.world.entity.Entity;
import net.minecraft.world.level.Level;
import net.minecraft.world.level.block.state.BlockState;
import net.minecraft.world.level.border.WorldBorder;
import net.minecraft.world.level.levelgen.Heightmap;
import net.minecraft.world.phys.AABB;
import net.minecraft.world.phys.shapes.CollisionContext;
import net.minecraft.world.phys.shapes.Shapes;
import net.minecraft.world.phys.shapes.VoxelShape;

import java.util.ArrayList;
import java.util.List;

/** Static contact boxes around an entity: block and entity collision shapes plus the world border. */
public final class WorldObstacles {
    private WorldObstacles() {}

    /**
     * Obstacles are one-way: the solver pushes the moving body, never these blocks or entities. Block boxes carry
     * their block's material (BlockMaterials); entity boxes use the body's default.
     */
    public static List<WorldBox> collect(Entity self, AABB region) {
        List<WorldBox> boxes = new ArrayList<>();
        Level level = self.level();
        CollisionContext context = CollisionContext.of(self);
        int x0 = Mth.floor(region.minX) - 1, z0 = Mth.floor(region.minZ) - 1, x1 = Mth.floor(region.maxX) + 1, z1 = Mth.floor(region.maxZ) + 1;
        int y0 = Mth.floor(region.minY) - 1, y1 = Math.min(Mth.floor(region.maxY) + 1, maxHeight(level, x0, z0, x1, z1, Mth.floor(region.maxY) + 1));
        if (y0 <= y1) {
            BlockPos.MutableBlockPos pos = new BlockPos.MutableBlockPos();
            for (int y = y0; y <= y1; y++) {
                for (int x = x0; x <= x1; x++) {
                    for (int z = z0; z <= z1; z++) {
                        pos.set(x, y, z);
                        addBlock(level, context, pos, region, boxes);
                    }
                }
            }
        }
        addEntitiesAndBorder(self, level, region, boxes);
        return boxes;
    }

    /**
     * 0.44: collects static obstacles only within each collision sphere's inflated reach (clamped to region), skipping
     * empty sky inside a tall or long-boomed machine's monolithic AABB while retaining a 1-block neighbour ring for
     * ContactSolver's internal-edge suppression.
     */
    public static List<WorldBox> collectForSpheres(Entity self, RigidBodyState state, RigidBodyProperties props,
                                                   List<CollisionSphere> shape, double[] margins, AABB region) {
        List<WorldBox> boxes = new ArrayList<>();
        Level level = self.level();
        CollisionContext context = CollisionContext.of(self);
        int rx0 = Mth.floor(region.minX) - 1, ry0 = Mth.floor(region.minY) - 1, rz0 = Mth.floor(region.minZ) - 1;
        int rx1 = Mth.floor(region.maxX) + 1, ry1 = Mth.floor(region.maxY) + 1, rz1 = Mth.floor(region.maxZ) + 1;
        LongOpenHashSet seen = new LongOpenHashSet();
        BlockPos.MutableBlockPos pos = new BlockPos.MutableBlockPos();
        for (int k = 0; k < shape.size(); k++) {
            CollisionSphere sphere = shape.get(k);
            Vec3d center = state.position().add(state.worldOffset(props, sphere.centerLocal()));
            double reach = sphere.radiusM() + margins[k];
            int x0 = Math.max(rx0, Mth.floor(center.x() - reach) - 1);
            int x1 = Math.min(rx1, Mth.floor(center.x() + reach) + 1);
            int z0 = Math.max(rz0, Mth.floor(center.z() - reach) - 1);
            int z1 = Math.min(rz1, Mth.floor(center.z() + reach) + 1);
            int y0 = Math.max(ry0, Mth.floor(center.y() - reach) - 1);
            int y1 = Math.min(ry1, Mth.floor(center.y() + reach) + 1);
            if (x0 > x1 || z0 > z1 || y0 > y1) { continue; }
            if (y1 - y0 > 4) { y1 = Math.min(y1, maxHeight(level, x0, z0, x1, z1, y1)); }
            for (int y = y0; y <= y1; y++) {
                for (int x = x0; x <= x1; x++) {
                    for (int z = z0; z <= z1; z++) {
                        if (!seen.add(BlockPos.asLong(x, y, z))) { continue; }
                        pos.set(x, y, z);
                        addBlock(level, context, pos, region, boxes);
                    }
                }
            }
        }
        addEntitiesAndBorder(self, level, region, boxes);
        return boxes;
    }

    private static int maxHeight(Level level, int x0, int z0, int x1, int z1, int fallback) {
        int top = level.getMinBuildHeight();
        for (int x = x0; x <= x1; x++) {
            for (int z = z0; z <= z1; z++) {
                if (!level.hasChunk(x >> 4, z >> 4)) { return fallback; }
                top = Math.max(top, level.getHeight(Heightmap.Types.MOTION_BLOCKING, x, z));
            }
        }
        return top;
    }

    private static void addBlock(Level level, CollisionContext context, BlockPos.MutableBlockPos pos, AABB region, List<WorldBox> boxes) {
        BlockState state = level.getBlockState(pos);
        if (state.isAir()) { return; }
        VoxelShape shape = state.getCollisionShape(level, pos, context);
        if (shape.isEmpty()) { return; }
        ContactMaterial material = BlockMaterials.of(state);
        int bx = pos.getX(), by = pos.getY(), bz = pos.getZ();
        if (shape == Shapes.block()) {
            if (bx + 1 > region.minX && bx < region.maxX && by + 1 > region.minY && by < region.maxY && bz + 1 > region.minZ && bz < region.maxZ) {
                boxes.add(new WorldBox(new Vec3d(bx, by, bz), new Vec3d(bx + 1, by + 1, bz + 1), material));
            }
            return;
        }
        for (AABB box : shape.move(bx, by, bz).toAabbs()) {
            if (box.intersects(region)) { boxes.add(new WorldBox(new Vec3d(box.minX, box.minY, box.minZ), new Vec3d(box.maxX, box.maxY, box.maxZ), material)); }
        }
    }

    private static void addEntitiesAndBorder(Entity self, Level level, AABB region, List<WorldBox> boxes) {
        for (VoxelShape shape : level.getEntityCollisions(self, region)) { for (AABB box : shape.toAabbs()) { boxes.add(box(box)); } }
        WorldBorder border = level.getWorldBorder();
        double x0 = region.minX - 1, y0 = region.minY - 1, z0 = region.minZ - 1, x1 = region.maxX + 1, y1 = region.maxY + 1, z1 = region.maxZ + 1;
        // Finite boxes stand in for the outside of the world border near this region.
        if (x0 < border.getMinX()) { boxes.add(new WorldBox(new Vec3d(x0, y0, z0), new Vec3d(border.getMinX(), y1, z1))); }
        if (x1 > border.getMaxX()) { boxes.add(new WorldBox(new Vec3d(border.getMaxX(), y0, z0), new Vec3d(x1, y1, z1))); }
        if (z0 < border.getMinZ()) { boxes.add(new WorldBox(new Vec3d(x0, y0, z0), new Vec3d(x1, y1, border.getMinZ()))); }
        if (z1 > border.getMaxZ()) { boxes.add(new WorldBox(new Vec3d(x0, y0, border.getMaxZ()), new Vec3d(x1, y1, z1))); }
    }

    /**
     * Obstacles along a fast body's path (0.28): the blocks in each box of the corridor (each block once), skipping the
     * part of a box above the terrain (the highest motion-blocking block of its columns: nothing to hit there, so a
     * vehicle high over the ground reads no blocks however fast it goes), then entities and the world border as collect.
     */
    public static List<WorldBox> collect(Entity self, List<AABB> corridor) {
        List<WorldBox> boxes = new ArrayList<>();
        Level level = self.level();
        CollisionContext context = CollisionContext.of(self);
        java.util.Set<Long> seen = new java.util.HashSet<>();
        for (AABB region : corridor) {
            int x0 = Mth.floor(region.minX) - 1, z0 = Mth.floor(region.minZ) - 1, x1 = Mth.floor(region.maxX) + 1, z1 = Mth.floor(region.maxZ) + 1;
            // (columns of chunks that are not loaded are skipped: reading them would generate them here)
            int top = level.getMinBuildHeight();
            for (int x = x0; x <= x1; x++) for (int z = z0; z <= z1; z++) {
                if (!level.hasChunk(x >> 4, z >> 4)) { continue; }
                top = Math.max(top, level.getHeight(net.minecraft.world.level.levelgen.Heightmap.Types.MOTION_BLOCKING, x, z));
            }
            int y0 = Mth.floor(region.minY) - 1, y1 = Math.min(Mth.floor(region.maxY) + 1, top);
            // wholly above the terrain: no blocks (and betweenClosed with y1 < y0 would count round the int range)
            for (BlockPos pos : y1 < y0 ? List.<BlockPos>of() : BlockPos.betweenClosed(x0, y0, z0, x1, y1, z1)) {
                if (!level.hasChunk(pos.getX() >> 4, pos.getZ() >> 4) || !seen.add(pos.asLong())) { continue; }
                BlockState state = level.getBlockState(pos);
                if (state.isAir()) { continue; }
                VoxelShape shape = state.getCollisionShape(level, pos, context);
                if (shape.isEmpty()) { continue; }
                ContactMaterial material = BlockMaterials.of(state);
                for (AABB box : shape.move(pos.getX(), pos.getY(), pos.getZ()).toAabbs()) {
                    if (box.intersects(region)) { boxes.add(new WorldBox(new Vec3d(box.minX, box.minY, box.minZ), new Vec3d(box.maxX, box.maxY, box.maxZ), material)); }
                }
            }
            for (VoxelShape shape : level.getEntityCollisions(self, region)) { for (AABB box : shape.toAabbs()) { boxes.add(box(box)); } }
        }
        AABB all = corridor.getFirst();
        for (AABB r : corridor) { all = all.minmax(r); }
        WorldBorder border = level.getWorldBorder();
        double bx0 = all.minX - 1, by0 = all.minY - 1, bz0 = all.minZ - 1, bx1 = all.maxX + 1, by1 = all.maxY + 1, bz1 = all.maxZ + 1;
        if (bx0 < border.getMinX()) { boxes.add(new WorldBox(new Vec3d(bx0, by0, bz0), new Vec3d(border.getMinX(), by1, bz1))); }
        if (bx1 > border.getMaxX()) { boxes.add(new WorldBox(new Vec3d(border.getMaxX(), by0, bz0), new Vec3d(bx1, by1, bz1))); }
        if (bz0 < border.getMinZ()) { boxes.add(new WorldBox(new Vec3d(bx0, by0, bz0), new Vec3d(bx1, by1, border.getMinZ()))); }
        if (bz1 > border.getMaxZ()) { boxes.add(new WorldBox(new Vec3d(bx0, by0, border.getMaxZ()), new Vec3d(bx1, by1, bz1))); }
        return boxes;
    }

    /** Whether inner lies wholly inside one of the boxes. */
    public static boolean contains(List<AABB> outer, AABB inner) {
        for (AABB o : outer) { if (contains(o, inner)) { return true; } }
        return false;
    }

    public static boolean contains(AABB outer, AABB inner) {
        return inner.minX >= outer.minX && inner.minY >= outer.minY && inner.minZ >= outer.minZ
                && inner.maxX <= outer.maxX && inner.maxY <= outer.maxY && inner.maxZ <= outer.maxZ;
    }

    private static WorldBox box(AABB b) { return new WorldBox(new Vec3d(b.minX, b.minY, b.minZ), new Vec3d(b.maxX, b.maxY, b.maxZ)); }
}
