package dev.mcmod.aerocore.neoforge.vehicle;

import dev.mcmod.aerocore.api.GroundContact;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.ground.Ground;
import dev.mcmod.aerocore.neoforge.probe.GroundSurfaces;
import it.unimi.dsi.fastutil.longs.Long2ObjectOpenHashMap;
import net.minecraft.core.BlockPos;
import net.minecraft.world.level.Level;
import net.minecraft.world.level.block.state.BlockState;
import net.minecraft.world.phys.BlockHitResult;
import net.minecraft.world.phys.Vec3;
import net.minecraft.world.phys.shapes.CollisionContext;
import net.minecraft.world.phys.shapes.Shapes;
import net.minecraft.world.phys.shapes.VoxelShape;

/**
 * The world's blocks as ground for wheels (0.24): rays walk the block cells they cross (Amanatides and Woo) and clip
 * each block's collision shape, so slabs, stairs, snow layers, carpets and multi-box shapes count as they are; a cell
 * also tries the block below it (fences and walls stand 1.5 m tall). The surface is GroundSurfaces' (wet in rain).
 * 0.42: a block that implements SlopedGround (a road ramp) is met on its sloped top, with the slope's normal.
 * 0.44: scalar DDA and analytical slab intersection for full solid cubes (falling back to VoxelShape.clip when
 * starting inside or grazing), avoiding per-ray heap allocations across tracked vehicles' roller rays.
 * Blocks in chunks that are not loaded are no ground (never loads a chunk). Shapes and surfaces are kept until clear(),
 * which the owner calls once a tick (blocks may change between ticks, not within one).
 */
public final class WorldGround implements Ground {
    /** slope: the block's sloped top (0.42, SlopedGround), or null: its shape is the ground. */
    private record Cell(VoxelShape shape, boolean fullCube, GroundContact.Surface surface, dev.mcmod.aerocore.api.ground.SlopedCell slope) {}
    private static final Cell EMPTY = new Cell(null, false, null, null);
    private static final Hit FALLBACK = new Hit(Vec3d.ZERO, Vec3d.Y, 0, GroundContact.Surface.SOIL);
    private static final Vec3d POS_X = Vec3d.X, NEG_X = Vec3d.X.scale(-1), POS_Y = Vec3d.Y, NEG_Y = Vec3d.Y.scale(-1), POS_Z = Vec3d.Z, NEG_Z = Vec3d.Z.scale(-1);

    private final Level level;
    private final Long2ObjectOpenHashMap<Cell> cells = new Long2ObjectOpenHashMap<>();
    private final BlockPos.MutableBlockPos cursor = new BlockPos.MutableBlockPos();

    public WorldGround(Level level) { this.level = level; }

    /** Forgets the blocks read so far (call once a tick). */
    public void clear() { cells.clear(); }

    @Override public Hit cast(Vec3d from, Vec3d direction, double maxM) {
        if (!(maxM > 0) || !Double.isFinite(maxM)) { return null; }
        double fx = from.x(), fy = from.y(), fz = from.z();
        double dx = direction.x(), dy = direction.y(), dz = direction.z();
        double dirLenSq = dx * dx + dy * dy + dz * dz;
        double dirLen = Math.abs(dirLenSq - 1) < 1e-12 ? 1.0 : Math.sqrt(dirLenSq);
        int cx = (int) Math.floor(fx), cy = (int) Math.floor(fy), cz = (int) Math.floor(fz);
        int sx, sy, sz;
        double nx, ny, nz, tx, ty, tz;
        if (dx > 0) { sx = 1; nx = (cx + 1 - fx) / dx; tx = 1 / dx; }
        else if (dx < 0) { sx = -1; nx = (fx - cx) / -dx; tx = 1 / -dx; }
        else { sx = 0; nx = Double.POSITIVE_INFINITY; tx = Double.POSITIVE_INFINITY; }
        if (dy > 0) { sy = 1; ny = (cy + 1 - fy) / dy; ty = 1 / dy; }
        else if (dy < 0) { sy = -1; ny = (fy - cy) / -dy; ty = 1 / -dy; }
        else { sy = 0; ny = Double.POSITIVE_INFINITY; ty = Double.POSITIVE_INFINITY; }
        if (dz > 0) { sz = 1; nz = (cz + 1 - fz) / dz; tz = 1 / dz; }
        else if (dz < 0) { sz = -1; nz = (fz - cz) / -dz; tz = 1 / -dz; }
        else { sz = 0; nz = Double.POSITIVE_INFINITY; tz = Double.POSITIVE_INFINITY; }
        Vec3 start = null, end = null;
        Hit best = null;
        // at most the cells a segment of length maxM can cross, plus slack
        int limit = 3 * ((int) Math.ceil(maxM) + 2);
        for (int visited = 0; visited < limit; visited++) {
            for (int below = 0; below <= 1; below++) {
                int by = cy - below;
                Cell c = cell(cx, by, cz);
                if (c.shape() == null) { continue; }
                Hit hit;
                if (c.fullCube() && c.slope() == null) {
                    hit = clipUnitCube(cx, by, cz, fx, fy, fz, dx, dy, dz, maxM, dirLen, c.surface());
                    if (hit == FALLBACK) {
                        if (start == null) { start = new Vec3(fx, fy, fz); end = new Vec3(fx + dx * maxM, fy + dy * maxM, fz + dz * maxM); }
                        hit = clipShape(c, cx, by, cz, start, end, from, direction, maxM);
                    }
                } else {
                    if (start == null) { start = new Vec3(fx, fy, fz); end = new Vec3(fx + dx * maxM, fy + dy * maxM, fz + dz * maxM); }
                    hit = clipShape(c, cx, by, cz, start, end, from, direction, maxM);
                }
                if (hit != null && (best == null || hit.distanceM() < best.distanceM())) { best = hit; }
            }
            double entry;
            if (nx <= ny && nx <= nz) {
                entry = nx;
                if (entry > maxM || (best != null && best.distanceM() <= entry)) { break; }
                cx += sx; nx += tx;
            } else if (ny <= nz) {
                entry = ny;
                if (entry > maxM || (best != null && best.distanceM() <= entry)) { break; }
                cy += sy; ny += ty;
            } else {
                entry = nz;
                if (entry > maxM || (best != null && best.distanceM() <= entry)) { break; }
                cz += sz; nz += tz;
            }
        }
        return best;
    }

    /** Analytical ray vs [x,x+1]x[y,y+1]x[z,z+1] slab; returns FALLBACK when starting inside or right on a face. */
    static Hit clipUnitCube(int x, int y, int z, double fx, double fy, double fz, double dx, double dy, double dz,
                            double maxM, double dirLen, GroundContact.Surface surface) {
        double tNear = Double.NEGATIVE_INFINITY, tFar = Double.POSITIVE_INFINITY;
        int hitAxis = -1, hitSign = 0;
        if (Math.abs(dx) < 1e-12) {
            if (fx < x || fx > x + 1) { return null; }
        } else {
            double inv = 1.0 / dx;
            double t0 = (x - fx) * inv, t1 = (x + 1 - fx) * inv;
            int s = -1;
            if (t0 > t1) { double tmp = t0; t0 = t1; t1 = tmp; s = 1; }
            if (t0 > tNear) { tNear = t0; hitAxis = 0; hitSign = s; }
            if (t1 < tFar) { tFar = t1; }
            if (tNear > tFar) { return null; }
        }
        if (Math.abs(dy) < 1e-12) {
            if (fy < y || fy > y + 1) { return null; }
        } else {
            double inv = 1.0 / dy;
            double t0 = (y - fy) * inv, t1 = (y + 1 - fy) * inv;
            int s = -1;
            if (t0 > t1) { double tmp = t0; t0 = t1; t1 = tmp; s = 1; }
            if (t0 > tNear) { tNear = t0; hitAxis = 1; hitSign = s; }
            if (t1 < tFar) { tFar = t1; }
            if (tNear > tFar) { return null; }
        }
        if (Math.abs(dz) < 1e-12) {
            if (fz < z || fz > z + 1) { return null; }
        } else {
            double inv = 1.0 / dz;
            double t0 = (z - fz) * inv, t1 = (z + 1 - fz) * inv;
            int s = -1;
            if (t0 > t1) { double tmp = t0; t0 = t1; t1 = tmp; s = 1; }
            if (t0 > tNear) { tNear = t0; hitAxis = 2; hitSign = s; }
            if (t1 < tFar) { tFar = t1; }
            if (tNear > tFar) { return null; }
        }
        if (tFar < 0 || tNear > maxM) { return null; }
        if (tNear <= 1e-6 || hitAxis < 0) { return FALLBACK; }
        Vec3d normal = switch (hitAxis) {
            case 0 -> hitSign > 0 ? POS_X : NEG_X;
            case 1 -> hitSign > 0 ? POS_Y : NEG_Y;
            default -> hitSign > 0 ? POS_Z : NEG_Z;
        };
        return new Hit(new Vec3d(fx + dx * tNear, fy + dy * tNear, fz + dz * tNear), normal, tNear * dirLen, surface);
    }

    private Hit clipShape(Cell c, int x, int y, int z, Vec3 start, Vec3 end, Vec3d from, Vec3d direction, double maxM) {
        // 0.42: a sloped block's top is its plane; its shape (steps) only gives the cell's sides
        if (c.slope() != null) {
            Hit top = c.slope().cast(from, direction, maxM, c.surface());
            if (top != null) { return top; }
        }
        cursor.set(x, y, z);
        BlockHitResult r = c.shape().clip(start, end, cursor);
        if (r == null) { return null; }
        Vec3d normal = new Vec3d(r.getDirection().getStepX(), r.getDirection().getStepY(), r.getDirection().getStepZ());
        if (c.slope() != null) {
            // in a step that stands a little proud of the plane: on the slope
            if (r.isInside()) { return new Hit(from, c.slope().normal(), 0, c.surface()); }
            // a tread or a riser inside the cell is not there for wheels; a face on the cell's boundary is a real side
            Vec3 p = r.getLocation();
            boolean side = switch (r.getDirection().getAxis()) {
                case X -> Math.abs(p.x - x) < 1e-6 || Math.abs(p.x - x - 1) < 1e-6;
                case Z -> Math.abs(p.z - z) < 1e-6 || Math.abs(p.z - z - 1) < 1e-6;
                case Y -> r.getDirection() == net.minecraft.core.Direction.DOWN;
            };
            if (!side) { return null; }
        }
        if (r.isInside()) { return new Hit(from, normal, 0, c.surface()); }
        Vec3 at = r.getLocation();
        Vec3d point = new Vec3d(at.x, at.y, at.z);
        return new Hit(point, normal, point.subtract(from).length(), c.surface());
    }

    private Cell cell(int x, int y, int z) {
        long key = BlockPos.asLong(x, y, z);
        Cell c = cells.get(key);
        if (c != null) { return c; }
        cursor.set(x, y, z);
        if (!level.hasChunkAt(cursor)) {
            c = EMPTY;
        } else {
            BlockState state = level.getBlockState(cursor);
            VoxelShape shape = state.isAir() ? null : state.getCollisionShape(level, cursor, CollisionContext.empty());
            double[] slope = state.getBlock() instanceof SlopedGround sloped ? sloped.groundSlope(state) : null;
            c = shape == null || shape.isEmpty() ? EMPTY : new Cell(shape, shape == Shapes.block(), GroundSurfaces.of(level, cursor.immutable()),
                    slope == null || slope.length != 3 ? null : new dev.mcmod.aerocore.api.ground.SlopedCell(x, y, z, slope[0], slope[1], slope[2]));
        }
        cells.put(key, c);
        return c;
    }
}
