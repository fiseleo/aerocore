package dev.mcmod.aerocore.api.mesh;

import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.Vec3d;
import org.junit.jupiter.api.Test;

import java.util.List;

import static org.junit.jupiter.api.Assertions.*;

/**
 * 0.46 Clearance: pipes crossing each other or running through a box are found (with the line of code that drew
 * them); pipes side by side, joined end to end, a coupler over a pipe, a branch off it and a clamp block round it are
 * not; nothing is recorded outside {@link Clearance#record} or for interior quads; shapes move with {@code add}.
 */
class ClearanceTest {
    private static final int GREY = 0xff808080;

    private static List<Clearance.Clash> clashes(java.util.function.Consumer<Mesh> draw) {
        Mesh m = Clearance.record(() -> { Mesh x = new Mesh(); draw.accept(x); return x; });
        return Clearance.check(m.shapes());
    }

    private static List<Vec3d> line(Vec3d a, Vec3d b) { return List.of(a, b); }

    @Test
    void crossingPipesAreFound() {
        var c = clashes(m -> {
            m.tube(line(new Vec3d(-1, 0, 0), new Vec3d(1, 0, 0)), 0.05, 12, GREY);
            m.tube(line(new Vec3d(0, -1, 0.03), new Vec3d(0, 1, 0.03)), 0.05, 12, GREY);
        });
        assertEquals(1, c.size());
        assertEquals(0.07, c.get(0).depth(), 1e-9);
        assertTrue(c.get(0).a().where().startsWith("ClearanceTest."), c.get(0).a().where());
    }

    @Test
    void pipesApartJoinedOrSleevedAreNot() {
        assertTrue(clashes(m -> {
            // side by side, just touching
            m.tube(line(new Vec3d(-1, 0, 0), new Vec3d(1, 0, 0)), 0.05, 12, GREY);
            m.tube(line(new Vec3d(-1, 0.1, 0), new Vec3d(1, 0.1, 0)), 0.05, 12, GREY);
        }).isEmpty());
        assertTrue(clashes(m -> {
            // end to end at a bend, and a coupler over the joint
            m.tube(line(new Vec3d(-1, 0, 0), new Vec3d(0, 0, 0)), 0.05, 12, GREY);
            m.tube(line(new Vec3d(0, 0, 0), new Vec3d(0, 1, 0)), 0.05, 12, GREY);
            m.tube(line(new Vec3d(-0.3, 0, 0), new Vec3d(-0.1, 0, 0)), 0.06, 12, GREY);
        }).isEmpty());
        assertTrue(clashes(m -> {
            // a branch teed off the side
            m.tube(line(new Vec3d(-1, 0, 0), new Vec3d(1, 0, 0)), 0.05, 12, GREY);
            m.tube(line(new Vec3d(0, 0.02, 0), new Vec3d(0, 0.6, 0)), 0.03, 12, GREY);
        }).isEmpty());
    }

    @Test
    void aPipeThroughABoxIsFoundButNotOneEndingOnItOrAClampRoundIt() {
        var through = clashes(m -> {
            m.box(new Vec3d(-0.2, -0.2, -0.2), new Vec3d(0.2, 0.2, 0.2), GREY);
            m.tube(line(new Vec3d(-1, 0.1, 0), new Vec3d(1, 0.1, 0)), 0.03, 12, GREY);
        });
        assertEquals(1, through.size());
        assertEquals(Clearance.Kind.BOX, through.get(0).b().kind());
        assertTrue(clashes(m -> {
            m.box(new Vec3d(-0.2, -0.2, -0.2), new Vec3d(0.2, 0.2, 0.2), GREY);
            m.tube(line(new Vec3d(0.2, 0, 0), new Vec3d(1, 0, 0)), 0.03, 12, GREY);       // ends on its face
            m.tube(line(new Vec3d(-1, 0.25, 0), new Vec3d(1, 0.25, 0)), 0.04, 12, GREY);  // lies on its top
            m.box(new Vec3d(0.5, -0.03, -0.03), new Vec3d(0.53, 0.03, 0.03), GREY);       // a clamp block round the first
        }).isEmpty());
    }

    @Test
    void recordingIsOffByDefaultSkipsInteriorAndMovesWithAdd() {
        Mesh plain = new Mesh().tube(line(Vec3d.ZERO, Vec3d.X), 0.05, 12, GREY);
        assertTrue(plain.shapes().isEmpty());
        Mesh m = Clearance.record(() -> {
            Mesh inner = new Mesh().tube(line(Vec3d.ZERO, Vec3d.X), 0.05, 12, GREY);
            inner.interior(true).box(Vec3d.ZERO, Vec3d.X, GREY);
            return new Mesh().add(inner, Orientation.rotationVector(new Vec3d(0, 0, Math.PI / 2)), new Vec3d(0, 0, 2));
        });
        assertEquals(1, m.shapes().size());
        Clearance.Tube t = (Clearance.Tube) m.shapes().get(0);
        assertEquals(0, t.path().get(1).x(), 1e-9);
        assertEquals(1, t.path().get(1).y(), 1e-9);
        assertEquals(2, t.path().get(1).z(), 1e-9);
    }
}
