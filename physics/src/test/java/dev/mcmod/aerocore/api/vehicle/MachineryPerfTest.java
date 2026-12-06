package dev.mcmod.aerocore.api.vehicle;

import dev.mcmod.aerocore.api.Atmosphere;
import dev.mcmod.aerocore.api.CollisionSphere;
import dev.mcmod.aerocore.api.ContactMaterial;
import dev.mcmod.aerocore.api.ContactSolver;
import dev.mcmod.aerocore.api.FluidState;
import dev.mcmod.aerocore.api.GroundContact;
import dev.mcmod.aerocore.api.InertiaTensor;
import dev.mcmod.aerocore.api.Orientation;
import dev.mcmod.aerocore.api.RigidBodyProperties;
import dev.mcmod.aerocore.api.RigidBodyState;
import dev.mcmod.aerocore.api.Vec3d;
import dev.mcmod.aerocore.api.WorldBox;
import dev.mcmod.aerocore.api.earthmoving.Material;
import dev.mcmod.aerocore.api.ground.Ground;
import dev.mcmod.aerocore.api.ground.Terrain;
import dev.mcmod.aerocore.api.vehicle.part.LinkPart;
import dev.mcmod.aerocore.api.vehicle.part.TrackPart;
import org.junit.jupiter.api.Test;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.concurrent.atomic.AtomicInteger;

import static org.junit.jupiter.api.Assertions.*;

/**
 * 0.44 (M1): parity and sanity tests for the machinery performance optimisations in ContactSolver.BoxIndex,
 * ToolCutter (stationary early-exit and open-addressing face sweep), VehiclePose.matches and JointDrive.subtree cache.
 */
class MachineryPerfTest {
    private static final double DT = 0.005;
    private static final FluidState AIR = Atmosphere.atAltitude(0, Vec3d.ZERO).fluid(), WATER = FluidState.FRESH_WATER_20C;

    @Test void boxIndexMatchesBruteForceAcrossTwentySimultaneousBodies() {
        RigidBodyProperties props = new RigidBodyProperties(1000, Vec3d.ZERO, InertiaTensor.box(1000, new Vec3d(2, 2, 2)));
        List<CollisionSphere> shape = List.of(
                new CollisionSphere(new Vec3d(-0.8, -0.5, -0.8), 0.5),
                new CollisionSphere(new Vec3d(0.8, -0.5, 0.8), 0.5));
        List<List<WorldBox>> worlds = new ArrayList<>();
        List<RigidBodyState> states = new ArrayList<>();
        // 20 distinct obstacle lists of 36 boxes each (> SMALL = 24, > old RECENT = 8)
        for (int b = 0; b < 20; b++) {
            double ox = b * 12.0;
            List<WorldBox> boxes = new ArrayList<>();
            for (int x = -3; x < 3; x++) {
                for (int z = -3; z < 3; z++) {
                    boxes.add(new WorldBox(new Vec3d(ox + x, -1, z), new Vec3d(ox + x + 1, 0, z + 1)));
                }
            }
            worlds.add(List.copyOf(boxes));
            states.add(new RigidBodyState(new Vec3d(ox + 0.1, 0.99, -0.1), new Vec3d(0, -0.5, 0), Orientation.IDENTITY, Vec3d.ZERO));
        }
        // alternate across all 20 bodies for 10 substeps (the old RECENT = 8 thrashed on every single call)
        List<List<ContactSolver.Contact>> expected = new ArrayList<>();
        for (int b = 0; b < 20; b++) {
            expected.add(ContactSolver.generate(states.get(b), props, shape, worlds.get(b), DT));
            assertFalse(expected.get(b).isEmpty(), "body " + b + " touches its pad");
        }
        for (int sub = 0; sub < 10; sub++) {
            for (int b = 0; b < 20; b++) {
                List<ContactSolver.Contact> actual = ContactSolver.generate(states.get(b), props, shape, worlds.get(b), DT);
                assertEquals(expected.get(b), actual, "substep " + sub + " body " + b);
            }
        }
    }

    @Test void stationaryEdgeToolSkipsTerrainLookups() {
        Part.Tool edge = new Part.Tool("edge", new Vec3d(0, 0, -1.5), new Vec3d(0, 0, 1.5), Vec3d.X, 1.2, Math.toRadians(55), Part.Tool.Kind.EDGE, "");
        Part.Joint fixed = Part.Joint.revolute(Vec3d.ZERO, Vec3d.Z, -0.1, 0.1, 0);
        PartDesign blade = new TestParts.Fixture("blade", "blade", d -> new LinkPart(d, MassProperties.point(10, Vec3d.ZERO), List.of(), Map.of(), fixed, null,
                List.of(), List.of(), List.of(), List.of(), List.of(edge), null));
        PartDesign body = TestParts.solid("body", new Vec3d(4, 1, 3), 20000, new Vec3d(-2, 1, 0), Map.of("blade", Mount.at(new Vec3d(0, -0.3, 0))), null, 0, List.of());
        Vehicle v = new VehicleBlueprint("sled", List.of(new VehicleBlueprint.Entry("body", body, Mount.at(Vec3d.ZERO)),
                new VehicleBlueprint.Entry("blade", blade, Mount.on("body", "blade"))), List.of()).compile();
        AtomicInteger queries = new AtomicInteger();
        Terrain counting = (x, y, z) -> { queries.incrementAndGet(); return y < 0 ? Terrain.Cell.of("dirt", Material.LOAM) : null; };
        VehicleState st = v.newState(new Vec3d(0.5, 0, 0.5), Orientation.IDENTITY, DT);
        VehicleDynamics.step(v, st, VehicleEnvironment.calm(-1e4, WATER, AIR).withTerrain(counting), Map.of(), Vec3d.ZERO, List.of(), null, 0, DT);
        assertEquals(0, queries.get(), "stationary edge must not query terrain");
        // moving backwards also skips
        st.setBody(new RigidBodyState(st.body().position(), new Vec3d(-1, 0, 0), Orientation.IDENTITY, Vec3d.ZERO));
        VehicleDynamics.step(v, st, VehicleEnvironment.calm(-1e4, WATER, AIR).withTerrain(counting), Map.of(), Vec3d.ZERO, List.of(), null, DT, DT);
        assertEquals(0, queries.get(), "retreating edge must not query terrain");
        // moving forward does query and cut
        st.setBody(new RigidBodyState(st.body().position(), new Vec3d(1, 0, 0), Orientation.IDENTITY, Vec3d.ZERO));
        VehicleDynamics.step(v, st, VehicleEnvironment.calm(-1e4, WATER, AIR).withTerrain(counting), Map.of(), Vec3d.ZERO, List.of(), null, 2 * DT, DT);
        assertTrue(queries.get() > 0 && !st.takeCuts().isEmpty(), "advancing edge queries and cuts");
    }

    @Test void subtreeCacheMatchesDirectCombineWithAndWithoutCargoAndMatchesPose() {
        Part.Joint hinge = Part.Joint.revolute(Vec3d.ZERO, Vec3d.Z, -1, 1, 0.2);
        PartDesign base = TestParts.solid("base", new Vec3d(3, 1, 2), 4000, Vec3d.ZERO, Map.of("pin", Mount.at(new Vec3d(1.5, 0.5, 0))), null, 0, List.of());
        PartDesign arm = new TestParts.Fixture("arm", "arm", d -> new LinkPart(d, new MassProperties(600, new Vec3d(1.5, 0, 0), 20, 450, 450, 0, 0, 0),
                List.of(), Map.of("tip", Mount.at(new Vec3d(3, 0, 0))), hinge, null,
                List.of(new Part.Hold("bucket", 2, new Vec3d(3, -0.2, 0))), List.of(), List.of(), List.of()));
        PartDesign tip = TestParts.solid("tip", new Vec3d(0.6, 0.6, 0.6), 250, new Vec3d(0.3, 0, 0), Map.of(), null, 0, List.of());
        Vehicle v = new VehicleBlueprint("loader", List.of(
                new VehicleBlueprint.Entry("base", base, Mount.ORIGIN),
                new VehicleBlueprint.Entry("arm", arm, Mount.on("base", "pin")),
                new VehicleBlueprint.Entry("tip", tip, Mount.on("arm", "tip"))), List.of()).compile();
        VehicleState st = v.newState(Vec3d.ZERO, Orientation.IDENTITY, DT);
        VehiclePose pose = st.pose();
        assertTrue(pose.matches(new double[]{0.2}));
        assertFalse(pose.matches(new double[]{0.25}));

        // empty hold: returns cached static subtree instance on repeated calls
        MassProperties s1 = JointDrive.subtree(v, pose, st, 0);
        MassProperties s2 = JointDrive.subtree(v, pose, st, 0);
        assertSame(s1, s2, "static subtree should be cached on VehiclePose");

        // with cargo: matches direct combine within floating-point rounding
        st.setHold(0, 1200);
        MassProperties loaded = JointDrive.subtree(v, pose, st, 0);
        List<MassProperties> raw = new ArrayList<>();
        for (Vehicle.Installed i : v.installed()) { if (v.moves(0, i.index())) { raw.add(pose.partMass(i.index())); } }
        raw.add(MassProperties.point(1200, pose.holdCentre(0)));
        MassProperties expected = MassProperties.combine(raw);
        assertEquals(expected.massKg(), loaded.massKg(), 1e-12);
        assertEquals(0, expected.centre().subtract(loaded.centre()).length(), 1e-12);
        assertEquals(JointDrive.inertia(v, pose, expected, 0), JointDrive.inertia(v, pose, loaded, 0), 1e-9);
    }

    @Test void sixteenTrackedJointedMachinesStepCleanly() {
        TrackPart.Spec spec = new TrackPart.Spec(2.38, 3.65, 0.6, 7, 0.1, 0.026, 0.3, 0.34, 0.04, TrackPart.Shoe.STEEL,
                4e6, 2e5, 0.6, 0.05, 25, 35000, 35000);
        PartDesign tracks = new TestParts.Fixture("tracks", "tracks", d -> new TrackPart(d, spec,
                new MassProperties(6000, Vec3d.ZERO, 3000, 8000, 8000, 0, 0, 0), List.of()));
        PartDesign house = TestParts.solid("house", new Vec3d(3, 1.5, 2.5), 12000, new Vec3d(-0.4, 0.8, 0),
                Map.of("boom", Mount.at(new Vec3d(0.6, 0.8, 0))), Part.Joint.revolute(Vec3d.ZERO, Vec3d.Y, -Math.PI, Math.PI, 0), 1e5, List.of());
        PartDesign boom = TestParts.solid("boom", new Vec3d(5.7, 0.6, 0.5), 2000, new Vec3d(2.8, 0, 0),
                Map.of(), Part.Joint.revolute(Vec3d.ZERO, Vec3d.Z, -0.7, 0.9, 0.2), 5e5, List.of());
        Vehicle v = new VehicleBlueprint("crawler", List.of(
                new VehicleBlueprint.Entry("tracks", tracks, Mount.ORIGIN),
                new VehicleBlueprint.Entry("house", house, Mount.at(new Vec3d(0, 0.7, 0))),
                new VehicleBlueprint.Entry("boom", boom, Mount.on("house", "boom"))), List.of()).compile();
        VehicleEnvironment env = VehicleEnvironment.land(Ground.flat(0, GroundContact.Surface.SOIL), AIR);
        VehicleState[] states = new VehicleState[16];
        for (int i = 0; i < states.length; i++) { states[i] = v.newState(new Vec3d(i * 10, 0.12, 0), Orientation.IDENTITY, DT); }
        long t0 = System.nanoTime();
        for (int step = 0; step < 200; step++) {
            for (VehicleState st : states) {
                VehicleDynamics.step(v, st, env, Map.of("park", 1.0), Vec3d.Y.scale(-Atmosphere.GRAVITY_MPS2), List.of(), null, step * DT, DT);
            }
        }
        double ms = (System.nanoTime() - t0) / 1e6;
        System.out.printf("MachineryPerfTest: 16 tracked/jointed machines x 200 substeps (20 ticks) in %.1f ms (%.2f ms/tick)%n", ms, ms / 20.0);
        for (VehicleState st : states) { assertTrue(Double.isFinite(st.body().position().y())); }
    }
}
