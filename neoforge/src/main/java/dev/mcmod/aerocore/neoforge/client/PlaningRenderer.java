package dev.mcmod.aerocore.neoforge.client;

import com.mojang.blaze3d.vertex.PoseStack;
import com.mojang.blaze3d.vertex.VertexConsumer;
import com.mojang.math.Axis;
import dev.mcmod.aerocore.api.*;
import dev.mcmod.aerocore.neoforge.AeroCore;
import dev.mcmod.aerocore.neoforge.probe.PlaningBoat;
import dev.mcmod.aerocore.neoforge.probe.ProbeEntities;
import net.minecraft.client.renderer.MultiBufferSource;
import net.minecraft.client.renderer.RenderType;
import net.minecraft.client.renderer.entity.EntityRenderer;
import net.minecraft.client.renderer.entity.EntityRendererProvider;
import net.minecraft.resources.ResourceLocation;
import net.neoforged.api.distmarker.Dist;
import net.neoforged.bus.api.SubscribeEvent;
import net.neoforged.fml.common.EventBusSubscriber;
import net.neoforged.neoforge.client.event.EntityRenderersEvent;
import org.joml.Quaternionf;

/**
 * The planing demonstrator lofted from its sections (sheer corners and chines kept, rubbing strakes, cleats), with
 * its four-bladed propeller on an inclined shaft held by a strut under the transom and its rudder hung from a bracket
 * on the transom; all generated geometry (0.46: DemoFittings).
 */
@EventBusSubscriber(modid = AeroCore.MOD_ID, bus = EventBusSubscriber.Bus.MOD, value = Dist.CLIENT)
public final class PlaningRenderer extends EntityRenderer<PlaningBoat> {
    private static final int BOTTOM = 0xff9b3b30, TOPSIDE = 0xffe9e9e2, DECK = 0xffb5895a, BLADE = DemoFittings.BRONZE;
    private static PartMesh hull, rotor, rudder;

    public PlaningRenderer(EntityRendererProvider.Context context) { super(context); shadowRadius = 2f; }
    @SubscribeEvent public static void register(EntityRenderersEvent.RegisterRenderers event) {
        event.registerEntityRenderer(ProbeEntities.PLANING_BOAT.get(), PlaningRenderer::new);
    }

    @Override public void render(PlaningBoat boat, float yaw, float partialTick, PoseStack stack, MultiBufferSource buffers, int light) {
        build();
        stack.pushPose();
        Orientation q = boat.visualOrientation(partialTick);
        stack.mulPose(new Quaternionf((float) q.x(), (float) q.y(), (float) q.z(), (float) q.w()));
        Vec3d com = TestPlaningBoat.CENTER_OF_MASS;
        stack.translate(-com.x(), -com.y(), -com.z());
        VertexConsumer out = buffers.getBuffer(RenderType.entitySolid(PartMesh.TEXTURE));
        hull.emit(out, stack, light);
        double turns = (boat.tickCount + partialTick) * 0.05 * boat.propellerRps();
        DemoFittings.emitTurning(rotor, out, stack, TestPlaningBoat.PROPELLER.positionLocal(), (float) (2 * Math.PI * (turns - Math.floor(turns))), light);
        Rudder r = TestPlaningBoat.RUDDER;
        stack.pushPose();
        stack.translate(r.positionLocal().x(), r.positionLocal().y(), r.positionLocal().z());
        // Positive angles move the trailing edge (aft, -x) to starboard (+z).
        stack.mulPose(Axis.YP.rotation((float) boat.rudderRadians()));
        rudder.emit(out, stack, light);
        stack.popPose();
        stack.popPose();
        super.render(boat, yaw, partialTick, stack, buffers, light);
    }

    /** Built once: the hull with its fixed fittings, the rotor, the rudder. */
    private static synchronized void build() {
        if (hull != null) { return; }
        double depth = TestPlaningBoat.DEPTH;
        // bottom colour up to the prismatic chine line
        double chine = TestPlaningBoat.BEAM / 2 * Math.tan(TestPlaningBoat.DEADRISE) + 1e-3;
        PartMesh m = DemoFittings.hull(TestPlaningBoat.HULL.hull(), depth, chine, DECK, TOPSIDE, BOTTOM);
        Vec3d hub = TestPlaningBoat.PROPELLER.positionLocal();
        // the shaft rises at about 15 degrees into the bottom at the keel; a strut under the transom with its bearing
        Vec3d from = hub.add(new Vec3d(0.03, 0, 0)), into = new Vec3d(0.65, 0.03, 0);
        m.cylinder(from, into, 0.014, 0.014, 14, DemoFittings.METAL);
        double sx = 0.12, sy = from.y() + (into.y() - from.y()) * (sx - from.x()) / (into.x() - from.x());
        Vec3d slope = into.subtract(from).normalized();
        Vec3d bearing = new Vec3d(sx, sy, 0);
        m.lathe(bearing.subtract(slope.scale(0.035)), bearing.add(slope.scale(0.035)), new double[]{0, 0, 0.2, 0.8, 1, 1},
                new double[]{0, 0.02, 0.026, 0.026, 0.02, 0}, null, 16, DemoFittings.BRONZE, true);
        m.chamferedBox(new Vec3d(sx - 0.03, sy + 0.02, -0.008), new Vec3d(sx + 0.03, 0.04, 0.008), 0.003, DemoFittings.BRONZE);
        // the rudder's bracket from the transom to a collar round its stock
        Vec3d stock = TestPlaningBoat.RUDDER.positionLocal();
        double y = 0.42;
        m.cylinder(new Vec3d(stock.x(), y - 0.01, 0), new Vec3d(stock.x(), y + 0.04, 0), 0.024, 0.024, 16, DemoFittings.DARK);
        m.chamferedBox(new Vec3d(stock.x() + 0.02, y, -0.011), new Vec3d(0.03, y + 0.03, 0.011), 0.004, DemoFittings.DARK);
        // cleats: one on the foredeck, a pair aft
        DemoFittings.cleat(m, new Vec3d(5.1, depth, 0), 0.045);
        for (int side = -1; side <= 1; side += 2) { DemoFittings.cleat(m, new Vec3d(0.3, depth, side * 0.45), 0.045); }
        Propeller p = TestPlaningBoat.PROPELLER;
        rotor = DemoFittings.rotor(p.diameterM(), 4, 1.4, 0.70, BLADE);
        Rudder r = TestPlaningBoat.RUDDER;
        rudder = DemoFittings.rudder(r.chordM(), r.spanM(), depth - r.positionLocal().y());
        hull = m;
    }

    @Override public ResourceLocation getTextureLocation(PlaningBoat boat) { return PartMesh.TEXTURE; }
}
