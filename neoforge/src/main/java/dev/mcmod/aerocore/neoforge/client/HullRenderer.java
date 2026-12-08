package dev.mcmod.aerocore.neoforge.client;

import com.mojang.blaze3d.vertex.PoseStack;
import com.mojang.blaze3d.vertex.VertexConsumer;
import com.mojang.math.Axis;
import dev.mcmod.aerocore.api.*;
import dev.mcmod.aerocore.neoforge.AeroCore;
import dev.mcmod.aerocore.neoforge.probe.FloatingHull;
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
 * The test hull lofted from its sections (sheer corners kept, rubbing strakes, cleats), with its propeller on a shaft
 * out of the stern post and its rudder hung from a bracket; all generated geometry (0.46: DemoFittings).
 */
@EventBusSubscriber(modid = AeroCore.MOD_ID, bus = EventBusSubscriber.Bus.MOD, value = Dist.CLIENT)
public final class HullRenderer extends EntityRenderer<FloatingHull> {
    private static final int BOTTOM = 0xff9b3b30, TOPSIDE = 0xffe9e9e2, DECK = 0xffb5895a, BLADE = DemoFittings.BRONZE;
    private static PartMesh hull, rotor, rudder;

    public HullRenderer(EntityRendererProvider.Context context) { super(context); shadowRadius = 2f; }
    @SubscribeEvent public static void register(EntityRenderersEvent.RegisterRenderers event) {
        event.registerEntityRenderer(ProbeEntities.FLOATING_HULL.get(), HullRenderer::new);
    }

    @Override public void render(FloatingHull boat, float yaw, float partialTick, PoseStack stack, MultiBufferSource buffers, int light) {
        build();
        stack.pushPose();
        Orientation q = boat.visualOrientation(partialTick);
        stack.mulPose(new Quaternionf((float) q.x(), (float) q.y(), (float) q.z(), (float) q.w()));
        Vec3d com = TestHull.CENTER_OF_MASS;
        stack.translate(-com.x(), -com.y(), -com.z());
        VertexConsumer out = buffers.getBuffer(RenderType.entitySolid(PartMesh.TEXTURE));
        hull.emit(out, stack, light);
        double turns = (boat.tickCount + partialTick) * 0.05 * boat.propellerRps();
        DemoFittings.emitTurning(rotor, out, stack, TestHull.PROPELLER.positionLocal(), (float) (2 * Math.PI * (turns - Math.floor(turns))), light);
        Rudder r = TestHull.RUDDER;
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
        PartMesh m = DemoFittings.hull(TestHull.HULL, TestHull.DECK_Y, TestHull.model().design().waterlineY(), DECK, TOPSIDE, BOTTOM);
        Vec3d hub = TestHull.PROPELLER.positionLocal();
        // the shaft out of the stern post (the stern is 3 % of the beam wide, so the shaft fills it)
        m.cylinder(hub.add(new Vec3d(0.03, 0, 0)), new Vec3d(-2.75, hub.y() + 0.05, 0), 0.016, 0.016, 14, DemoFittings.METAL);
        // the rudder's bracket from the stern post to a collar round its stock
        Vec3d stock = TestHull.RUDDER.positionLocal();
        double y = 0.12;
        m.cylinder(new Vec3d(stock.x(), y - 0.01, 0), new Vec3d(stock.x(), y + 0.04, 0), 0.026, 0.026, 16, DemoFittings.DARK);
        m.chamferedBox(new Vec3d(stock.x() + 0.022, y, -0.011), new Vec3d(-2.97, y + 0.03, 0.011), 0.004, DemoFittings.DARK);
        // cleats: one at the bow, a pair amidships and aft
        DemoFittings.cleat(m, new Vec3d(2.4, TestHull.DECK_Y, 0), 0.05);
        for (int side = -1; side <= 1; side += 2) {
            DemoFittings.cleat(m, new Vec3d(0, TestHull.DECK_Y, side * 0.52), 0.05);
            DemoFittings.cleat(m, new Vec3d(-2.3, TestHull.DECK_Y, side * 0.2), 0.05);
        }
        Propeller p = TestHull.PROPELLER;
        rotor = DemoFittings.rotor(p.diameterM(), 3, 1.0, 0.65, BLADE);
        Rudder r = TestHull.RUDDER;
        rudder = DemoFittings.rudder(r.chordM(), r.spanM(), TestHull.DECK_Y - r.positionLocal().y());
        hull = m;
    }

    @Override public ResourceLocation getTextureLocation(FloatingHull boat) { return PartMesh.TEXTURE; }
}
