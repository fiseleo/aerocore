package dev.mcmod.aerocore.neoforge.client;

import com.mojang.blaze3d.vertex.PoseStack;
import com.mojang.blaze3d.vertex.VertexConsumer;
import dev.mcmod.aerocore.api.*;
import dev.mcmod.aerocore.neoforge.AeroCore;
import dev.mcmod.aerocore.neoforge.probe.FloatingPlatform;
import dev.mcmod.aerocore.neoforge.probe.ProbeEntities;
import net.minecraft.client.renderer.MultiBufferSource;
import net.minecraft.client.renderer.RenderType;
import net.minecraft.client.renderer.entity.EntityRenderer;
import net.minecraft.client.renderer.entity.EntityRendererProvider;
import net.minecraft.client.renderer.texture.OverlayTexture;
import net.minecraft.resources.ResourceLocation;
import net.neoforged.api.distmarker.Dist;
import net.neoforged.bus.api.SubscribeEvent;
import net.neoforged.fml.common.EventBusSubscriber;
import net.neoforged.neoforge.client.event.EntityRenderersEvent;
import org.joml.Quaternionf;
import org.joml.Vector3f;

/**
 * Deck, four distinct floats with fender bands and deck collars, a podded propeller on a strut, ballast and
 * direction marks; all generated geometry (0.46: the deck, floats and propeller from the mesh tools, built once).
 */
@EventBusSubscriber(modid=AeroCore.MOD_ID,bus=EventBusSubscriber.Bus.MOD,value=Dist.CLIENT)
public final class PlatformRenderer extends EntityRenderer<FloatingPlatform> {
    private static final ResourceLocation TEXTURE=ResourceLocation.withDefaultNamespace("textures/block/white_concrete.png");
    private static final int[] COLORS={0xffda6262,0xffffad4d,0xff518ee0,0xff48c7ca};
    private static PartMesh frame,rotor;
    public PlatformRenderer(EntityRendererProvider.Context context) {super(context);shadowRadius=1.3f;}
    @SubscribeEvent public static void register(EntityRenderersEvent.RegisterRenderers event) {
        event.registerEntityRenderer(ProbeEntities.FLOATING_PLATFORM.get(),PlatformRenderer::new);
    }
    @Override public void render(FloatingPlatform platform,float yaw,float partialTick,PoseStack stack,MultiBufferSource buffers,int light) {
        stack.pushPose();
        Orientation q=platform.visualOrientation(partialTick);
        stack.mulPose(new Quaternionf((float)q.x(),(float)q.y(),(float)q.z(),(float)q.w()));
        Vec3d ballast=platform.ballastLocal(),com=TestPlatform.properties(ballast).centerOfMassLocal();
        stack.translate(-com.x(),-com.y(),-com.z());
        VertexConsumer out=buffers.getBuffer(RenderType.entitySolid(TEXTURE));
        build();
        frame.emit(out,stack,light);
        // Red +X and blue +Z strips make model-local ballast coordinates visible.
        box(out,stack,0,0.251,-0.035,1.05,0.267,0.035,0xffec6666,light);
        box(out,stack,-0.035,0.251,0,0.035,0.267,1.05,0xff72b4ff,light);
        Vec3d start=new Vec3d(0,0.15,0),direction=ballast.subtract(start);
        if(direction.length()>1e-6) {
            stack.pushPose();stack.translate(start.x(),start.y(),start.z());
            Vec3d unit=direction.normalized();
            stack.mulPose(new Quaternionf().rotationTo(new Vector3f(0,1,0),new Vector3f((float)unit.x(),(float)unit.y(),(float)unit.z())));
            box(out,stack,-0.025,0,-0.025,0.025,direction.length(),0.025,0xffdddddd,light);stack.popPose();
        }
        box(out,stack,ballast.x()-0.2,ballast.y()-0.2,ballast.z()-0.2,ballast.x()+0.2,ballast.y()+0.2,ballast.z()+0.2,0xffffdb55,light);
        propeller(out,stack,platform,partialTick,light);
        // COM marker is decorative and contributes no extra displacement or mass.
        box(out,stack,com.x()-0.045,com.y()-0.045,com.z()-0.045,com.x()+0.045,com.y()+0.045,com.z()+0.045,0xffff38d1,light);
        stack.popPose();super.render(platform,yaw,partialTick,stack,buffers,light);
    }
    /** The rotor turning about local +X at the synced rev/s. */
    private static void propeller(VertexConsumer out,PoseStack stack,FloatingPlatform platform,float partialTick,int light) {
        double turns=(platform.tickCount+partialTick)*0.05*platform.propellerRps();
        DemoFittings.emitTurning(rotor,out,stack,TestPlatform.PROPELLER.positionLocal(),(float)(2*Math.PI*(turns-Math.floor(turns))),light);
    }
    /** Built once: the deck with its edge band, the floats, their collars where they pass through the deck, the propeller's strut, arm and pod. */
    private static synchronized void build() {
        if(frame!=null) {return;}
        PartMesh m=new PartMesh();
        m.chamferedBox(new Vec3d(-1.2,0.05,-1.2),new Vec3d(1.2,0.25,1.2),0.025,0xff647582);
        // a raised toe rail round the deck edge
        for(int side=-1;side<=1;side+=2) {
            m.chamferedBox(new Vec3d(-1.2,0.25,side*1.2-0.025),new Vec3d(1.2,0.29,side*1.2+0.025),0.008,0xff4e5b66);
            m.chamferedBox(new Vec3d(side*1.2-0.025,0.25,-1.175),new Vec3d(side*1.2+0.025,0.29,1.175),0.008,0xff4e5b66);
        }
        for(int i=0;i<TestPlatform.FLOATS.size();i++) {
            BuoyantSphere f=TestPlatform.FLOATS.get(i);
            Vec3d c=f.offset();
            double r=f.radiusM();
            int n=16;
            double[] along=new double[n+1],radius=new double[n+1];
            for(int j=0;j<=n;j++) {double a=Math.PI*j/n;along[j]=0.5*(1-Math.cos(a));radius[j]=r*Math.sin(a);}
            m.lathe(c.add(new Vec3d(0,-r,0)),c.add(new Vec3d(0,r,0)),along,radius,null,28,COLORS[i],false);
            // a white fender band round the waist, a collar where the float passes up through the deck
            m.lathe(c.add(new Vec3d(0,-0.07,0)),c.add(new Vec3d(0,0.07,0)),new double[]{0,0,1,1},new double[]{0,r+0.01,r+0.01,0},null,28,0xffeeeeee,true);
            double y=0.25-c.y(),at=Math.sqrt(Math.max(0,r*r-y*y));
            m.torus(c.add(new Vec3d(0,y,0)),Vec3d.Y,at+0.012,0.018,28,8,0xff4e5b66);
        }
        Propeller p=TestPlatform.PROPELLER;
        Vec3d hub=p.positionLocal();
        m.chamferedBox(new Vec3d(hub.x()-0.035,hub.y()+0.02,-0.011),new Vec3d(hub.x()+0.035,0.09,0.011),0.004,0xff8a8f96);
        m.chamferedBox(new Vec3d(hub.x()-0.04,0.05,-0.028),new Vec3d(-1.15,0.1,0.028),0.006,0xff8a8f96);
        // the pod with the motor, ahead of the rotor
        m.lathe(hub.add(new Vec3d(0.03,0,0)),hub.add(new Vec3d(0.2,0,0)),new double[]{0,0,0.1,0.75,0.9,1},
                new double[]{0,0.034,0.038,0.038,0.03,0},null,20,0xff8a8f96,false);
        rotor=DemoFittings.rotor(p.diameterM(),3,1.0,0.65,0xffc8913a);
        frame=m;
    }
    private static void box(VertexConsumer out,PoseStack s,double x0,double y0,double z0,double x1,double y1,double z1,int color,int light) {
        double[][] v={{x0,y0,z0},{x1,y0,z0},{x1,y1,z0},{x0,y1,z0},{x0,y0,z1},{x1,y0,z1},{x1,y1,z1},{x0,y1,z1}};
        int[][] faces={{0,3,2,1},{4,5,6,7},{0,4,7,3},{1,2,6,5},{0,1,5,4},{3,7,6,2}};
        float[][] normals={{0,0,-1},{0,0,1},{-1,0,0},{1,0,0},{0,-1,0},{0,1,0}};
        for(int face=0;face<6;face++) for(int i=0;i<4;i++) {
            double[] p=v[faces[face][i]];float[] n=normals[face];
            vertex(out,s,p[0],p[1],p[2],i==1||i==2?1:0,i>=2?1:0,n[0],n[1],n[2],color,light);
        }
    }
    private static void vertex(VertexConsumer out,PoseStack stack,double x,double y,double z,float u,float v,float nx,float ny,float nz,int color,int light) {
        out.addVertex(stack.last(),(float)x,(float)y,(float)z).setColor(color).setUv(u,v)
                .setOverlay(OverlayTexture.NO_OVERLAY).setLight(light).setNormal(stack.last(),nx,ny,nz);
    }
    @Override public ResourceLocation getTextureLocation(FloatingPlatform platform) {return TEXTURE;}
}
