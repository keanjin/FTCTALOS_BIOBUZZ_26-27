import com.qualcomm.hardware.limelightvision.Limelight3A;
import org.firstinspires.ftc.teamcode.opmodes.Subcode;
import testsupport.Sim;

public class HiveFallbackBehaviorTest {
    static class Route extends Subcode {
        boolean result,returned;
        Route(){this(0,0,0,100,0);}
        Route(double x,double y,double h,double gx,double gy){super(x,y,h);setHiveFallback(7,gx,gy);}
        @Override protected void runPath(){result=TURN_Target(7);returned=true;Sim.routeDone();}
    }
    interface Body{void run()throws Exception;}
    static int count,failed;
    static Limelight3A camera;
    static void require(boolean v,String why){if(!v)throw new AssertionError(why);}
    static void check(String name,Body body){
        count++;Sim.reset(0,0,0);camera=new Limelight3A();camera.absentTag=true;
        try{var f=Subcode.class.getDeclaredField("CAMERA_PITCH_DEG");f.setAccessible(true);camera.mountPitchDeg=f.getDouble(null);Sim.devices.put("limelight",camera);body.run();System.out.println("PASS\t"+name);}catch(Throwable t){failed++;System.out.println("FAIL\t"+name+"\t"+t);}
    }
    static Route run(Route r)throws Exception{r.runOpMode();Sim.assertStopped();require(Math.hypot(Sim.x-Sim.initialX,Sim.y-Sim.initialY)<1e-7,"aim translated chassis");return r;}
    static boolean mode(String name){return Sim.frames.stream().anyMatch(f->String.valueOf(f.values().get("Target")).contains("mode="+name));}
    static void safetyTests(){
        check("bad-fallback-update-is-atomic",()->{
            Route r=new Route();boolean caught=false;try{r.setHiveFallback(7,-100,Double.NaN);}catch(IllegalArgumentException expected){caught=true;}
            require(caught,"bad coordinate accepted");run(r);require(Math.abs(Sim.wrap(Sim.heading-90))<1.6,"invalid tuple partially replaced previous point");
        });
        check("180-degree-tie-turns-right",()->{Route r=run(new Route(0,0,0,0,-100));require(!r.result&&Sim.heading>0&&Math.abs(Sim.wrap(Sim.heading-180))<1.6,"180 direction");});
        check("wrap350-to10-takes-short-right-turn",()->{
            Sim.reset(0,0,350);Sim.devices.put("limelight",camera);run(new Route(0,0,350,100*Math.sin(Math.toRadians(10)),100*Math.cos(Math.toRadians(10))));require(Sim.heading>350&&Sim.heading<390,"long wrap turn");
        });
        check("field-location-not-relative-origin",()->{Sim.reset(37,-29,90);Sim.devices.put("limelight",camera);run(new Route(37,-29,90,37,71));require(Math.abs(Sim.wrap(Sim.heading))<1.6,"wrong nonzero field position");});
        check("missing-camera-still-allows-localized-coarse-turn",()->{Sim.devices.remove("limelight");run(new Route());require(Math.abs(Sim.wrap(Sim.heading-90))<1.6,"no camera coarse failed");});
        check("visible-tag-has-priority-over-ground-point",()->{camera.absentTag=false;camera.bearing=-25;Route r=run(new Route());require(r.result&&Math.abs(Sim.wrap(Sim.heading+25))<1,"vision did not win");require(!mode("POSITION"),"unnecessary coarse movement");});
        check("tag-appearance-interrupts-coarse-turn",()->{
            camera.bearing=-25;Sim.onAdvance=()->{if(Sim.clock>=.4)camera.absentTag=false;};Route r=run(new Route());
            require(r.result&&mode("POSITION")&&mode("VISION"),"handoff not exercised");require(Math.abs(Sim.wrap(Sim.heading+25))<1&&Sim.maxHeadingDeparture<60,"finished coarse before using vision");
        });
        check("tag-loss-during-vision-returns-to-ground-point",()->{
            camera.absentTag=false;camera.bearing=60;camera.loseAfter=.12;Route r=run(new Route(0,0,0,-100,0));
            require(!r.result&&mode("POSITION")&&mode("VISION")&&Math.abs(Sim.wrap(Sim.heading+90))<1.6,"loss did not select localized coarse");
        });
        check("wrong-tag-does-not-steal-visual-aim",()->{camera.absentTag=false;camera.targetId=8;Route r=run(new Route());require(!r.result&&Math.abs(Sim.wrap(Sim.heading-90))<1.6,"wrong ID stole control");});
        check("seen-tag-invalid-3D-stops-without-coarse",()->{camera.absentTag=false;camera.missingPose=true;Route r=run(new Route());require(!r.result&&Sim.maxAbsPower==0,"invalid 3D moved");});
        check("already-coarse-facing-waits-briefly-not-visual-success",()->{
            Route r=run(new Route(0,0,0,0,100));require(!r.result&&Sim.maxAbsPower==0,"coarse pretended vision success");require(Sim.routeEndedAt-Sim.startAt>=.25-1e-8&&Sim.routeEndedAt-Sim.startAt<.32,"wrong acquisition wait");
        });
        check("tag-can-arrive-during-coarse-wait",()->{camera.bearing=15;Sim.onAdvance=()->{if(Sim.clock>=.35)camera.absentTag=false;};Route r=run(new Route(0,0,0,0,100));require(r.result&&mode("POSITION")&&mode("VISION"),"wait did not acquire tag");});
        check("coincident-ground-point-does-not-invent-bearing",()->{Route r=run(new Route(0,0,0,0,0));require(!r.result&&Sim.maxAbsPower==0,"undefined atan2 drove");});
        check("STOP-during-coarse-aborts",()->{Sim.stopAtMotion=.1;Route r=run(new Route());require(!r.returned,"STOP continued caller");});
        check("IMU-fault-during-coarse-aborts",()->{Sim.fault="imu-zero-timestamp";Sim.faultAt=.1;Route r=run(new Route());require(!r.returned&&Sim.maxAbsPower>0,"fault path not stopped");});
        check("coarse-timeout-bounds-motor-output",()->{Sim.onAdvance=()->Sim.heading=0;Route r=run(new Route());require(r.returned&&!r.result&&Sim.routeEndedAt-Sim.startAt<5.1,"unbounded coarse aim");});
    }
    public static void main(String[] args)throws Exception{
        Sim.reset(0,0,0);Limelight3A camera=new Limelight3A();camera.absentTag=true;Sim.devices.put("limelight",camera);
        Route r=new Route();r.runOpMode();Sim.assertStopped();
        if(Math.abs(Sim.wrap(Sim.heading-90))>1.6||Sim.maxAbsPower==0)throw new AssertionError("unseen configured tag must coarse-turn toward HIVE field position");
        if(r.result)throw new AssertionError("coarse completion is not visual alignment");
        if(Math.hypot(Sim.x,Sim.y)>1e-8)throw new AssertionError("coarse aim translated chassis");
        System.out.println("PASS\tno-tag-turn-to-hive-ground-point-only");safetyTests();System.out.println("CASES\t"+(count+1));if(failed>0)throw new AssertionError(failed+" failed");
    }
}
