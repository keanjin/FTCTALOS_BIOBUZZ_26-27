import java.util.*;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import org.firstinspires.ftc.teamcode.opmodes.Subcode;
import testsupport.Sim;

public final class VisionBehaviorTest {
    interface Check { void run() throws Exception; }
    static Limelight3A camera;
    static int count;
    static class Route extends Subcode {
        int id=7;
        boolean result, returned;
        Route() { super(0,0,0); }
        @Override protected void runPath() {
            result=TURN_Target(id);
            returned=true;
            Sim.routeDone();
        }
    }
    static void require(boolean ok,String message) { if (!ok) throw new AssertionError(message); }
    static void near(double a,double b,double e,String name) {
        require(Double.isFinite(a) && Math.abs(a-b)<=e,name+": "+a+" != "+b);
    }
    static void check(String name,Check action) {
        count++;
        Sim.reset(0,0,0);
        camera=new Limelight3A();
        Sim.devices.put("limelight",camera);
        try { action.run(); System.out.println("PASS\t"+name); }
        catch (Throwable error) { System.out.println("FAIL\t"+name+"\t"+error); }
    }
    static Route run() throws Exception {
        Route route=new Route(); route.runOpMode(); Sim.assertStopped();
        require(camera.stops==1,"camera polling not stopped on exit");
        var cap=org.firstinspires.ftc.teamcode.opmodes.Subcode.class.getDeclaredField("MAX_POWER");
        cap.setAccessible(true);
        require(Sim.maxAbsPower<=cap.getDouble(null)+1e-9,"active user power cap exceeded");
        return route;
    }
    static void noTarget() throws Exception {
        Route route=run();
        require(route.returned && !route.result,"unavailable target must return false");
        require(Sim.maxAbsPower==0,"unavailable target commanded motion/search");
    }
    public static void main(String[] args) {
        for (double bearing:new double[]{25,-25,0}) {
            check("aim-specific-id-"+bearing,() -> {
                camera.bearing=bearing;
                Route route=run(); require(route.result,"did not align requested ID");
                near(Sim.heading,bearing,1.6,"final camera bearing");
                near(Sim.x,0,1e-8,"no translation X"); near(Sim.y,0,1e-8,"no translation Y");
                require(Sim.frames.stream().anyMatch(f -> Boolean.TRUE.equals(f.values().get("LL Aimed"))),"successful aim had no current aligned telemetry");
                require(camera.starts==1,"camera must start in INIT");
            });
        }
        check("missing-id-no-search",() -> { camera.absentTag=true; noTarget(); });
        check("null-result-no-motion",() -> { camera.nullResult=true; noTarget(); });
        check("invalid-result-no-motion",() -> { camera.invalid=true; noTarget(); });
        check("stale-result-no-motion",() -> { camera.age=500; noTarget(); });
        check("negative-result-age-no-motion",() -> { camera.age=-1; noTarget(); });
        check("nan-tag-error-no-motion",() -> { camera.nanError=true; noTarget(); });
        check("nan-camera-timestamp-no-motion",() -> { camera.nanTimestamp=true; noTarget(); });
        check("camera-read-exception-no-motion",() -> { camera.throwsRead=true; noTarget(); });
        check("frozen-centered-frame-clears-live-status",() -> {
            camera.bearing=0; camera.frozen=true;
            Route route=run(); require(route.result,"fresh centred point must finish immediately under the requested deadband");
            require(Sim.maxAbsPower==0,"centered frozen frame moved");
            var last=Sim.frames.get(Sim.frames.size()-1).values();
            require(Boolean.FALSE.equals(last.get("LL Target Seen")) && Boolean.FALSE.equals(last.get("LL Aimed")),"frozen image left stale success telemetry");
            require("--".equals(last.get("LL Slant Distance (m)")),"frozen image kept an old distance");
        });
        check("frozen-offcenter-stops",() -> {
            camera.frozen=true;
            Route route=run(); require(!route.result && route.returned,"frozen image accepted");
            require(Sim.clock-Sim.startAt<1,"frozen image kept turning");
        });
        check("target-loss-stops-and-returns",() -> {
            camera.loseAfter=0.1;
            Route route=run(); require(route.returned && !route.result,"lost tag kept aiming");
            require(Sim.maxAbsPower>0,"loss injection never reached motion");
        });
        check("STOP-during-aim-aborts",() -> {
            Sim.stopAtMotion=0.1;
            Route route=run(); require(!route.returned,"STOP returned into caller actions");
        });
        check("negative-ID-rejected",() -> {
            Route route=new Route(); route.id=-1; route.runOpMode(); Sim.assertStopped();
            require(!route.returned && Sim.maxAbsPower==0,"invalid ID drove or returned normally");
        });
        check("camera-optional-for-chassis",() -> {
            Sim.devices.remove("limelight");
            Route route=new Route(); route.runOpMode(); Sim.assertStopped();
            require(route.returned && !route.result && Sim.maxAbsPower==0,"missing camera not handled safely");
        });
        check("nonzero-sticks-interrupt-aim",() -> {
            camera.bearing=30;
            Route route=new Route();
            route.gamepad1.left_stick_x=1;
            route.runOpMode(); Sim.assertStopped();
            require(route.returned && !route.result,"nonzero sticks did not interrupt aim");
            near(Sim.heading,0,1e-9,"interrupt still rotated the chassis");
            require(Sim.maxAbsPower==0,"interrupt still commanded the chassis");
        });
        check("mid-aim-stick-interrupts",() -> {
            camera.bearing=60;
            Route route=new Route();
            Sim.onAdvance=() -> { if(Sim.clock>=Sim.startAt+.15) route.gamepad1.right_stick_x=1; };
            route.runOpMode(); Sim.assertStopped();
            require(route.returned && !route.result,"mid-aim stick did not interrupt");
            require(Sim.maxAbsPower>0,"aim never moved before interrupt");
            require(Math.abs(Sim.wrap(Sim.heading-60))>1,"aim reached target despite interrupt");
        });
        check("manual-resumes-after-aim",() -> {
            camera.bearing=15;
            Route route=new Route() {
                @Override protected void runPath() {
                    require(TURN_Target(7),"aim did not complete");
                    double alignedHeading=Sim.heading;
                    for (int i=0;i<10;i++) { driveManual(1,0,0); sleep(20); }
                    near(Sim.heading,alignedHeading,0.01,"manual introduced unwanted rotation");
                    Sim.routeDone();
                }
            };
            route.runOpMode(); Sim.assertStopped();
            require(Math.hypot(Sim.x,Sim.y)>1,"manual translation did not resume");
        });
        System.out.println("CASES\t"+count);
    }
}
