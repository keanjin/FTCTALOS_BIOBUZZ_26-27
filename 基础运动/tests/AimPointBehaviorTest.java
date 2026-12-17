import com.qualcomm.hardware.limelightvision.Limelight3A;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import org.firstinspires.ftc.teamcode.opmodes.Subcode;
import testsupport.Sim;

public class AimPointBehaviorTest {
    interface Check { void run() throws Exception; }
    static Limelight3A camera;
    static int count;
    static class LiveRoute extends Subcode {
        LiveRoute() { super(0,0,0); setAimTarget(7); }
        @Override protected void runPath() {
            for (int i=0;i<12;i++) { driveManual(0,0,0); sleep(20); }
            Sim.routeDone();
        }
    }
    static Pose3D pose(DistanceUnit unit,double x,double y,double z,double roll,double pitch,double yaw) {
        return new Pose3D(new Position(unit,x,y,z,0),new YawPitchRollAngles(AngleUnit.DEGREES,yaw,pitch,roll,0));
    }
    static void require(boolean ok,String message) { if (!ok) throw new AssertionError(message); }
    static double number(String key) {
        Object value=Sim.frames.get(Sim.frames.size()-1).values().get(key);
        require(value!=null,"missing telemetry: "+key);
        return Double.parseDouble(String.valueOf(value));
    }
    static boolean flag(String key) {
        Object value=Sim.frames.get(Sim.frames.size()-1).values().get(key);
        require(value instanceof Boolean,"missing boolean telemetry: "+key+"="+value);
        return (Boolean)value;
    }
    static void near(double a,double b,double tolerance,String message) {
        require(Double.isFinite(a) && Math.abs(a-b)<=tolerance,message+": "+a+" vs "+b);
    }
    static void check(String name,Check action) {
        count++; Sim.reset(0,0,0); camera=new Limelight3A(); Sim.devices.put("limelight",camera);
        try { action.run(); System.out.println("PASS\t"+name); }
        catch(Throwable error) { System.out.println("FAIL\t"+name+"\t"+error); }
    }
    static void live() throws Exception { new LiveRoute().runOpMode(); Sim.assertStopped(); }
    public static void main(String[] args) {
        check("live-ranges-before-A-with-pitch-45",() -> {
            camera.poseOverride=pose(DistanceUnit.METER,1,2,3,0,0,0);
            live();
            require(flag("LL Target Seen"),"requested tag not recognized live");
            require(!flag("LL Aimed"),"off-centre target marked aligned");
            near(number("LL Slant Distance (m)"),Math.sqrt(14),0.001,"3D range");
            near(number("LL Horizontal Distance (m)"),Math.sqrt(13.5),0.001,"pitch-corrected horizontal range");
            require(Sim.maxAbsPower==0,"live telemetry must not rotate the robot");
            require(Sim.frames.stream().anyMatch(f -> f.time()<Sim.startAt && f.values().containsKey("LL Target Seen")),"vision not updated in INIT");
        });
        check("centimetre-pose-converted-to-metres",() -> {
            camera.poseOverride=pose(DistanceUnit.CM,100,200,300,0,0,0);
            live();
            near(number("LL Slant Distance (m)"),Math.sqrt(14),0.001,"pose unit conversion");
        });
        check("deadband-inside-finishes-without-waiting",() -> {
            camera.poseOverride=pose(DistanceUnit.METER,Math.tan(Math.toRadians(0.19)),0,1,0,0,0);
            new LiveRoute() {
                @Override protected void runPath() {
                    double before=Sim.clock;
                    require(TURN_Target(7),"0.19 degree error must complete");
                    near(Sim.clock,before,1e-9,"deadband must not wait for old settle timer");
                    require(Sim.maxAbsPower==0,"inside deadband drove motors");
                    Sim.routeDone();
                }
            }.runOpMode();
            Sim.assertStopped();
        });
        check("deadband-outside-not-aligned",() -> {
            camera.poseOverride=pose(DistanceUnit.METER,Math.tan(Math.toRadians(0.21)),0,1,0,0,0);
            live(); require(!flag("LL Aimed"),"0.21 degrees is outside deadband");
        });
        check("negative-deadband-inside",() -> {
            camera.poseOverride=pose(DistanceUnit.METER,Math.tan(Math.toRadians(-0.19)),0,1,0,0,0);
            live(); require(flag("LL Aimed"),"negative 0.19-degree error must also align");
        });
        check("missing-Full3D-is-not-zero-range",() -> {
            camera.missingPose=true; live();
            require(flag("LL Target Seen"),"2D ID recognition must remain visible");
            require(!flag("LL 3D Valid") && !flag("LL Aimed"),"absent 3D pose accepted");
            var last=Sim.frames.get(Sim.frames.size()-1).values();
            require("--".equals(last.get("LL Slant Distance (m)")) && "--".equals(last.get("LL Horizontal Distance (m)")),"invalid 3D returned fake distance");
        });
        check("missing-Full3D-does-not-rotate",() -> {
            camera.missingPose=true;
            new LiveRoute() {
                @Override protected void runPath() {
                    require(!TURN_Target(7),"missing 3D must return false");
                    require(Sim.maxAbsPower==0,"missing 3D caused blind aiming");
                    Sim.routeDone();
                }
            }.runOpMode();
            Sim.assertStopped();
        });
        check("wrong-ID-not-recognized-as-selected-target",() -> {
            camera.targetId=8; live();
            require(!flag("LL Target Seen") && !flag("LL Aimed"),"another tag falsely counted as requested ID");
        });
        check("loss-clears-both-status-and-ranges",() -> {
            camera.poseOverride=pose(DistanceUnit.METER,0,0,2,0,0,0);
            Sim.onAdvance=() -> { if (Sim.clock>=0.30) camera.absentTag=true; };
            live();
            require(!flag("LL Target Seen") && !flag("LL Aimed"),"lost target left a stale success flag");
            require("--".equals(Sim.frames.get(Sim.frames.size()-1).values().get("LL Slant Distance (m)")),"lost target left stale range");
        });
        check("manual-turn-clears-live-aligned-status",() -> {
            camera.bearing=0;
            new LiveRoute() {
                @Override protected void runPath() {
                    driveManual(0,0,0); require(flag("LL Aimed"),"initial centred target not aligned");
                    for(int i=0;i<10;i++) { driveManual(0,0,1); sleep(20); }
                    driveManual(0,0,0);
                    require(flag("LL Target Seen") && !flag("LL Aimed"),"manual turn kept historical aligned flag");
                    Sim.routeDone();
                }
            }.runOpMode(); Sim.assertStopped();
        });
        check("target-selection-updates-live-before-aim-call",() -> {
            camera.targetId=8;
            new LiveRoute() {
                @Override protected void runPath() {
                    driveManual(0,0,0); require(!flag("LL Target Seen"),"wrong selected ID initially seen");
                    setAimTarget(8); driveManual(0,0,0);
                    require(flag("LL Target Seen") && flag("LL 3D Valid"),"new selected ID not updated live");
                    setAimTarget(7); driveManual(0,0,0);
                    require(!flag("LL Target Seen") && !flag("LL Aimed"),"ID switch kept old target data");
                    Sim.routeDone();
                }
            }.runOpMode(); Sim.assertStopped();
        });
        check("frozen-frame-clears-live-telemetry",() -> {
            camera.frozen=true; camera.bearing=0; live();
            require(!flag("LL Target Seen") && !flag("LL Aimed"),"frozen camera kept live booleans true");
        });
        check("behind-camera-pose-invalid",() -> {
            camera.poseOverride=pose(DistanceUnit.METER,0,0,-2,0,0,0); live();
            require(flag("LL Target Seen") && !flag("LL 3D Valid"),"behind-camera 3D accepted");
        });
        check("nonfinite-orientation-invalid",() -> {
            camera.poseOverride=pose(DistanceUnit.METER,0,0,2,0,0,Double.NaN); live();
            require(flag("LL Target Seen") && !flag("LL 3D Valid"),"NaN orientation accepted");
        });
        System.out.println("CASES\t"+count);
    }
}
