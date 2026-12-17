import java.util.*;
import java.lang.reflect.Modifier;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import org.firstinspires.ftc.teamcode.opmodes.Subcode;
import testsupport.Sim;

public final class MotionBehaviorTest {
    interface Plan { void run(TestRoute route) throws InterruptedException; }
    interface Check { void run() throws Exception; }
    static final String[] PACKET = {"IMU heading (deg)", "Pinpoint heading (deg)",
        "Relative X (m)", "Relative Y (m)", "Field X (m)", "Field Y (m)", "Action"};
    static double sx, sy, h0;
    static int count;

    static final class TestRoute extends Subcode {
        final Plan plan;
        boolean entered, marker;
        TestRoute(Plan plan) { this(plan,sx,sy,h0); }
        TestRoute(Plan plan,double startXcm,double startYcm,double startHeadingDeg) {
            super(startXcm,startYcm,startHeadingDeg);
            this.plan=plan;
        }
        @Override protected void runPath() throws InterruptedException {
            entered=true; plan.run(this); Sim.routeDone();
        }
    }
    static void require(boolean value, String message) { if (!value) throw new AssertionError(message); }
    static void near(double actual, double expected, double tolerance, String name) {
        require(Double.isFinite(actual) && Math.abs(actual-expected)<=tolerance,
            name+" expected "+expected+" +/- "+tolerance+", actual "+actual);
    }
    static void test(String name, Check action) {
        count++;
        try { Sim.reset(sx,sy,h0); action.run(); System.out.println("PASS\t"+name); }
        catch (Throwable error) {
            System.out.println("FAIL\t"+name+"\t"+error.getClass().getSimpleName()+": "+error.getMessage());
        }
    }
    static TestRoute run(Plan plan) throws InterruptedException {
        TestRoute route=new TestRoute(plan); route.runOpMode(); Sim.assertStopped(); return route;
    }
    static void completed(TestRoute route) {
        require(route.entered && Sim.routeFinished,"route did not complete");
        require(Sim.stopped,"runOpMode returned before STOP");
    }
    static void finalPosition(double x, double y) { near(Sim.x,x,2.0,"world X cm"); near(Sim.y,y,2.0,"world Y cm"); }
    static double numeric(Object value) {
        if (value instanceof Number number) return number.doubleValue();
        return Double.parseDouble(String.valueOf(value).trim().replace(",",""));
    }
    static void packet(Sim.Frame frame, boolean target) {
        for (String key:PACKET) require(frame.values().containsKey(key),"missing caption "+key+" in "+frame.values());
        if (target) require(frame.values().containsKey("Target"),"action packet missing Target: "+frame.values());
    }
    static void abort(Plan action) throws Exception {
        TestRoute route=run(r -> { action.run(r); r.marker=true; r.MOVE(90,30); });
        require(!route.marker,"failed/stopped action returned into remaining route");
        require(!Sim.routeFinished,"remaining route completed after fault/STOP");
    }
    static void invalid() {
        test("reject-unconfigured-start", () -> {
            TestRoute route=run(r -> r.MOVE(0,40));
            require(!route.entered,"invalid start entered route");
            require(Sim.maxAbsPower==0,"invalid start powered motors");
        });
    }
    static void valid() {
        test("public-api-shape", () -> {
            require(Modifier.isFinal(Subcode.class.getMethod("runOpMode").getModifiers()),"runOpMode must be final");
            for (var method: new java.lang.reflect.Method[] {
                Subcode.class.getMethod("MOVE",double.class,double.class),
                Subcode.class.getMethod("TURN",double.class),
                Subcode.class.getMethod("TURN_to",double.class)}) {
                for (Class<?> exception:method.getExceptionTypes())
                    require(RuntimeException.class.isAssignableFrom(exception),"public motion API declares checked exception");
            }
        });
        test("empty-route-init-and-stop", () -> {
            TestRoute route=run(r -> { }); completed(route); finalPosition(sx,sy);
            require(Sim.maxAbsPower==0,"empty route powered motors");
            require(Sim.odo.resetCount==1 && Sim.odo.resetTime<Sim.startAt,"reset must happen once in INIT");
            require(!Sim.resetWhilePowered,"Pinpoint reset while powered");
            require(Sim.odo.setCount==1 && Sim.odo.setTime>=Sim.startAt,"local zero must be set once at START");
            require(!Sim.prematureSetPosition && Sim.localZeroCorrect,"START Pose2D must be local (0,0,0)");
            require(Sim.imuReadTimes.stream().anyMatch(t -> t>=Sim.startAt),"no Hub yaw read at START");
            long after=Sim.frames.stream().filter(f -> f.afterRoute()).count();
            require(after>=3,"empty route did not continue telemetry until STOP");
            for (Sim.Frame frame:Sim.frames) if (frame.afterRoute()) packet(frame,false);
        });
        test("independent-program-starts", () -> {
            TestRoute first=new TestRoute(r -> { },100,200,0);
            TestRoute second=new TestRoute(r -> { },-75,25,90);
            Sim.reset(100,200,0); first.runOpMode(); Sim.assertStopped();
            Sim.Frame one=Sim.frames.get(Sim.frames.size()-1);
            near(numeric(one.values().get("Field X (m)")),1,1e-9,"first program X metres");
            near(numeric(one.values().get("Field Y (m)")),2,1e-9,"first program Y metres");
            Sim.reset(-75,25,90); second.runOpMode(); Sim.assertStopped();
            Sim.Frame two=Sim.frames.get(Sim.frames.size()-1);
            near(numeric(two.values().get("Field X (m)")),-0.75,1e-9,"second program X metres");
            near(numeric(two.values().get("Field Y (m)")),0.25,1e-9,"second program Y metres");
        });
        test("hardware-calibration", () -> {
            run(r -> { });
            require(Sim.lf.getDirection()==DcMotor.Direction.FORWARD && Sim.lb.getDirection()==DcMotor.Direction.FORWARD,"left directions");
            require(Sim.rf.getDirection()==DcMotor.Direction.REVERSE && Sim.rb.getDirection()==DcMotor.Direction.REVERSE,"right directions");
            for (DcMotor motor:List.of(Sim.lf,Sim.lb,Sim.rf,Sim.rb))
                require(motor.zeroPowerBehavior==DcMotor.ZeroPowerBehavior.BRAKE,"motor must BRAKE");
            near(Sim.odo.xOffsetMm,-65,1e-9,"X pod offset mm"); near(Sim.odo.yOffsetMm,-75,1e-9,"Y pod offset mm");
            near(Sim.odo.resolution,19.894,1e-9,"ticks/mm");
            require(Sim.odo.xDirection==GoBildaPinpointDriver.EncoderDirection.FORWARD &&
                Sim.odo.yDirection==GoBildaPinpointDriver.EncoderDirection.REVERSED,"pod encoder directions");
            require(Sim.imu.parameters!=null,"IMU not initialized");
            require(Sim.imu.parameters.orientationOnRobot.logo==RevHubOrientationOnRobot.LogoFacingDirection.LEFT &&
                Sim.imu.parameters.orientationOnRobot.usb==RevHubOrientationOnRobot.UsbFacingDirection.UP,"Hub mounting orientation");
        });
        for (double direction:new double[]{0,90,180,270,45,135,225,315}) {
            final double angle=direction;
            test("field-move-"+(int)angle, () -> {
                TestRoute route=run(r -> r.MOVE(angle,45)); completed(route);
                finalPosition(sx+45*Math.sin(Math.toRadians(angle)),sy+45*Math.cos(Math.toRadians(angle)));
                near(Sim.heading,h0,1.5,"MOVE must preserve heading");
                require(Sim.maxHeadingDeparture<1.6,"MOVE rotated instead of strafing");
            });
        }
        test("negative-distance", () -> {
            completed(run(r -> r.MOVE(35,-40)));
            finalPosition(sx-40*Math.sin(Math.toRadians(35)),sy-40*Math.cos(Math.toRadians(35)));
            near(Sim.heading,h0,1.5,"negative MOVE heading");
        });
        test("zero-distance-no-power", () -> {
            completed(run(r -> r.MOVE(193,0))); finalPosition(sx,sy);
            require(Sim.maxAbsPower==0,"zero-distance MOVE commanded power");
        });
        test("move-after-turn-fixed-start-basis", () -> {
            completed(run(r -> { r.TURN(90); r.MOVE(0,40); r.TURN(-135); r.MOVE(90,35); }));
            finalPosition(sx+35,sy+40); near(Sim.heading,h0-45,2.5,"compound heading");
        });
        test("turn-and-return-to-same-point", () -> {
            completed(run(r -> { r.MOVE(45,30); r.TURN(180); r.MOVE(225,30); }));
            finalPosition(sx,sy); near(Sim.heading,h0+180,2.5,"compound turn");
        });
        for (double angle:new double[]{90,-90,270,-270,360,-360,0}) {
            test("relative-turn-"+(int)angle, () -> {
                completed(run(r -> r.TURN(angle))); finalPosition(sx,sy);
                near(Sim.heading,h0+angle,2.0,"unwrapped relative turn");
                if (angle==0) require(Sim.maxAbsPower==0,"TURN(0) commanded power");
            });
        }
        for (double target:new double[]{10,350,h0+180,h0+720,h0-720}) {
            double requested=target;
            test("absolute-turn-"+(int)target, () -> {
                double delta=Sim.wrap(requested-h0); if (Math.abs(delta+180)<1e-9) delta=180;
                completed(run(r -> r.TURN_to(requested))); finalPosition(sx,sy);
                near(Sim.heading,h0+delta,2.0,"absolute shortest path (+180 right)");
            });
        }
        test("telemetry-complete-same-frame", () -> {
            completed(run(r -> r.MOVE(45,45)));
            int actionPackets=0;
            Set<Double> timestamps=new HashSet<>();
            for (Sim.Frame frame:Sim.frames) {
                if (frame.time()>=Sim.startAt) packet(frame,false);
                if (frame.time()>Sim.firstPowerAt && frame.time()<Sim.routeEndedAt) {
                    require(timestamps.add(frame.time()),"multiple telemetry.update calls in one action loop at "+frame.time());
                    packet(frame,true); actionPackets++;
                }
            }
            require(actionPackets>=3,"no live action telemetry");
            Sim.Frame last=Sim.frames.get(Sim.frames.size()-1);
            near(numeric(last.values().get("Field X (m)")),Sim.x/100,0.0025,"telemetry field X metres");
            near(numeric(last.values().get("Field Y (m)")),Sim.y/100,0.0025,"telemetry field Y metres");
            near(numeric(last.values().get("Relative X (m)")),(Sim.x-sx)/100,0.0025,"telemetry relative X metres");
            near(numeric(last.values().get("Relative Y (m)")),(Sim.y-sy)/100,0.0025,"telemetry relative Y metres");
            near(Sim.wrap(numeric(last.values().get("IMU heading (deg)"))-Sim.heading),0,0.25,"IMU telemetry heading");
            near(Sim.wrap(numeric(last.values().get("Pinpoint heading (deg)"))-Sim.heading),0,0.25,"Pinpoint telemetry heading");
        });
        test("telemetry-after-turn", () -> {
            completed(run(r -> r.TURN(270)));
            Sim.Frame last=Sim.frames.get(Sim.frames.size()-1); packet(last,false);
            near(Sim.wrap(numeric(last.values().get("IMU heading (deg)"))-Sim.heading),0,0.25,"IMU cumulative sign/wrap");
            near(Sim.wrap(numeric(last.values().get("Pinpoint heading (deg)"))-Sim.heading),0,0.25,"Pinpoint sign/wrap");
        });
        test("stop-during-move-aborts-route", () -> {
            Sim.stopAtMotion=0.18; abort(r -> r.MOVE(0,100)); require(Sim.maxAbsPower>0,"STOP case never moved");
        });
        test("stop-during-turn-aborts-route", () -> {
            Sim.stopAtMotion=0.18; abort(r -> r.TURN(360)); require(Sim.maxAbsPower>0,"STOP case never turned");
        });
        test("not-ready-at-start", () -> {
            Sim.neverReady=true;
            TestRoute route=run(r -> r.MOVE(0,40));
            require(!route.entered && Sim.maxAbsPower==0,"not READY allowed route/power");
        });
        test("valid-zero-yaw-with-real-sample", () -> {
            Sim.hubYawBase=0;
            completed(run(r -> r.MOVE(0,20)));
            finalPosition(sx,sy+20);
        });
        test("invalid-first-yaw-even-if-next-read-recovers", () -> {
            Sim.imu.failFirstStartRead=true;
            TestRoute route=run(r -> r.MOVE(0,40));
            require(!route.entered && Sim.maxAbsPower==0,"invalid START baseline accepted");
        });
        for (String reading:List.of("status","x","y","heading","velocity","imu","imu-zero-timestamp","exception")) {
            test("mid-motion-fault-"+reading, () -> {
                Sim.fault=reading; abort(r -> r.MOVE(0,100));
                require(Sim.maxAbsPower>0,"mid-motion fault never reached motion");
            });
            test("preflight-fault-"+reading, () -> {
                Sim.fault=reading; Sim.faultAt=-1;
                TestRoute route=run(r -> r.MOVE(0,40));
                require(!route.entered && Sim.maxAbsPower==0,"invalid initial sensors allowed route/power");
            });
        }
        test("frozen-position-timeout", () -> {
            Sim.freeze=true; abort(r -> r.MOVE(0,100));
            require(Sim.clock<60,"frozen odometry did not time out within 60 simulated seconds");
        });
        for (String operation:List.of("move-angle","move-distance","relative-turn","absolute-turn")) {
            for (double bad:new double[]{Double.NaN,Double.POSITIVE_INFINITY,Double.NEGATIVE_INFINITY}) {
                test("invalid-parameter-"+operation+"-"+bad, () -> {
                    abort(r -> { switch(operation) {
                        case "move-angle": r.MOVE(bad,30); break;
                        case "move-distance": r.MOVE(0,bad); break;
                        case "relative-turn": r.TURN(bad); break;
                        case "absolute-turn": r.TURN_to(bad); break;
                    }});
                    require(Sim.maxAbsPower==0,"invalid parameter powered motors");
                });
            }
        }
        test("each-action-finally-stops", () -> {
            completed(run(r -> {
                r.MOVE(0,20); require(!Sim.motorsPowered(),"MOVE returned powered");
                r.TURN(90); require(!Sim.motorsPowered(),"TURN returned powered");
                r.TURN_to(h0); require(!Sim.motorsPowered(),"TURN_to returned powered");
            }));
        });
        test("route-return-immediately-stops", () -> {
            completed(run(r -> {
                for (DcMotor motor:List.of(Sim.lf,Sim.lb,Sim.rf,Sim.rb)) motor.setPower(0.2);
            }));
            near(Sim.x,sx,1e-9,"no travel after route return X");
            near(Sim.y,sy,1e-9,"no travel after route return Y");
        });
        test("one-stop-failure-still-stops-other-motors", () -> {
            TestRoute route=new TestRoute(r -> {
                for (DcMotor motor:List.of(Sim.lf,Sim.lb,Sim.rf,Sim.rb)) motor.setPower(0.2);
                Sim.lf.failZeroPower=true;
                throw new IllegalStateException("injected route failure");
            });
            try { route.runOpMode(); } catch (RuntimeException expected) { }
            require(Sim.lb.getPower()==0 && Sim.rf.getPower()==0 && Sim.rb.getPower()==0,
                    "one failing motor prevented stopping remaining wheels");
            require(Sim.stopped,"hardware stop failure must also request OpMode STOP");
        });
        test("interrupted-route-finally-stops", () -> {
            TestRoute route=new TestRoute(r -> {
                Sim.lf.setPower(0.2); Sim.lb.setPower(0.2); Sim.rf.setPower(0.2); Sim.rb.setPower(0.2);
                throw new InterruptedException("injected route interruption");
            });
            try { route.runOpMode(); } catch (InterruptedException expected) { }
            Sim.assertStopped();
        });
    }
    public static void main(String[] args) {
        sx=Double.parseDouble(args[1]); sy=Double.parseDouble(args[2]); h0=Double.parseDouble(args[3]);
        if (args[0].equals("invalid")) invalid(); else valid();
        System.out.println("CASES\t"+count);
    }
}
