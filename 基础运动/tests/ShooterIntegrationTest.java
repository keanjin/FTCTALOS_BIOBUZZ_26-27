package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import testsupport.Sim;

public class ShooterIntegrationTest {
    // 显式保留共享的 gamepad2 A 开关；test 的 RT/机构行为由 TestMechanismControlsTest 覆盖。
    static class ManualShooterRoute extends test {
        ManualShooterRoute() { enableShooter(true); }
        @Override protected void updateMechanismControls() { }
    }
    interface Body { void run() throws Exception; }
    static int count,failed;
    static DcMotorEx motor;
    static Limelight3A camera;
    static void require(boolean value,String reason) { if(!value) throw new AssertionError(reason); }
    static void check(String name,Body body) {
        count++; Sim.reset(0,0,0); Sim.stopAtTime=.9;
        Sim.devices.put("intake",new com.qualcomm.robotcore.hardware.DcMotor());
        Sim.devices.put("intake2",new com.qualcomm.robotcore.hardware.DcMotor());
        motor=new DcMotorEx(); camera=new Limelight3A(); camera.targetId=30; camera.bearing=0;
        try {
            var f=Subcode.class.getDeclaredField("CAMERA_PITCH_DEG"); f.setAccessible(true);
            camera.mountPitchDeg=f.getDouble(null);
            Sim.devices.put("shooter",motor); Sim.devices.put("limelight",camera);
            body.run();
            System.out.println("PASS\t"+name);
        } catch(Throwable error) { failed++; System.out.println("FAIL\t"+name+"\t"+error); }
    }
    static void finish(test op) throws Exception {
        op.runOpMode(); Sim.assertStopped();
        require(motor.getPower()==0,"flywheel output left active");
        require(motor.commands.stream().noneMatch(c->c[1]>0 && c[0]<Sim.startAt),"flywheel before START");
        require(camera.stops>0,"camera not stopped in finally");
    }
    static int spinBlocks() {
        int result=0; boolean positive=false;
        for(double[] c:motor.commands) { if(c[1]>0&&!positive) result++; positive=c[1]>0; }
        return result;
    }
    static void stopsAfter(double time) {
        require(motor.positiveCommands>0,"scenario never spun first");
        require(motor.commands.stream().noneMatch(c->c[0]>=time+.021 && c[1]>0),"nonzero output after stop condition");
    }
    static void standbyBetween(double from,double to) {
        require(motor.positiveCommands>0,"scenario never enabled flywheel");
        var samples=Sim.frames.stream().filter(f->f.time()>=from+.021&&f.time()<to&&f.values().get("Shooter Target RPM") instanceof Number).toList();
        require(!samples.isEmpty(),"no standby samples");
        require(samples.stream().allMatch(f->Math.abs(((Number)f.values().get("Shooter Target RPM")).doubleValue()-Subcode.STANDBY_RPM)<1e-8),"missing tag must hold configured standby RPM");
        require(motor.commands.stream().anyMatch(c->c[0]>=from+.021&&c[0]<to&&c[1]>0),"no standby power");
    }
    static void armAt(test op,double time) { Sim.onAdvance=()->op.gamepad2.setB(Sim.clock>=time); }
    static Pose3D levelPoint(double right,double forward,double up) {
        double a=Math.toRadians(camera.mountPitchDeg);
        return new Pose3D(new Position(DistanceUnit.METER,right,forward*Math.sin(a)-up*Math.cos(a),forward*Math.cos(a)+up*Math.sin(a),0),new YawPitchRollAngles(AngleUnit.DEGREES,0,0,0,0));
    }
    public static void main(String[] args) {
        check("gamepad2-A-held-starts-once",()->{
            test op=new ManualShooterRoute(); armAt(op,.25); finish(op);
            require(spinBlocks()==1,"held A toggled repeatedly");
            require(Sim.maxAbsPower==0,"shooter A drove chassis");
        });
        check("gamepad2-release-repress-on-off-on-off",()->{
            test op=new ManualShooterRoute();
            Sim.onAdvance=()->op.gamepad2.setB((Sim.clock>=.25&&Sim.clock<.31)||(Sim.clock>=.36&&Sim.clock<.41)||(Sim.clock>=.46&&Sim.clock<.51)||(Sim.clock>=.56&&Sim.clock<.61));
            finish(op); require(spinBlocks()==2,"expected exactly two spin-up blocks");
        });
        check("INIT-held-button-cannot-start-flywheel",()->{
            test op=new ManualShooterRoute(); armAt(op,.05); finish(op); require(motor.positiveCommands==0,"INIT held button armed shooter");
        });
        check("queued-edge-at-START-requires-new-press",()->{
            Sim.startAt=.19; test op=new ManualShooterRoute(); armAt(op,Sim.startAt-.001); finish(op); require(motor.positiveCommands==0,"queued pre-route edge armed shooter");
        });
        check("gamepad1-A-alone-never-enables-shooter",()->{
            test op=new ManualShooterRoute(); Sim.onAdvance=()->op.gamepad1.setA(Sim.clock>=.25); finish(op); require(motor.positiveCommands==0,"aim button spun flywheel");
        });
        check("gamepad2-off-processed-inside-blocking-aim",()->{
            test op=new ManualShooterRoute(); camera.bearing=60;
            Sim.onAdvance=()->{op.gamepad1.setA(Sim.clock>=.30);op.gamepad2.setB((Sim.clock>=.25&&Sim.clock<.30)||(Sim.clock>=.40&&Sim.clock<.46));};
            finish(op); stopsAfter(.40);
            require(Sim.frames.stream().anyMatch(f->"TURN_Target".equals(f.values().get("Action"))&&f.time()>.4&&Boolean.FALSE.equals(f.values().get("Shooter Enabled"))),"no off telemetry during blocking aim");
        });
        check("distance-command-updates-inside-blocking-aim",()->{
            test op=new ManualShooterRoute(); camera.poseOverride=levelPoint(.8,2,1.14);
            Sim.onAdvance=()->{op.gamepad1.setA(Sim.clock>=.30);op.gamepad2.setB(Sim.clock>=.25);if(Sim.clock>=.45)camera.poseOverride=levelPoint(.8,3,1.14);};
            finish(op);
            double before=Sim.frames.stream().filter(f->f.time()>.32&&f.time()<.4&&f.values().get("Shooter Target RPM") instanceof Number)
                    .mapToDouble(f->((Number)f.values().get("Shooter Target RPM")).doubleValue()).findFirst().orElseThrow();
            double after=Sim.frames.stream().filter(f->f.time()>.5&&f.time()<.6&&f.values().get("Shooter Target RPM") instanceof Number)
                    .mapToDouble(f->((Number)f.values().get("Shooter Target RPM")).doubleValue()).findFirst().orElseThrow();
            require(Math.abs(after-before)>10,"range change did not update target during TURN_Target");
        });
        check("lost-tag-configured-standby-and-reacquisition-auto-resume",()->{
            test op=new ManualShooterRoute(); Sim.onAdvance=()->{op.gamepad2.setB(Sim.clock>=.25);camera.absentTag=Sim.clock>=.4&&Sim.clock<.6;};
            finish(op); standbyBetween(.4,.6);
            require(Sim.frames.stream().anyMatch(f->f.time()>.65&&f.time()<.8&&f.values().get("Shooter Target RPM") instanceof Number
                    &&Math.abs(((Number)f.values().get("Shooter Target RPM")).doubleValue()-Subcode.STANDBY_RPM)>1),"tag reacquisition did not resume auto RPM");
        });
        check("stale-image-uses-configured-standby",()->{
            test op=new ManualShooterRoute(); Sim.onAdvance=()->{op.gamepad2.setB(Sim.clock>=.25);if(Sim.clock>=.4)camera.age=151;};finish(op);standbyBetween(.4,.88);
        });
        check("frozen-camera-frame-uses-configured-standby",()->{
            test op=new ManualShooterRoute(); Sim.onAdvance=()->{op.gamepad2.setB(Sim.clock>=.25);if(Sim.clock>=.4)camera.frozen=true;};finish(op);standbyBetween(.68,.88);
        });
        check("Full3D-loss-stops-flywheel",()->{
            test op=new ManualShooterRoute(); Sim.onAdvance=()->{op.gamepad2.setB(Sim.clock>=.25);if(Sim.clock>=.4)camera.missingPose=true;};finish(op);stopsAfter(.4);
        });
        check("IMU-fault-stops-flywheel-too",()->{
            test op=new ManualShooterRoute(); Sim.onAdvance=()->{op.gamepad2.setB(Sim.clock>=.25);if(Sim.clock>=.4){Sim.fault="imu-zero-timestamp";Sim.faultAt=-1;}};finish(op);stopsAfter(.4);
        });
        check("STOP-removes-flywheel-output",()->{
            test op=new ManualShooterRoute(); Sim.stopAtTime=.45;armAt(op,.25);finish(op);stopsAfter(.45);
        });
        check("route-return-stops-and-IDLE-button-cannot-rearm",()->{
            test op=new ManualShooterRoute(){@Override protected void runPath(){while(Sim.clock<.4){driveManual(0,0,0);sleep(20);}Sim.routeDone();}};
            Sim.onAdvance=()->op.gamepad2.setB((Sim.clock>=.25&&Sim.clock<.31)||(Sim.clock>=.45));
            finish(op);stopsAfter(Sim.routeEndedAt);
            require(Sim.frames.stream().anyMatch(f->f.afterRoute()&&f.values().containsKey("Shooter Actual RPM")),"no idle flywheel telemetry");
        });
        check("route-runtime-exception-stops-flywheel",()->{
            test op=new ManualShooterRoute(){@Override protected void runPath(){while(Sim.clock<.4){driveManual(0,0,0);sleep(20);}throw new IllegalStateException("injected route failure");}};
            armAt(op,.25);finish(op);stopsAfter(.4);
        });
        check("route-interruption-stops-flywheel",()->{
            test op=new ManualShooterRoute(){@Override protected void runPath() throws InterruptedException{while(Sim.clock<.4){driveManual(0,0,0);sleep(20);}throw new InterruptedException("injected interruption");}};
            armAt(op,.25);boolean caught=false;
            try{op.runOpMode();}catch(InterruptedException expected){caught=true;}
            require(caught,"interruption swallowed");require(motor.getPower()==0,"interrupted flywheel still powered");Sim.assertStopped();stopsAfter(.4);
        });
        check("one-drive-stop-failure-still-stops-flywheel-and-camera",()->{
            test op=new ManualShooterRoute();
            Sim.onAdvance=()->{op.gamepad2.setB(Sim.clock>=.25);if(Sim.clock>=.4){Sim.lf.failZeroPower=true;Sim.stopped=true;}};
            boolean caught=false;try{op.runOpMode();}catch(IllegalStateException expected){caught=true;}
            require(caught,"injected motor failure not reached");require(motor.positiveCommands>0&&motor.getPower()==0,"flywheel not stopped");
            require(Sim.lb.getPower()==0&&Sim.rf.getPower()==0&&Sim.rb.getPower()==0,"other drive wheels not stopped");require(camera.stops>0,"camera shutdown skipped");
        });
        check("switching-selected-tag-immediately-stops-output",()->{
            test op=new ManualShooterRoute();Sim.onAdvance=()->{op.gamepad2.setB(Sim.clock>=.25);if(Sim.clock>=.4)op.setAimTarget(31);};finish(op);stopsAfter(.4);
        });
        check("full-telemetry-same-packet",()->{
            test op=new ManualShooterRoute();armAt(op,.25);finish(op);
            require(Sim.frames.stream().filter(f->f.values().containsKey("Action")).allMatch(f->f.values().containsKey("LL Aimed")&&f.values().containsKey("Shooter Target RPM")&&f.values().containsKey("IMU heading (deg)")),"split packet");
            require(Sim.frames.stream().filter(f->f.time()<Sim.startAt).allMatch(f->f.values().containsKey("Shooter Actual RPM")&&f.values().containsKey("LL Horizontal Distance (m)")),"missing INIT calibration telemetry");
        });
        check("unrelated-route-does-not-initialize-shooter",()->{
            Subcode route=new Subcode(0,0,0){@Override protected void runPath(){Sim.routeDone();}};
            route.runOpMode();Sim.assertStopped();require(motor.commands.isEmpty(),"ordinary autonomous touched shooter hardware");
        });
        System.out.println("CASES\t"+count);
        if(failed>0)throw new AssertionError(failed+" failed");
    }
}
