package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import testsupport.Sim;

public class ShooterBehaviorTest {
    static int cases;
    static final double REF_RPM=Subcode.REFERENCE_RPM, REF_ELEV=90-Subcode.REFERENCE_ANGLE_FROM_VERTICAL_DEG;
    static final double MF=Subcode.MUZZLE_FORWARD_OF_CAMERA_M, REF_CAM=Subcode.REFERENCE_CAMERA_DISTANCE_M;
    static DcMotorEx motor;
    static Shooter shooter;
    static void check(boolean value,String message) { if(!value) throw new AssertionError(message); }
    static void near(double actual,double expected,double tolerance) { check(Math.abs(actual-expected)<=tolerance,"expected "+expected+" actual "+actual); }
    static void test(String name,Runnable body) {
        try { body.run(); cases++; System.out.println("PASS\t"+name); }
        catch(Throwable t) { System.out.println("FAIL\t"+name+"\t"+t); throw new AssertionError(name,t); }
    }
    static void reset() {
        Sim.reset(0,0,0); Sim.advance(Sim.startAt);
        motor=new DcMotorEx(); shooter=new Shooter(motor);
    }
    static void frame(double range) { shooter.update(true,true,30,0,range,1.14257); }
    static void standby() { shooter.update(false,false,30,Double.NaN,Double.NaN,Double.NaN); }
    static double value(String key) {
        Telemetry t=new Telemetry(); shooter.addTelemetry(t);
        return ((Number)t.pending.get(key)).doubleValue();
    }
    static double target() { return value("Shooter Target RPM"); }
    static void stopped() { near(target(),0,0); near(motor.getPower(),0,0); check(!shooter.isEnabled(),"must disarm"); }
    static void setRpm(double rpm) { motor.forcedVelocity=-rpm*28/60; }
    static void readyFrame(double range) {
        frame(range); setRpm(target()); frame(range); Sim.advance(.27); frame(range);
    }
    static double clamp(double power) { return Math.max(0,Math.min(Subcode.SHOOTER_MAX_POWER,power)); }
    public static void main(String[] args) {
        String mode=args[0];
        if(mode.equals("pidf-changed")) {
            test("subcode-pidf-controls-power-not-hub",()->{
                reset(); setRpm(0); shooter.start(); standby();
                double requested=Subcode.STANDBY_RPM;
                near(motor.getPower(),clamp(.0001*requested+.0002*requested),1e-10);
                Sim.advance(.02); setRpm(600); standby();
                double error=requested-600;
                double expected=.0001*requested+.0002*error-.000001*600/.02+.00003*error*.02;
                near(motor.getPower(),clamp(expected),1e-9);
            });
            System.out.println("CASES\t"+cases);return;
        }
        if(mode.startsWith("invalid-")) {
            test("invalid-controller-config-fails-closed",()->{reset();shooter.start();standby();stopped();check(motor.positiveCommands==0,"invalid config powered motor");});
            System.out.println("CASES\t"+cases);return;
        }
        if(mode.equals("integral")) {
            test("saturated-output-does-not-wind-up-integral",()->{
                reset(); setRpm(0); shooter.start(); standby();
                for(int i=0;i<50;i++){Sim.advance(.02);standby();}
                check(motor.getPower()>Subcode.PID_F*Subcode.STANDBY_RPM+.05&&motor.getPower()<=Subcode.SHOOTER_MAX_POWER,"integral did not raise output toward target");
                // 抗饱和：饱和期间积分只累积到刚好使输出达上限；无抗饱和时会涨到积分上限0.5。
                setRpm(Subcode.STANDBY_RPM+600);
                for(int i=0;i<5;i++){Sim.advance(.02);standby();}
                check(motor.getPower()<Subcode.SHOOTER_MAX_POWER-.01,"saturation kept accumulating integral");
                shooter.stop();shooter.start();setRpm(0);standby();
                near(motor.getPower(),clamp(Subcode.PID_F*Subcode.STANDBY_RPM),1e-9);
            });
            test("long-gap-keeps-integral-and-caps-step",()->{
                reset();setRpm(0);shooter.start();standby();Sim.advance(.02);standby();
                Sim.advance(.2);setRpm(Subcode.STANDBY_RPM);standby();
                check(motor.getPower()>clamp(Subcode.PID_F*Subcode.STANDBY_RPM)+1e-6,"long gap cleared the integral");
            });
            System.out.println("CASES\t"+cases);return;
        }
        if(mode.equals("production")) {
            test("production-new-sample-constants",()->{near(REF_RPM,3150,0);near(Subcode.REFERENCE_ANGLE_FROM_VERTICAL_DEG,18,0);near(Subcode.LAUNCH_ANGLE_FROM_VERTICAL_DEG,18,0);near(Subcode.REFERENCE_CAMERA_DISTANCE_M,1.57,0);});
            test("production-reference-point-targets-reference-rpm",()->{reset();shooter.start();frame(1.57);near(target(),REF_RPM,1e-6);check(motor.getPower()>0,"no output at reference point");});
            System.out.println("CASES\t"+cases);return;
        }
        if(mode.equals("angle-changed") || mode.equals("height-changed")) {
            test("changed-geometry-preserves-reference-conditions",()->{
                reset();shooter.start();frame(1.5);
                double currentHeight=mode.equals("height-changed")?.4:.32;
                double currentAngle=mode.equals("angle-changed")?45:REF_ELEV;
                double live=Shooter.requiredSpeedSquared(1.5-MF,Subcode.HIVE_AIM_HEIGHT_M-currentHeight,currentAngle);
                double ref=Shooter.requiredSpeedSquared(REF_CAM-MF,Subcode.HIVE_AIM_HEIGHT_M-.32,REF_ELEV);
                near(target(),REF_RPM*Math.sqrt(live/ref),1e-8);
                check(Math.abs(target()-REF_RPM)>1,"current geometry rewrote old sample");
            });
            System.out.println("CASES\t"+cases);return;
        }
        boolean configured=mode.equals("configured")||mode.equals("capped");
        test("startup-is-off",()->{reset();frame(1.5);stopped();});
        test("reverse-float-power-mode",()->{
            reset();check(motor.getDirection()==DcMotorSimple.Direction.REVERSE,"direction");
            check(motor.mode==DcMotor.RunMode.RUN_WITHOUT_ENCODER,"Hub velocity loop still enabled");
            check(motor.zeroPowerBehavior==DcMotor.ZeroPowerBehavior.FLOAT,"float");
        });
        test("missing-optional-motor",()->{reset();Shooter absent=new Shooter(null);absent.start();absent.update(false,false,30,0,0,0);check(!absent.isEnabled(),"missing hardware armed");});
        test("no-tag-uses-configured-standby",()->{reset();shooter.start();standby();near(target(),Subcode.STANDBY_RPM,0);check(motor.getPower()>0,"no standby output");});
        test("seen-tag-without-3D-stops",()->{reset();shooter.start();shooter.update(true,false,30,Double.NaN,Double.NaN,Double.NaN);stopped();});
        test("repeated-start-is-not-a-toggle",()->{reset();shooter.start();standby();shooter.start();standby();near(target(),Subcode.STANDBY_RPM,0);check(shooter.isEnabled(),"start toggled off");});
        test("stall-fault-latches",()->{reset();motor.stalled=true;shooter.start();standby();Sim.advance(2.1);standby();stopped();shooter.start();standby();stopped();});
        test("projectile-equation-analytic",()->near(Shooter.requiredSpeedSquared(2,0,45),19.6133,1e-8));
        test("unreachable-height",()->check(Double.isNaN(Shooter.requiredSpeedSquared(.5,1.2,55)),"unreachable trajectory"));
        test("invalid-trajectory-inputs",()->{
            for(double v:new double[]{Double.NaN,Double.POSITIVE_INFINITY,-1,0})check(Double.isNaN(Shooter.requiredSpeedSquared(v,1,55)),"invalid range");
            for(double v:new double[]{0,90,Double.NaN})check(Double.isNaN(Shooter.requiredSpeedSquared(2,1,v)),"invalid angle");
        });
        test("negative-raw-feedback-reduces-power-above-target",()->{
            reset();setRpm(0);shooter.start();standby();double accelerating=motor.getPower();
            setRpm(4000);Sim.advance(.02);standby();
            near(value("Shooter Raw RPM"),-4000,1e-8);near(value("Shooter Actual RPM"),4000,1e-8);
            check(motor.getPower()<accelerating,"4000RPM feedback increased power");
            double err=Subcode.STANDBY_RPM-4000; near(motor.getPower(),clamp(Subcode.PID_F*Subcode.STANDBY_RPM+Subcode.PID_P*err+Subcode.PID_I*err*.02),1e-9);
        });
        test("power-rises-when-speed-drops",()->{
            reset();setRpm(Subcode.STANDBY_RPM);shooter.start();standby();double steady=motor.getPower();
            Sim.advance(.02);setRpm(300);standby();check(motor.getPower()>steady,"speed drop did not increase power");
        });
        test("independent-motor-converges-to-standby",()->{
            reset();shooter.start();
            for(int i=0;i<150;i++){standby();Sim.advance(.02);}
            standby();near(value("Shooter Actual RPM"),Subcode.STANDBY_RPM,Subcode.RPM_TOLERANCE);
            check(shooter.isAtSpeed(),"synthetic motor never settled");
        });
        test("power-is-capped-never-reversed-and-no-time-advance-is-safe",()->{
            reset();setRpm(0);shooter.start();
            for(int i=0;i<20;i++){standby();check(motor.getPower()>=0&&motor.getPower()<=Subcode.SHOOTER_MAX_POWER,"power bounds");}
            setRpm(6000);standby();check(motor.getPower()>=0,"reverse braking");
        });
        test("reverse-and-overspeed-faults-remove-power",()->{
            for(double rpm:new double[]{-100,7000}){
                reset();shooter.start();standby();setRpm(rpm);standby();stopped();shooter.start();standby();stopped();
            }
        });
        test("invalid-encoder-and-io-faults-remove-power",()->{
            for(int fault=0;fault<4;fault++){
                reset();shooter.start();standby();
                if(fault==0)motor.invalidVelocity=true;
                if(fault==1)motor.forcedVelocity=Double.POSITIVE_INFINITY;
                if(fault==2)motor.failRead=true;
                if(fault==3)motor.failWrite=true;
                standby();stopped();
            }
        });
        test("stop-and-restart-clears-controller",()->{
            reset();setRpm(0);shooter.start();standby();double first=motor.getPower();
            shooter.stop();stopped();shooter.start();standby();near(motor.getPower(),first,1e-9);
        });
        if(!configured) {
            test("missing-reference-rejects-auto-only",()->{reset();shooter.start();readyFrame(1.5);stopped();});
        } else {
            test("reference-target-and-encoder-conversion",()->{reset();shooter.start();frame(1.5);double e=REF_RPM*Math.sqrt(Shooter.requiredSpeedSquared(1.5-MF,Subcode.HIVE_AIM_HEIGHT_M-.32,REF_ELEV)/Shooter.requiredSpeedSquared(REF_CAM-MF,Subcode.HIVE_AIM_HEIGHT_M-.32,REF_ELEV))+Shooter.entryMarginRpm(1.5);near(target(),e,1e-8);motor.forcedVelocity=-e*28/60;frame(1.5);near(value("Shooter Actual RPM"),e,1e-8);});
            test("realtime-distance-changes-target",()->{reset();shooter.start();frame(1.5);double old=target();frame(3);check(target()>old,"range did not change target");});
            test("muzzle-offset-applied-to-reference-and-live",()->{
                reset();shooter.start();frame(1.55);
                near(target(),REF_RPM*Math.sqrt(Shooter.requiredSpeedSquared(1.55-MF,Subcode.HIVE_AIM_HEIGHT_M-.32,REF_ELEV)/Shooter.requiredSpeedSquared(REF_CAM-MF,Subcode.HIVE_AIM_HEIGHT_M-.32,REF_ELEV))+Shooter.entryMarginRpm(Math.hypot(0,1.55)),1e-8);
            });
            test("lateral-range-is-vector-not-scalar",()->{
                reset();shooter.start();shooter.update(true,true,30,.4,1.5,1.1);
                near(target(),REF_RPM*Math.sqrt(Shooter.requiredSpeedSquared(Math.hypot(.4,1.5-MF),Subcode.HIVE_AIM_HEIGHT_M-.32,REF_ELEV)/Shooter.requiredSpeedSquared(REF_CAM-MF,Subcode.HIVE_AIM_HEIGHT_M-.32,REF_ELEV))+Shooter.entryMarginRpm(Math.hypot(.4,1.5)),1e-8);
            });
            test("ready-requires-continuous-measured-speed",()->{
                reset();shooter.start();frame(1.5);check(!shooter.isAtSpeed(),"initial ready");
                setRpm(target());frame(1.5);Sim.advance(.1);frame(1.5);check(!shooter.isAtSpeed(),"premature ready");
                Sim.advance(.16);frame(1.5);check(shooter.isAtSpeed(),"no ready");
                frame(4);check(!shooter.isAtSpeed(),"new target kept ready");
            });
            test("toggle-off-removes-power",()->{reset();shooter.toggle();frame(1.5);shooter.toggle();stopped();check(!shooter.isAtSpeed(),"stale ready");});
            test("lost-target-standby-and-reacquisition-auto",()->{reset();shooter.start();frame(1.5);standby();near(target(),Subcode.STANDBY_RPM,0);frame(1.5);near(target(),REF_RPM,1e-8);});
            test("wrong-tag-or-invalid-vector-stops",()->{
                reset();shooter.start();frame(1.5);shooter.update(true,true,31,0,1.5,1);stopped();
                reset();shooter.start();frame(1.5);shooter.update(true,true,30,Double.NaN,1.5,1);stopped();
            });
            test("behind-muzzle-unreachable-and-overlimit-rejected",()->{
                for(double range:new double[]{MF-.01,.2,50}){reset();shooter.start();frame(range);stopped();check(!shooter.isAtSpeed(),"invalid shot ready");}
            });
            test("explicit-stop-clears-output-and-ready",()->{reset();shooter.start();readyFrame(1.5);shooter.stop();stopped();check(!shooter.isAtSpeed(),"ready not reset");});
            if(mode.equals("capped")) test("power-cap-does-not-claim-unreached-speed-ready",()->{
                reset();shooter.start();frame(4);
                check(target()>Subcode.SHOOTER_MAX_POWER*6000,"test target must exceed synthetic capped speed");
                near(motor.getPower(),Subcode.SHOOTER_MAX_POWER,1e-9);
                for(int i=0;i<150;i++){Sim.advance(.02);frame(4);}
                check(shooter.isEnabled()&&!shooter.isAtSpeed(),"capped speed falsely ready");
                check(motor.commands.stream().allMatch(c->c[1]>=0&&c[1]<=Subcode.SHOOTER_MAX_POWER),"power escaped bounds");
            });
        }
        test("telemetry-stays-in-one-packet",()->{
            reset();Telemetry t=new Telemetry();shooter.addTelemetry(t);check(Sim.frames.isEmpty(),"helper flushed telemetry");
            check(t.pending.containsKey("Shooter Raw RPM")&&t.pending.containsKey("Shooter Power")&&t.pending.containsKey("Shooter Actual RPM"),"missing diagnostics");
        });
        System.out.println("CASES\t"+cases);
    }
}
