import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.opmodes.Subcode;
import org.firstinspires.ftc.teamcode.opmodes.test;
import testsupport.Sim;

public class TestMechanismControlsTest {
    /** 仅用于读取 Subcode 的 protected 调参常量，使期望值跟随当前配置。 */
    static class Exposed extends test {
        static final double RT1=INTAKE_RT_POWER1,RT2=INTAKE_RT_POWER2,
                RB1=INTAKE_RB_POWER1,RB2=INTAKE_RB_POWER2,LB1=INTAKE_LB_POWER1,LB2=INTAKE_LB_POWER2;
    }
    static DcMotor intake,intake2;
    static DcMotorEx wheel;
    static int count,failed;
    interface Body { void run() throws Exception; }
    static void require(boolean ok,String why) { if(!ok) throw new AssertionError(why); }
    static void setup() {
        Sim.reset(0,0,0); Sim.stopAtTime=1.2;
        intake=new DcMotor();intake2=new DcMotor();wheel=new DcMotorEx();
        Sim.devices.put("intake",intake);Sim.devices.put("intake2",intake2);Sim.devices.put("shooter",wheel);
    }
    static void check(String name,Body body) {
        count++;setup();try { body.run();System.out.println("PASS\t"+name); }
        catch(Throwable error) { failed++;System.out.println("FAIL\t"+name+"\t"+error); }
    }
    static void state(double first,double second) {
        require(Math.abs(intake.getPower()-first)<1e-10 && Math.abs(intake2.getPower()-second)<1e-10,"intake state");
        require(wheel.getPower()==0,"flywheel must stay off in these RT/RB/LB branches");
    }
    static void held(float rt,boolean rb,boolean lb,double first,double second) throws Exception {
        test op=new test();op.gamepad1.right_trigger=rt;op.gamepad2.right_bumper=rb;op.gamepad2.left_bumper=lb;
        boolean[] sampled={false};
        Sim.onAdvance=() -> { if(Sim.clock>=.6) { state(first,second);sampled[0]=true; } };
        op.runOpMode();Sim.assertStopped();
        require(sampled[0] && RobotLog.getGlobalErrorMsg().isEmpty(),"state loop failed: "+RobotLog.getGlobalErrorMsg());
        require(wheel.getPower()==0 && intake.getPower()==0 && intake2.getPower()==0,"STOP left mechanisms active");
    }
    public static void main(String[] args) {
        check("RT-opens-at-normalized-1-feeds", () -> {
            test op=new test();op.gamepad1.right_trigger=1;boolean[] sampled={false};
            Sim.onAdvance=() -> { if(Sim.clock>=.6) { state(Exposed.INTAKE_RT_POWER1,Exposed.INTAKE_RT_POWER2);sampled[0]=true; } };
            op.runOpMode();Sim.assertStopped();
            require(sampled[0] && RobotLog.getGlobalErrorMsg().isEmpty(),"RT did not run: "+RobotLog.getGlobalErrorMsg());
        });
        check("RB-held-closes-feeds-and-stops-flywheel", () -> held(0,true,false,Exposed.INTAKE_RB_POWER1,Exposed.INTAKE_RB_POWER2));
        check("LB-held-closes-reverses-and-stops-flywheel", () -> held(0,false,true,Exposed.INTAKE_LB_POWER1,Exposed.INTAKE_LB_POWER2));
        check("idle-closes-and-stops-all-mechanisms", () -> held(0,false,false,0,0));
        check("RT-priority-over-both-bumpers", () -> held(1,true,true,Exposed.INTAKE_RT_POWER1,Exposed.INTAKE_RT_POWER2));
        check("RB-priority-over-LB", () -> held(0,true,true,Exposed.INTAKE_RB_POWER1,Exposed.INTAKE_RB_POWER2));
        check("partial-RT-press-is-active", () -> held(.5f,false,false,Exposed.INTAKE_RT_POWER1,Exposed.INTAKE_RT_POWER2));
        check("RT-at-deadzone-boundary-stays-idle", () -> held(.1f,false,false,0,0));
        for(String next:new String[]{"RB","LB","idle"}) check("release-RT-to-"+next, () -> {
            test op=new test();op.gamepad1.right_trigger=1;boolean[] before={false},after={false};
            Sim.onAdvance=() -> {
                op.gamepad1.right_trigger=Sim.clock<.4?1:0;
                op.gamepad2.right_bumper=Sim.clock>=.4 && next.equals("RB");
                op.gamepad2.left_bumper=Sim.clock>=.4 && next.equals("LB");
                if(Sim.clock>=.6 && Sim.clock<.7) { state(Exposed.INTAKE_RT_POWER1,Exposed.INTAKE_RT_POWER2);before[0]=true; }
                if(Sim.clock>.8) { state(next.equals("RB")?Exposed.INTAKE_RB_POWER1:next.equals("LB")?Exposed.INTAKE_LB_POWER1:0,next.equals("RB")?Exposed.INTAKE_RB_POWER2:next.equals("LB")?Exposed.INTAKE_LB_POWER2:0);after[0]=true; }
            };
            op.runOpMode();Sim.assertStopped();require(before[0]&&after[0]&&RobotLog.getGlobalErrorMsg().isEmpty(),"transition failed");
        });
        check("gamepad2-A-toggles-flywheel-on-then-off", () -> {
            test op=new test();boolean[] on={false},off={false};
            Sim.stopAtTime=1.2;
            Sim.onAdvance=() -> {
                double c=Sim.clock;
                op.gamepad2.setB((c>=.35&&c<.45)||(c>=.7&&c<.8));
                if(c>=.55&&c<.65){require(wheel.getPower()>0,"A did not start flywheel");on[0]=true;}
                if(c>=.9){require(wheel.getPower()==0,"second A did not stop flywheel");off[0]=true;}
            };
            op.runOpMode();Sim.assertStopped();
            require(on[0] && off[0] && RobotLog.getGlobalErrorMsg().isEmpty(),"A toggle failed: "+RobotLog.getGlobalErrorMsg());
        });
        check("gamepad2-A-held-toggles-only-once", () -> {
            test op=new test();boolean[] running={false};
            Sim.stopAtTime=1.2;
            Sim.onAdvance=() -> {
                op.gamepad2.setB(Sim.clock>=.35);
                if(Sim.clock>=.6&&Sim.clock<1.1){require(wheel.getPower()>0,"held A toggled again");running[0]=true;}
            };
            op.runOpMode();Sim.assertStopped();
            require(running[0] && RobotLog.getGlobalErrorMsg().isEmpty(),"held A repeated: "+RobotLog.getGlobalErrorMsg());
        });
        check("RT-does-not-stop-running-flywheel", () -> {
            test op=new test();boolean[] checked={false};
            Sim.stopAtTime=1.2;
            Sim.onAdvance=() -> {
                double c=Sim.clock;
                op.gamepad2.setB(c>=.35&&c<.45);
                op.gamepad1.right_trigger=c>=.6?1:0;
                if(c>=.8&&c<1.1){require(wheel.getPower()>0,"RT stopped the flywheel");checked[0]=true;}
            };
            op.runOpMode();Sim.assertStopped();
            require(checked[0] && RobotLog.getGlobalErrorMsg().isEmpty(),"RT interfered with flywheel: "+RobotLog.getGlobalErrorMsg());
        });
        check("release-RT-still-closes-during-blocking-aim", () -> {
            com.qualcomm.hardware.limelightvision.Limelight3A camera=new com.qualcomm.hardware.limelightvision.Limelight3A();
            camera.targetId=30;camera.bearing=60;Sim.devices.put("limelight",camera);
            test op=new test();op.gamepad1.right_trigger=1;boolean[] stopped={false};
            Sim.onAdvance=() -> {
                op.gamepad1.setA(Sim.clock>=.3);op.gamepad1.right_trigger=Sim.clock<.4?1:0;
                if(Sim.clock>.43) { state(.55,0,0);stopped[0]=true; }
            };
            op.runOpMode();Sim.assertStopped();
            require(stopped[0] && Sim.frames.stream().anyMatch(f -> f.time()>.43 && "TURN_Target".equals(f.values().get("Action"))),"no verified release while aim still blocking");
            require(RobotLog.getGlobalErrorMsg().isEmpty(),"aim release fault");
        });
        check("gamepad2-A-release-repress-on-off-on-off", () -> {
            test op=new test();boolean[] on={false},off={false},resumed={false};
            Sim.stopAtTime=1.5;
            Sim.onAdvance=() -> {
                double c=Sim.clock;
                op.gamepad2.setB((c>=.35&&c<.41)||(c>=.55&&c<.61)||(c>=.8&&c<.86)||(c>=1.1&&c<1.16));
                if(c>=.45&&c<.52){require(wheel.getPower()>0,"first press did not start");on[0]=true;}
                if(c>=.65&&c<.75){require(wheel.getPower()==0,"second press did not stop");off[0]=true;}
                if(c>=.9&&c<1.05){require(wheel.getPower()>0,"third press did not restart");resumed[0]=true;}
            };
            op.runOpMode();Sim.assertStopped();
            require(on[0] && off[0] && resumed[0] && RobotLog.getGlobalErrorMsg().isEmpty(),"release/re-press failed: "+RobotLog.getGlobalErrorMsg());
        });
        check("voltage-compensation-scales-intake-at-10V", () -> {
            Sim.batteryVolts=10;
            test op=new test();op.gamepad1.right_trigger=1;boolean[] sampled={false};
            Sim.onAdvance=() -> {
                if(Sim.clock>=.3){
                    require(Math.abs(intake.getPower()-.69*1.2)<1e-9 && Math.abs(intake2.getPower()-.8*1.2)<1e-9,"intake not compensated: "+intake.getPower()+" "+intake2.getPower());
                    sampled[0]=true;
                }
            };
            op.runOpMode();Sim.assertStopped();
            require(sampled[0] && RobotLog.getGlobalErrorMsg().isEmpty(),"compensation check failed: "+RobotLog.getGlobalErrorMsg());
        });
        check("STOP-then-sensor-error-is-not-hardware-fault", () -> {
            Sim.stopAtTime=.5;
            new Subcode(0,0,0){@Override protected void runPath() throws InterruptedException {
                while(opModeIsActive()) sleep(20);
                throw new IllegalStateException("Pinpoint not READY: NOT_READY");
            }}.runOpMode();
            Sim.assertStopped();
            require(RobotLog.getGlobalErrorMsg().isEmpty(),"operator STOP reported as hardware fault: "+RobotLog.getGlobalErrorMsg());
        });
        System.out.println("CASES\t"+count);
        if(failed>0) throw new AssertionError(failed+" failed");
    }
}
