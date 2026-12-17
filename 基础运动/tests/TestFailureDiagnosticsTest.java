import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.opmodes.test;
import testsupport.Sim;

public class TestFailureDiagnosticsTest {
    interface Body{void run()throws Exception;}
    static int count,failed;
    static void require(boolean v,String why){if(!v)throw new AssertionError(why);}
    static void check(String name,Body body){count++;Sim.reset(0,0,0);Sim.stopAtTime=.7;Sim.devices.put("intake",new DcMotor());Sim.devices.put("intake2",new DcMotor());try{body.run();System.out.println("PASS\t"+name);}catch(Throwable t){failed++;System.out.println("FAIL\t"+name+"\t"+t);}}
    static void trigger(test op,boolean down){op.gamepad1.right_trigger_pressed=down;op.gamepad1.right_trigger=down?1:0;}
    static void missingIntake(boolean trigger)throws Exception{
        Sim.devices.remove("intake");
        test op=new test();Sim.devices.put("shooter",new DcMotorEx());
        Sim.onAdvance=()->{if(trigger)trigger(op,Sim.clock>=.25);else op.gamepad1.setRightBumper(Sim.clock>=.25);};
        op.runOpMode();Sim.assertStopped();
        require(Sim.clock<.7,"missing device scenario did not stop");
        require(RobotLog.getGlobalErrorMsg().contains("intake"),"motor error swallowed; no persistent DS error: "+RobotLog.getGlobalErrorMsg());
        require(RobotLog.loggedError!=null,"missing controller exception log");
    }
    public static void main(String[] args){
        check("right-bumper-missing-intake-error-visible",()->missingIntake(false));
        check("right-trigger-missing-intake-error-visible",()->missingIntake(true));
        check("START-calibration-timeout-error-visible",()->{Sim.neverReady=true;Sim.stopAtTime=10;new test().runOpMode();Sim.assertStopped();require(RobotLog.getGlobalErrorMsg().contains("Pinpoint not READY after"),"calibration timeout error swallowed");});
        check("RB-with-named-devices-does-not-stop-early",()->{
            Sim.devices.put("intake",new DcMotor());Sim.devices.put("intake2",new DcMotor());test op=new test();Sim.onAdvance=()->op.gamepad1.setRightBumper(Sim.clock>=.25);op.runOpMode();Sim.assertStopped();require(Sim.clock>=.7&&RobotLog.getGlobalErrorMsg().isEmpty(),"healthy RB aborted");
        });
        check("A-with-named-devices-does-not-stop-early",()->{
            Sim.devices.put("intake",new DcMotor());Sim.devices.put("intake2",new DcMotor());DcMotorEx motor=new DcMotorEx();Sim.devices.put("shooter",motor);test op=new test();Sim.onAdvance=()->{trigger(op,Sim.clock>=.25);op.gamepad2.setB(Sim.clock>=.3&&Sim.clock<.7);};op.runOpMode();Sim.assertStopped();require(Sim.clock>=.7&&RobotLog.getGlobalErrorMsg().isEmpty()&&motor.positiveCommands>0,"healthy start aborted: clock="+Sim.clock+" error="+RobotLog.getGlobalErrorMsg()+" positive="+motor.positiveCommands);require(motor.getPower()==0,"final flywheel output");
        });
        check("operator-STOP-during-aim-is-not-a-hardware-error",()->{test op=new test();Sim.stopAtMotion=.1;Sim.onAdvance=()->op.gamepad1.setA(Sim.clock>=.25);op.runOpMode();Sim.assertStopped();require(RobotLog.getGlobalErrorMsg().isEmpty(),"normal STOP was mislabeled as a fault");});
        System.out.println("CASES\t"+count);if(failed>0)throw new AssertionError(failed+" failed");
    }
}
