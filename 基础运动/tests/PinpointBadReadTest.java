import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.opmodes.test;
import testsupport.Sim;

public class PinpointBadReadTest {
    interface Body { void run() throws Exception; }
    static int count, failed;
    static DcMotor intake, intake2;
    static DcMotorEx wheel;
    static void require(boolean value,String why) { if(!value) throw new AssertionError(why); }
    static void check(String name,Body body) {
        count++; Sim.reset(0,0,0); Sim.stopAtTime=.8;
        intake=new DcMotor(); intake2=new DcMotor(); wheel=new DcMotorEx();
        Sim.devices.put("intake",intake); Sim.devices.put("intake2",intake2); Sim.devices.put("shooter",wheel);
        try { body.run(); System.out.println("PASS\t"+name); }
        catch(Throwable error) { failed++; System.out.println("FAIL\t"+name+"\t"+error); }
    }
    static void requireAllZero() {
        require(!Sim.motorsPowered() && intake.getPower()==0 && intake2.getPower()==0 && wheel.getPower()==0,"outputs not zero during bad-read retry");
    }
    public static void main(String[] args) {
        check("single-BAD_READ-at-Shooter-start-pauses-all-and-recovers", () -> {
            test op=new test(); op.gamepad1.left_stick_y=-.4f; op.gamepad1.right_trigger=1;
            boolean[] injected={false}, waited={false};
            Sim.onAdvance=() -> {
                if(Sim.odo.badReadActive) { waited[0]=true; requireAllZero(); }
                if(!injected[0] && Sim.clock>=.3) { injected[0]=true; Sim.odo.badReadsRemaining=1; }
            };
            op.runOpMode(); Sim.assertStopped(); requireAllZero();
            require(injected[0],"never injected bad frame");
            require(RobotLog.getGlobalErrorMsg().isEmpty(),"single bad frame still aborts: "+RobotLog.getGlobalErrorMsg());
            require(Sim.clock>=.8 && waited[0],"did not safely resume real test loop");
            require(Sim.odo.badReadFrames==1 && Sim.odo.badReadPoseAccesses==0,"stale/corrupt pose was consumed");
        });
        check("last-allowed-retry-recovers-without-resetting-pose", () -> {
            boolean[] injected={false};
            Sim.onAdvance=() -> {
                if(Sim.odo.badReadActive) requireAllZero();
                if(!injected[0] && Sim.clock>=.3) { injected[0]=true; Sim.odo.badReadsRemaining=3; }
            };
            new test().runOpMode(); Sim.assertStopped(); requireAllZero();
            require(Sim.clock>=.8 && RobotLog.getGlobalErrorMsg().isEmpty(),"last retry failed to recover");
            require(Sim.odo.badReadFrames==3 && Sim.odo.badReadPoseAccesses==0,"wrong retry budget or stale pose");
            require(Sim.odo.resetCount==1 && Sim.odo.setCount==1,"recovery reset field reference");
        });
        check("persistent-BAD_READ-exits-after-three-extra-reads", () -> {
            boolean[] injected={false};
            Sim.onAdvance=() -> {
                if(Sim.odo.badReadActive) requireAllZero();
                if(!injected[0] && Sim.clock>=.3) { injected[0]=true; Sim.odo.badReadsRemaining=100; }
            };
            new test().runOpMode(); Sim.assertStopped(); requireAllZero();
            require(Sim.clock<.4 && Sim.odo.badReadFrames==4,"persistent bad read was not bounded");
            require(RobotLog.getGlobalErrorMsg().contains("FAULT_BAD_READ") && RobotLog.loggedError!=null,"persistent communication fault hidden");
            require(Sim.odo.badReadPoseAccesses==0,"used stale pose after failed retries");
        });
        check("STOP-during-retry-cancels-before-another-I2C-read", () -> {
            boolean[] injected={false};
            Sim.onAdvance=() -> {
                if(Sim.odo.badReadActive) { requireAllZero(); Sim.stopped=true; }
                if(!injected[0] && Sim.clock>=.3) { injected[0]=true; Sim.odo.badReadsRemaining=2; }
            };
            new test().runOpMode(); Sim.assertStopped(); requireAllZero();
            require(Sim.odo.badReadFrames==1 && RobotLog.getGlobalErrorMsg().isEmpty(),"STOP retried or falsely reported fault");
        });
        check("thread-cancel-during-retry-is-not-a-hardware-fault", () -> {
            boolean[] injected={false};
            Sim.onAdvance=() -> {
                if(Sim.odo.badReadActive) { requireAllZero(); Thread.currentThread().interrupt(); }
                if(!injected[0] && Sim.clock>=.3) { injected[0]=true; Sim.odo.badReadsRemaining=2; }
            };
            try { new test().runOpMode(); } finally { Thread.interrupted(); }
            Sim.assertStopped(); requireAllZero();
            require(Sim.odo.badReadFrames==1 && RobotLog.getGlobalErrorMsg().isEmpty(),"interruption retried or falsely reported fault");
        });
        check("fresh-hardware-fault-is-not-masked-by-bad-read-recovery", () -> {
            boolean[] injected={false};
            Sim.onAdvance=() -> {
                if(Sim.odo.badReadActive) { requireAllZero(); Sim.fault="status"; Sim.faultAt=-1; }
                if(!injected[0] && Sim.clock>=.3) { injected[0]=true; Sim.odo.badReadsRemaining=1; }
            };
            new test().runOpMode(); Sim.assertStopped(); requireAllZero();
            require(Sim.clock<.4 && RobotLog.getGlobalErrorMsg().contains("FAULT_IMU_RUNAWAY"),"fresh fault ignored");
        });
        check("INIT-bad-read-can-recover-into-normal-calibration", () -> {
            Sim.odo.badReadsRemaining=1;
            Sim.onAdvance=() -> { if(Sim.odo.badReadActive) requireAllZero(); };
            new test().runOpMode(); Sim.assertStopped(); requireAllZero();
            require(Sim.clock>=.8 && RobotLog.getGlobalErrorMsg().isEmpty(),"INIT recovery rejected CALIBRATING");
            require(Sim.odo.badReadPoseAccesses==0 && Sim.odo.resetCount==1,"INIT stale sample/reset");
        });
        check("MOVE-pauses-and-resumes-only-after-a-fresh-read", () -> {
            Sim.stopAtTime=10; boolean[] injected={false}, completed={false};
            Sim.onAdvance=() -> {
                if(Sim.odo.badReadActive) requireAllZero();
                if(!injected[0] && Sim.motionElapsed()>=.1) { injected[0]=true; Sim.odo.badReadsRemaining=1; }
            };
            new org.firstinspires.ftc.teamcode.opmodes.Subcode(0,0,0) {
                @Override protected void runPath() { MOVE(0,25); completed[0]=true; Sim.routeDone(); }
            }.runOpMode();
            Sim.assertStopped();
            require(completed[0] && injected[0] && Math.abs(Sim.y-25)<=1.5,"MOVE did not safely recover");
            require(RobotLog.getGlobalErrorMsg().isEmpty() && Sim.odo.badReadPoseAccesses==0,"MOVE used bad sample or aborted");
            require(Sim.frames.stream().anyMatch(f -> ((Number)f.values().getOrDefault("Pinpoint Bad Reads",0)).intValue()>0),"recovered bad read not visible in telemetry");
        });
        System.out.println("CASES\t"+count);
        if(failed>0) throw new AssertionError(failed+" failed");
    }
}
