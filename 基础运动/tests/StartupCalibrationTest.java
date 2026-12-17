import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.opmodes.test;
import testsupport.Sim;

public class StartupCalibrationTest {
    interface Body { void run() throws Exception; }
    static int count, failed;
    static void require(boolean value, String reason) { if (!value) throw new AssertionError(reason); }
    static void check(String name, Body body) {
        count++; Sim.reset(0, 0, 0); Sim.stopAtTime=1.2;
        try { body.run(); System.out.println("PASS\t"+name); }
        catch (Throwable error) { failed++; System.out.println("FAIL\t"+name+"\t"+error); }
    }
    static test configured() {
        Sim.devices.put("intake", new DcMotor());
        Sim.devices.put("intake2", new DcMotor());
        Sim.devices.put("shooter", new DcMotorEx());
        return new test();
    }
    public static void main(String[] args) {
        check("early-START-waits-for-CALIBRATING-then-runs-real-test", () -> {
            Sim.readyAt=.8;
            test op=configured(); op.gamepad1.left_stick_y=-.5f;
            op.runOpMode(); Sim.assertStopped();
            require(RobotLog.getGlobalErrorMsg().isEmpty(), "calibrating was treated as fatal: "+RobotLog.getGlobalErrorMsg());
            require(Sim.clock>=1.2, "test stopped before calibration completed");
            require(!Double.isNaN(Sim.firstPowerAt) && Sim.firstPowerAt>=Sim.readyAt, "power issued before READY or route never ran");
            require(Sim.odo.setCount==1 && Sim.odo.setTime>=Sim.readyAt, "pose reference set before READY");
            require(Sim.odo.resetCount==1, "calibration was repeatedly reset while waiting");
        });
        check("already-READY-starts-without-unconditional-delay", () -> {
            configured().runOpMode(); Sim.assertStopped();
            require(RobotLog.getGlobalErrorMsg().isEmpty(), "healthy start failed");
            require(Sim.odo.setTime<.3, "already READY unnecessarily delayed");
            require(Sim.frames.stream().noneMatch(f -> f.values().containsKey("Startup")), "waited despite READY");
        });
        check("permanent-CALIBRATING-times-out-with-no-power", () -> {
            Sim.neverReady=true; Sim.stopAtTime=10;
            configured().runOpMode(); Sim.assertStopped();
            require(Sim.clock>=5.2 && Sim.clock<5.3, "missing bounded five-second wait: "+Sim.clock);
            require(Double.isNaN(Sim.firstPowerAt) && Sim.odo.setCount==0, "armed before calibration");
            require(RobotLog.getGlobalErrorMsg().contains("after 5.0s: CALIBRATING"), "timeout lost status: "+RobotLog.getGlobalErrorMsg());
        });
        check("STOP-during-calibration-exits-without-fault-or-power", () -> {
            Sim.readyAt=2; Sim.stopAtTime=.4;
            configured().runOpMode(); Sim.assertStopped();
            require(Sim.clock<.45 && Sim.odo.setCount==0 && Double.isNaN(Sim.firstPowerAt), "STOP did not cancel startup");
            require(RobotLog.getGlobalErrorMsg().isEmpty(), "operator STOP became a fault");
        });
        check("hardware-fault-during-wait-fails-without-full-timeout", () -> {
            Sim.readyAt=2;
            Sim.onAdvance=() -> { if (Sim.clock>=.4) { Sim.fault="status"; Sim.faultAt=-1; } };
            configured().runOpMode(); Sim.assertStopped();
            require(Sim.clock<.5 && Sim.odo.setCount==0 && Double.isNaN(Sim.firstPowerAt), "hardware fault waited or powered");
            require(RobotLog.getGlobalErrorMsg().contains("FAULT_IMU_RUNAWAY"), "hardware fault was hidden");
        });
        check("runtime-CALIBRATING-still-stops-immediately", () -> {
            test op=configured(); op.gamepad1.left_stick_y=-.5f;
            Sim.onAdvance=() -> { if (Sim.clock>=.3) Sim.neverReady=true; };
            op.runOpMode(); Sim.assertStopped();
            require(Sim.maxAbsPower>0 && Sim.clock<.4, "runtime localization loss got startup grace");
            require(RobotLog.getGlobalErrorMsg().contains("Pinpoint not READY"), "runtime protection was removed");
        });
        check("held-mechanism-inputs-never-power-during-calibration", () -> {
            Sim.readyAt=.8; test op=configured();
            DcMotorEx flywheel=(DcMotorEx)Sim.devices.get("shooter");
            Sim.onAdvance=() -> {
                op.gamepad1.right_trigger=1; op.gamepad1.right_trigger_pressed=true;
                op.gamepad2.setB(Sim.clock>=.85); // 校准完成后按住B；RT分支的sleep(200)会跳过短按键窗口，故不设上限。
                if (Sim.clock<Sim.readyAt) require(flywheel.getPower()==0 && Double.isNaN(Sim.firstPowerAt), "mechanism powered while calibrating");
            };
            op.runOpMode(); Sim.assertStopped();
            require(RobotLog.getGlobalErrorMsg().isEmpty() && flywheel.positiveCommands>0, "real A press did not work after READY");
            require(Sim.firstPowerAt>=Sim.readyAt && flywheel.getPower()==0, "unsafe mechanism startup/final stop");
        });
        check("thread-interruption-cancels-calibration-without-fault", () -> {
            Sim.neverReady=true;
            Sim.onAdvance=() -> { if (Sim.clock>=.35) Thread.currentThread().interrupt(); };
            try { configured().runOpMode(); }
            finally { Thread.interrupted(); }
            Sim.assertStopped();
            require(Sim.clock<.4 && Sim.odo.setCount==0 && RobotLog.getGlobalErrorMsg().isEmpty(), "interrupt failed to cancel startup");
        });
        System.out.println("CASES\t"+count);
        if (failed>0) throw new AssertionError(failed+" failed");
    }
}
