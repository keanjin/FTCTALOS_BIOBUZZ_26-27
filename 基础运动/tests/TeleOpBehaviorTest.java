import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.opmodes.test;
import testsupport.Sim;

public final class TeleOpBehaviorTest {
    interface Check { void run() throws Exception; }
    static int count;
    static class CountingTest extends test {
        int aimCalls;
        double blockSeconds;
        @Override public boolean TURN_Target(int num) {
            require(num>=0,"manual program passed an invalid AprilTag ID");
            aimCalls++;
            if (blockSeconds>0) Sim.advance(blockSeconds);
            return false;
        }
    }
    static void require(boolean ok,String message) { if (!ok) throw new AssertionError(message); }
    static void check(String name,Check action) {
        count++; Sim.reset(0,0,0); Sim.stopAtTime=0.7;
        Sim.devices.put("intake",new com.qualcomm.robotcore.hardware.DcMotor());
        Sim.devices.put("intake2",new com.qualcomm.robotcore.hardware.DcMotor());
        try { action.run(); System.out.println("PASS\t"+name); }
        catch(Throwable error) { System.out.println("FAIL\t"+name+"\t"+error); }
    }
    static test run(float x,float y,float turn) throws Exception {
        test op=new test();
        op.gamepad1.left_stick_x=x; op.gamepad1.left_stick_y=y; op.gamepad1.right_stick_x=turn;
        op.runOpMode(); Sim.assertStopped();
        var cap=org.firstinspires.ftc.teamcode.opmodes.Subcode.class.getDeclaredField("MAX_POWER");
        cap.setAccessible(true);
        require(Sim.maxAbsPower<=cap.getDouble(null)+1e-9,"active user power cap exceeded");
        return op;
    }
    public static void main(String[] args) {
        if (args[0].equals("unconfigured")) {
            check("reject-unconfigured-test-start",() -> {
                run(0,-1,0); require(Sim.maxAbsPower==0,"unknown test start drove motors");
            });
        } else {
            check("TeleOp-registration",() -> {
                TeleOp annotation=test.class.getAnnotation(TeleOp.class);
                require(annotation!=null && annotation.name().equals("test"),"DS program must be TeleOp named test");
                test.class.getConstructor();
            });
            check("A-held-triggers-once",() -> {
                CountingTest op=new CountingTest();
                Sim.onAdvance=() -> op.gamepad1.setA(Sim.clock>=0.25);
                op.runOpMode(); Sim.assertStopped();
                require(op.aimCalls==1,"held A triggered "+op.aimCalls+" times instead of once");
            });
            check("A-release-repress-triggers-twice",() -> {
                CountingTest op=new CountingTest();
                Sim.onAdvance=() -> op.gamepad1.setA((Sim.clock>=0.25 && Sim.clock<0.35)
                        || (Sim.clock>=0.45 && Sim.clock<0.60));
                op.runOpMode(); Sim.assertStopped();
                require(op.aimCalls==2,"two presses triggered "+op.aimCalls+" calls");
            });
            check("A-held-through-blocking-aim-no-repeat",() -> {
                CountingTest op=new CountingTest(); op.blockSeconds=0.20;
                Sim.onAdvance=() -> op.gamepad1.setA(Sim.clock>=0.25);
                op.runOpMode(); Sim.assertStopped();
                require(op.aimCalls==1,"holding A retriggered after blocking aim returned");
            });
            check("neutral-no-motion",() -> { run(0,0,0); require(Sim.maxAbsPower==0,"neutral sticks moved"); });
            check("stick-deadband",() -> { run(0.02f,-0.02f,0.02f); require(Sim.maxAbsPower==0,"deadband moved"); });
            // Canonical fixture axes are unchanged: verify command-channel compensation, not real field calibration.
            check("left-forward-sign-corrected",() -> { run(0,-1,0); require(Sim.x>1 && Math.abs(Sim.y)<1e-9,"forward sign not corrected"); });
            check("left-backward-sign-corrected",() -> { run(0,1,0); require(Sim.x< -1 && Math.abs(Sim.y)<1e-9,"backward sign not corrected"); });
            check("left-right-uses-old-longitudinal-channel",() -> { run(1,0,0); require(Sim.y< -1 && Math.abs(Sim.x)<1e-9,"right channel was not swapped"); });
            check("left-left-uses-opposite-longitudinal-channel",() -> { run(-1,0,0); require(Sim.y>1 && Math.abs(Sim.x)<1e-9,"left channel was not swapped"); });
            check("right-stick-clockwise",() -> { run(0,0,1); require(Sim.heading>1,"right turn direction wrong"); });
            check("right-stick-counterclockwise",() -> { run(0,0,-1); require(Sim.heading< -1,"left turn direction wrong"); });
            check("combined-input-power-limit",() -> { run(1,-1,1); require(Sim.maxAbsPower>0,"combined case did not drive"); });
            check("manual-metre-telemetry",() -> {
                run(0,-1,0);
                require(Sim.frames.stream().filter(f -> f.time()>=Sim.startAt).allMatch(f ->
                    f.values().containsKey("Field X (m)") && f.values().containsKey("Relative Y (m)") &&
                    !f.values().containsKey("Field X (cm)")),"manual telemetry has missing/wrong units");
            });
            check("STOP-before-start",() -> { Sim.stopAtTime=0.05; run(0,-1,0); require(Sim.maxAbsPower==0,"drove before START"); });
            check("manual-IMU-fault-stops",() -> { Sim.fault="imu-zero-timestamp"; run(0,-1,0); require(Sim.maxAbsPower>0,"fault case did not drive first"); });
        }
        System.out.println("CASES\t"+count);
    }
}
