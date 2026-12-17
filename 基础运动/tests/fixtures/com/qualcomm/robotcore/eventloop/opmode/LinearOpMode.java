package com.qualcomm.robotcore.eventloop.opmode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import testsupport.Sim;
public abstract class LinearOpMode {
    public HardwareMap hardwareMap = new HardwareMap();
    public com.qualcomm.robotcore.hardware.Gamepad gamepad1 = new com.qualcomm.robotcore.hardware.Gamepad();
    public com.qualcomm.robotcore.hardware.Gamepad gamepad2 = new com.qualcomm.robotcore.hardware.Gamepad();
    public Telemetry telemetry = new Telemetry();
    public abstract void runOpMode() throws InterruptedException;
    public final boolean isStarted() { Sim.guard(); return Sim.clock >= Sim.startAt; }
    public final boolean isStopRequested() { Sim.guard(); return Sim.stopped; }
    public final boolean opModeIsActive() { Sim.guard(); return Sim.clock >= Sim.startAt && !Sim.stopped; }
    public final boolean opModeInInit() { return !isStarted() && !isStopRequested(); }
    public final void waitForStart() throws InterruptedException { while (!isStarted() && !isStopRequested()) sleep(10); }
    public final void requestOpModeStop() { Sim.stopped=true; }
    public final void sleep(long millis) { Sim.advance(millis/1000.0); }
    public final void idle() { Sim.advance(0.001); }
}
