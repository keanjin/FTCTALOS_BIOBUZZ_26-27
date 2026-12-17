package com.qualcomm.robotcore.hardware;
import testsupport.Sim;
public class DcMotor implements DcMotorSimple {
    public enum ZeroPowerBehavior { BRAKE, FLOAT, UNKNOWN }
    public enum RunMode { RUN_WITHOUT_ENCODER, RUN_USING_ENCODER, STOP_AND_RESET_ENCODER, RUN_TO_POSITION }
    private Direction direction = Direction.FORWARD;
    private double power;
    public ZeroPowerBehavior zeroPowerBehavior;
    public RunMode mode;
    public boolean failZeroPower;
    public void setDirection(Direction value) { direction = value; }
    public Direction getDirection() { return direction; }
    public void setPower(double value) {
        if (value == 0 && failZeroPower) throw new IllegalStateException("injected motor stop failure");
        Sim.onPower(value); power = value;
    }
    public double getPower() { return power; }
    public void setZeroPowerBehavior(ZeroPowerBehavior value) { zeroPowerBehavior = value; }
    public void setMode(RunMode value) { mode = value; }
    public double applied() { return power * (direction == Direction.REVERSE ? -1 : 1); }
}
