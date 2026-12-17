package com.qualcomm.robotcore.hardware;

import testsupport.Sim;

public class Servo {
    public enum Direction { FORWARD, REVERSE }
    public Direction direction=Direction.FORWARD;
    public double position=Double.NaN;
    public int writes,directionWrites;
    public boolean failWrite;
    public void setDirection(Direction value) { direction=value; directionWrites++; }
    public void setPosition(double value) {
        if (!Double.isFinite(value) || value<0 || value>1) throw new AssertionError("invalid servo position");
        if (Sim.clock<Sim.startAt || Sim.stopped) throw new AssertionError("servo moved outside active lifecycle");
        if (failWrite) throw new IllegalStateException("injected door servo write failure");
        position=value; writes++;
    }
    public double getPosition() { return position; }
}
