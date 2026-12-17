package com.qualcomm.robotcore.util;
import testsupport.Sim;
public class ElapsedTime {
    private double start=Sim.clock;
    public void reset() { start=Sim.clock; }
    public double seconds() { return Sim.clock-start; }
    public double milliseconds() { return seconds()*1000; }
}
