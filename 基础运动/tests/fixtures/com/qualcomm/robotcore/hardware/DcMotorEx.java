package com.qualcomm.robotcore.hardware;
import java.util.*;
import testsupport.Sim;
public class DcMotorEx extends DcMotor {
    public double forcedVelocity=Double.NaN;
    public boolean stalled, reversedEncoder, invalidVelocity, failRead, failWrite;
    public int positiveCommands;
    public final List<double[]> commands=new ArrayList<>(); // time, power；不伪造速度命令。
    private double power, rpm, lastTime=Sim.clock;
    public void setVelocityPIDFCoefficients(double p,double i,double d,double f) {
        throw new AssertionError("software PID must not configure the Hub velocity loop");
    }
    public void setVelocity(double ticks) {
        throw new AssertionError("software PID must use setPower, never setVelocity");
    }
    private void advanceMotor() {
        double dt=Sim.clock-lastTime;
        if (dt<0) throw new AssertionError("motor clock moved backwards");
        // 独立的一阶合成电机，不读取Shooter目标：空载6000RPM，时间常数0.15s。
        rpm=stalled ? 0 : power*6000+(rpm-power*6000)*Math.exp(-dt/.15);
        lastTime=Sim.clock;
    }
    @Override public void setPower(double value) {
        if (!Double.isFinite(value) || value<0 || value>1) throw new AssertionError("invalid flywheel power");
        if (value==0 && failZeroPower) throw new IllegalStateException("injected flywheel stop failure");
        if (value>0) {
            if (failWrite) throw new IllegalStateException("injected flywheel write failure");
            if (mode!=RunMode.RUN_WITHOUT_ENCODER) throw new AssertionError("Hub velocity loop must be disabled");
            if (Sim.odo!=null && Sim.odo.badReadActive) throw new AssertionError("flywheel commanded on bad Pinpoint data");
            if (Sim.clock<Sim.startAt || Sim.stopped) throw new AssertionError("shooter commanded outside active lifecycle");
            positiveCommands++;
        }
        advanceMotor();
        power=value;
        commands.add(new double[]{Sim.clock,value});
    }
    @Override public double getPower() { return power; }
    public double getVelocity() {
        if (failRead) throw new IllegalStateException("injected encoder read failure");
        if (invalidVelocity) return Double.NaN;
        if (!Double.isNaN(forcedVelocity)) return forcedVelocity;
        advanceMotor();
        return (reversedEncoder ? rpm : -rpm)*28/60;
    }
}
