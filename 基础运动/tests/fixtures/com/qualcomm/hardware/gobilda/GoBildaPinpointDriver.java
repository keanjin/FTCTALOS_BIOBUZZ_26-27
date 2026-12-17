package com.qualcomm.hardware.gobilda;
import org.firstinspires.ftc.robotcore.external.navigation.*;
import testsupport.Sim;
public class GoBildaPinpointDriver {
    public enum DeviceStatus { NOT_READY, READY, CALIBRATING, FAULT_NO_PODS_DETECTED, FAULT_X_POD_NOT_DETECTED, FAULT_Y_POD_NOT_DETECTED, FAULT_IMU_RUNAWAY, FAULT_BAD_READ }
    public enum EncoderDirection { FORWARD, REVERSED }
    public enum GoBildaOdometryPods { goBILDA_SWINGARM_POD, goBILDA_4_BAR_POD }
    public double xOffsetMm, yOffsetMm, resolution;
    public EncoderDirection xDirection, yDirection;
    public int updateCount, resetCount, setCount;
    public int badReadsRemaining, badReadFrames, badReadPoseAccesses;
    public boolean badReadActive;
    public double resetTime = -1, setTime = -1;
    private double baseX, baseY, baseHeading, setX, setY, setHeading;
    private double x, y, heading, velocity;
    public void setOffsets(double x, double y, DistanceUnit unit) { xOffsetMm=x * unit.mm; yOffsetMm=y * unit.mm; }
    public void setEncoderResolution(double value, DistanceUnit unit) { resolution=value / unit.mm; }
    public void setEncoderResolution(GoBildaOdometryPods value) { resolution=Double.NaN; }
    public void setEncoderDirections(EncoderDirection x, EncoderDirection y) { xDirection=x; yDirection=y; }
    public void resetPosAndIMU() {
        resetCount++; resetTime=Sim.clock; Sim.resetWhilePowered |= Sim.motorsPowered();
        baseX=Sim.localForward; baseY=Sim.localLeft; baseHeading=Sim.heading;
    }
    public void setPosition(Pose2D value) {
        setCount++; setTime=Sim.clock;
        if (Sim.clock < Sim.startAt) Sim.prematureSetPosition=true;
        baseX=Sim.localForward; baseY=Sim.localLeft; baseHeading=Sim.heading;
        setX=value.getX(DistanceUnit.CM); setY=value.getY(DistanceUnit.CM);
        setHeading=value.getHeading(AngleUnit.DEGREES);
        Sim.localZeroCorrect &= Math.abs(setX)+Math.abs(setY)+Math.abs(setHeading) < 1e-9;
    }
    public void update() {
        updateCount++;
        if (Sim.bad("exception")) throw new IllegalStateException("injected I2C update failure");
        badReadActive=badReadsRemaining>0;
        if (badReadActive) { badReadsRemaining--; badReadFrames++; return; }
        if (Sim.freeze && Sim.motionElapsed() >= 0.08) return;
        x=Sim.localForward-baseX+setX; y=Sim.localLeft-baseY+setY;
        heading=-(Sim.heading-baseHeading)+setHeading; velocity=-Sim.angularVelocity;
    }
    public DeviceStatus getDeviceStatus() {
        if (badReadActive) return DeviceStatus.FAULT_BAD_READ;
        if (Sim.neverReady) return DeviceStatus.CALIBRATING;
        if (Sim.bad("status")) return DeviceStatus.FAULT_IMU_RUNAWAY;
        return Sim.clock < Sim.readyAt ? DeviceStatus.CALIBRATING : DeviceStatus.READY;
    }
    public double getPosX(DistanceUnit unit) { if (badReadActive) badReadPoseAccesses++; return Sim.bad("x") ? Double.NaN : unit.fromMm(x * 10); }
    public double getPosY(DistanceUnit unit) { if (badReadActive) badReadPoseAccesses++; return Sim.bad("y") ? Double.POSITIVE_INFINITY : unit.fromMm(y * 10); }
    public double getHeading(AngleUnit unit) { if (badReadActive) badReadPoseAccesses++; return unit.fromDegrees(Sim.bad("heading") ? Double.NaN : Sim.wrap(heading)); }
    public double getVelX(DistanceUnit unit) { return unit.fromMm(Sim.localVelocityX * 10); }
    public double getVelY(DistanceUnit unit) { return unit.fromMm(Sim.localVelocityY * 10); }
    public double getHeadingVelocity(UnnormalizedAngleUnit unit) { if (badReadActive) badReadPoseAccesses++; return unit.fromDegrees(Sim.bad("velocity") ? Double.NaN : velocity); }
    public Pose2D getPosition() { return new Pose2D(DistanceUnit.CM, getPosX(DistanceUnit.CM), getPosY(DistanceUnit.CM), AngleUnit.DEGREES, getHeading(AngleUnit.DEGREES)); }
}
