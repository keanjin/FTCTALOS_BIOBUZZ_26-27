package com.qualcomm.robotcore.hardware;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import testsupport.Sim;
public class IMU {
    public static class Parameters {
        public final RevHubOrientationOnRobot orientationOnRobot;
        public Parameters(RevHubOrientationOnRobot orientation) { orientationOnRobot = orientation; }
    }
    public Parameters parameters;
    public boolean failFirstStartRead;
    private boolean readAtStart;
    private double zero;
    public boolean initialize(Parameters value) { parameters = value; return true; }
    public void resetYaw() { zero = Sim.hubYawBase - (Sim.heading - Sim.initialHeading); }
    public YawPitchRollAngles getRobotYawPitchRollAngles() {
        Sim.imuReadTimes.add(Sim.clock);
        double yaw = Sim.hubYawBase - (Sim.heading - Sim.initialHeading) - zero;
        boolean failedSample = Sim.bad("imu-zero-timestamp")
                || (failFirstStartRead && Sim.clock >= Sim.startAt && !readAtStart);
        if (Sim.clock >= Sim.startAt) readAtStart = true;
        return new YawPitchRollAngles(org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES,
                failedSample ? 0 : Sim.bad("imu") ? Double.NaN : Sim.wrap(yaw), 0, 0,
                failedSample ? 0 : 1 + (long) (Sim.clock * 1e9));
    }
}
