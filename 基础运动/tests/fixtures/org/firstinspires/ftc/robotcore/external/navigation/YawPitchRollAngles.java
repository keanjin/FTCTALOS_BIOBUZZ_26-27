package org.firstinspires.ftc.robotcore.external.navigation;
public class YawPitchRollAngles {
    private final double yaw, pitch, roll;
    private final long acquisitionTime;
    public YawPitchRollAngles(AngleUnit unit, double yaw, double pitch, double roll, long time) {
        this.yaw = unit == AngleUnit.DEGREES ? yaw : Math.toDegrees(yaw);
        this.pitch = unit == AngleUnit.DEGREES ? pitch : Math.toDegrees(pitch);
        this.roll = unit == AngleUnit.DEGREES ? roll : Math.toDegrees(roll);
        acquisitionTime = time;
    }
    public double getYaw(AngleUnit unit) { return unit.fromDegrees(yaw); }
    public double getPitch(AngleUnit unit) { return unit.fromDegrees(pitch); }
    public double getRoll(AngleUnit unit) { return unit.fromDegrees(roll); }
    public long getAcquisitionTime() { return acquisitionTime; }
}
