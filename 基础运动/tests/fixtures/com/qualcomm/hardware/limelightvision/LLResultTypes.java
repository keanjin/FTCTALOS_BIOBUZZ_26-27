package com.qualcomm.hardware.limelightvision;
public class LLResultTypes {
    public static class FiducialResult {
        private final int id;
        private final double tx;
        private final org.firstinspires.ftc.robotcore.external.navigation.Pose3D pose;
        public FiducialResult(int id,double tx) { this(id,tx,null); }
        public FiducialResult(int id,double tx,org.firstinspires.ftc.robotcore.external.navigation.Pose3D pose) { this.id=id; this.tx=tx; this.pose=pose; }
        public org.firstinspires.ftc.robotcore.external.navigation.Pose3D getTargetPoseCameraSpace() { return pose; }
        public int getFiducialId() { return id; }
        public double getTargetXDegreesNoCrosshair() { return tx; }
        public double getTargetXDegrees() { return tx+6; }
    }
}
