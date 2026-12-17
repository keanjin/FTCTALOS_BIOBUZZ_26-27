package com.qualcomm.hardware.limelightvision;
import java.util.*;
import testsupport.Sim;
import org.firstinspires.ftc.robotcore.external.navigation.*;
public class Limelight3A {
    public int pollHz, starts, stops, targetId=7;
    public double bearing=25, loseAfter=Double.POSITIVE_INFINITY;
    public boolean running, absentTag, invalid, nullResult, throwsRead, frozen, nanError, nanTimestamp;
    public long age;
    public double mountPitchDeg=45;
    public boolean missingPose;
    public Pose3D poseOverride;
    private LLResult frozenResult;
    public void setPollRateHz(int value) { pollHz=value; }
    public void start() { starts++; running=true; }
    public void stop() { stops++; running=false; }
    public boolean isRunning() { return running; }
    public LLResult getLatestResult() {
        if (throwsRead) throw new IllegalStateException("injected camera failure");
        if (nullResult) return null;
        if (frozen && frozenResult!=null) return frozenResult;
        LLResult result=new LLResult();
        result.valid=!invalid;
        result.age=age;
        result.timestamp=nanTimestamp ? Double.NaN : Math.floor((Sim.clock+1e-9)*50);
        List<LLResultTypes.FiducialResult> tags=new ArrayList<>();
        tags.add(new LLResultTypes.FiducialResult(999,-25));
        if (!absentTag && !(Sim.motionElapsed() >= loseAfter)) {
            double yaw=Math.toRadians(Sim.wrap(bearing-Sim.heading));
            double pitch=Math.toRadians(mountPitchDeg);
            // Synthetic fixed world tag: horizontal radius 2m, 2m above the lens.
            double right=2*Math.sin(yaw), forward=2*Math.cos(yaw), up=2;
            double down=forward*Math.sin(pitch)-up*Math.cos(pitch);
            double opticalForward=forward*Math.cos(pitch)+up*Math.sin(pitch);
            Position p=new Position(DistanceUnit.METER,nanError ? Double.NaN : right,down,opticalForward,0);
            Pose3D pose=poseOverride!=null ? poseOverride : new Pose3D(p,new YawPitchRollAngles(AngleUnit.DEGREES,0,0,0,0));
            if (missingPose) pose=new Pose3D(new Position(),new YawPitchRollAngles(AngleUnit.DEGREES,0,0,0,0));
            tags.add(new LLResultTypes.FiducialResult(targetId,Math.toDegrees(Math.atan2(p.x,p.z)),pose));
        }
        result.tags=tags;
        if (frozen) frozenResult=result;
        return result;
    }
}
