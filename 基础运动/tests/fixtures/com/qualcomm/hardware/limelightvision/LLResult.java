package com.qualcomm.hardware.limelightvision;
import java.util.List;
public class LLResult {
    public boolean valid=true;
    public long age;
    public double timestamp;
    public List<LLResultTypes.FiducialResult> tags;
    public boolean isValid() { return valid; }
    public long getStaleness() { return age; }
    public double getTimestamp() { return timestamp; }
    public List<LLResultTypes.FiducialResult> getFiducialResults() { return tags; }
    public double getTx() { throw new AssertionError("global primary-target tx must not be used for a chosen tag ID"); }
}
