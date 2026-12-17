package testsupport;

import java.util.*;
import com.qualcomm.robotcore.hardware.*;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

public final class Sim {
    public record Frame(double time, Map<String,Object> values, boolean afterRoute) { }
    public static final Map<String,Object> devices = new LinkedHashMap<>();
    public static final List<Frame> frames = new ArrayList<>();
    public static final List<Double> imuReadTimes = new ArrayList<>();
    public static DcMotor lf, lb, rf, rb;
    public static GoBildaPinpointDriver odo;
    public static IMU imu;
    public static double clock, x, y, heading, initialX, initialY, initialHeading;
    public static double localForward, localLeft, localVelocityX, localVelocityY, angularVelocity, hubYawBase;
    public static double batteryVolts = 12.0;
    public static double startAt, readyAt, firstPowerAt, routeEndedAt, stopAtMotion, faultAt, stopAtTime;
    public static double maxHeadingDeparture, maxAbsPower, maxPowerAfterAction;
    public static boolean stopped, routeFinished, neverReady, freeze, watchdogStop;
    public static boolean poweredBeforeStart, poweredAfterStop, poweredAfterFault, poweredDuringBadRead;
    public static boolean resetWhilePowered, prematureSetPosition, localZeroCorrect;
    public static String fault;
    private static int guardCount;
    public static Runnable onAdvance;

    public static void reset(double sx, double sy, double h) {
        onAdvance=null;
        com.qualcomm.robotcore.util.RobotLog.clearGlobalErrorMsg();
        clock=0; x=initialX=sx; y=initialY=sy; heading=initialHeading=h;
        localForward=localLeft=localVelocityX=localVelocityY=angularVelocity=0;
        batteryVolts=12.0;
        hubYawBase=173; startAt=0.2; readyAt=0.06; firstPowerAt=Double.NaN;
        routeEndedAt=Double.NaN; stopAtMotion=Double.POSITIVE_INFINITY; stopAtTime=Double.POSITIVE_INFINITY; faultAt=0.18;
        maxHeadingDeparture=maxAbsPower=maxPowerAfterAction=0;
        stopped=routeFinished=neverReady=freeze=watchdogStop=false;
        poweredBeforeStart=poweredAfterStop=poweredAfterFault=poweredDuringBadRead=false;
        resetWhilePowered=prematureSetPosition=false; localZeroCorrect=true;
        fault=""; guardCount=0; frames.clear(); imuReadTimes.clear(); devices.clear();
        lf=new DcMotor(); lb=new DcMotor(); rf=new DcMotor(); rb=new DcMotor();
        odo=new GoBildaPinpointDriver(); imu=new IMU();
        devices.put("leftfront",lf); devices.put("leftback",lb);
        devices.put("rightfront",rf); devices.put("rightback",rb);
        devices.put("odo",odo); devices.put("imu",imu);
    }
    public static double wrap(double value) { return ((value+180)%360+360)%360-180; }
    public static double motionElapsed() { return Double.isNaN(firstPowerAt) ? -1 : clock-firstPowerAt; }
    public static boolean bad(String reading) {
        return fault.equals(reading) && (faultAt < 0 || motionElapsed() >= faultAt);
    }
    public static boolean motorsPowered() {
        return Math.abs(lf.getPower())+Math.abs(lb.getPower())+Math.abs(rf.getPower())+Math.abs(rb.getPower()) > 1e-10;
    }
    public static void onPower(double power) {
        if (!Double.isFinite(power) || Math.abs(power)>1.0000001) throw new AssertionError("invalid motor power " + power);
        maxAbsPower=Math.max(maxAbsPower,Math.abs(power));
        if (Math.abs(power) <= 1e-10) return;
        poweredDuringBadRead |= odo != null && odo.badReadActive;
        poweredBeforeStart |= clock < startAt;
        poweredAfterStop |= stopped;
        poweredAfterFault |= !fault.isEmpty() && (faultAt < 0 || motionElapsed() >= faultAt);
        if (Double.isNaN(firstPowerAt)) firstPowerAt=clock;
    }
    public static void guard() {
        if (++guardCount>2000000) throw new AssertionError("busy loop without simulated time progression");
    }
    public static void advance(double seconds) {
        guard();
        if (seconds<0 || !Double.isFinite(seconds)) throw new AssertionError("invalid sleep");
        // Right motor mounts are mirrored; SDK REVERSE must cancel that mirror.
        double a=lf.applied(), b=lb.applied(), c=-rf.applied(), d=-rb.applied();
        double forward=-(a+b+c+d)/4.0;
        double left=(a-b-c+d)/4.0;
        double clockwise=-(a+b-c-d)/4.0;
        double dt=seconds;
        angularVelocity=clockwise*200;
        double mid=Math.toRadians(heading+angularVelocity*dt/2);
        // Independent body-velocity integration, not the controller's field-to-body transform.
        x += (forward*Math.sin(mid)-left*Math.cos(mid))*70*dt;
        y += (forward*Math.cos(mid)+left*Math.sin(mid))*70*dt;
        double localYaw=Math.toRadians(heading-initialHeading+angularVelocity*dt/2);
        localForward += (forward*Math.cos(localYaw)+left*Math.sin(localYaw))*70*dt;
        localLeft += (-forward*Math.sin(localYaw)+left*Math.cos(localYaw))*70*dt;
        localVelocityX=(forward*Math.cos(localYaw)+left*Math.sin(localYaw))*70;
        localVelocityY=(-forward*Math.sin(localYaw)+left*Math.cos(localYaw))*70;
        heading += angularVelocity*dt;
        maxHeadingDeparture=Math.max(maxHeadingDeparture,Math.abs(heading-initialHeading));
        clock += dt;
        if (onAdvance!=null) onAdvance.run();
        if (motionElapsed() >= stopAtMotion || clock >= stopAtTime) stopped=true;
        if (routeFinished && clock-routeEndedAt >= 0.14) stopped=true;
        if (clock>120) { stopped=true; watchdogStop=true; }
    }
    public static void routeDone() { routeFinished=true; routeEndedAt=clock; }
    public static void assertStopped() {
        if (motorsPowered()) throw new AssertionError("motors not zero on return");
        if (poweredBeforeStart) throw new AssertionError("powered before START");
        if (poweredDuringBadRead) throw new AssertionError("new nonzero command using bad Pinpoint data");
        if (poweredAfterStop) throw new AssertionError("new nonzero command after STOP");
        if (poweredAfterFault) throw new AssertionError("new nonzero command after injected sensor fault");
        if (watchdogStop) throw new AssertionError("only test watchdog stopped the OpMode");
    }
}
