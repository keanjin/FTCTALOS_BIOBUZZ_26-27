import testsupport.Sim;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.*;

public final class FixtureSelfTest {
    private static void near(double actual, double expected) {
        if (Math.abs(actual-expected)>1e-8) throw new AssertionError(actual+" != "+expected);
    }
    private static void setup(double heading) {
        Sim.reset(37,-29,heading); Sim.startAt=0;
        Sim.rf.setDirection(DcMotor.Direction.REVERSE);
        Sim.rb.setDirection(DcMotor.Direction.REVERSE);
    }
    private static void power(double lf,double lb,double rf,double rb) {
        Sim.lf.setPower(lf); Sim.lb.setPower(lb); Sim.rf.setPower(rf); Sim.rb.setPower(rb);
    }
    public static void main(String[] args) {
        setup(0); ElapsedTime timer=new ElapsedTime();
        power(-0.5,-0.5,-0.5,-0.5); Sim.advance(1);
        near(Sim.x,37); near(Sim.y,6); near(Sim.localForward,35); near(timer.seconds(),1);
        setup(90); power(-0.5,-0.5,-0.5,-0.5); Sim.advance(1);
        near(Sim.x,72); near(Sim.y,-29); near(Sim.localForward,35);
        setup(0); power(0.5,-0.5,-0.5,0.5); Sim.advance(1);
        near(Sim.x,2); near(Sim.y,-29); near(Sim.localLeft,35);
        setup(45); power(-0.5,-0.5,0.5,0.5); Sim.advance(0.9);
        near(Sim.heading,135); near(Sim.x,37); near(Sim.y,-29);
        Sim.odo.setPosition(new Pose2D(DistanceUnit.CM,0,0,AngleUnit.DEGREES,0));
        Sim.odo.update(); near(Sim.odo.getHeading(AngleUnit.DEGREES),0);
        near(Sim.odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES),-100);
        Sim.imu.resetYaw(); near(Sim.imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES),0);
        Sim.heading+=30; near(Sim.imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES),-30);
        setup(0); Telemetry telemetry=new Telemetry(); telemetry.addData("one",1); telemetry.update(); telemetry.update();
        if (!Sim.frames.get(0).values().containsKey("one") || !Sim.frames.get(1).values().isEmpty())
            throw new AssertionError("telemetry autoClear not modeled");
        Sim.fault="x"; Sim.faultAt=-1;
        if (!Double.isNaN(Sim.odo.getPosX(DistanceUnit.CM))) throw new AssertionError("fault injection failed");
        System.out.println("fixture self-check passed");
    }
}
