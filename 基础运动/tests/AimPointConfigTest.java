import org.firstinspires.ftc.robotcore.external.navigation.*;
import testsupport.Sim;

public final class AimPointConfigTest extends AimPointBehaviorTest {
    public static void main(String[] args) {
        String mode=args[0];
        check(mode+"-geometry",() -> {
            if (mode.equals("pitch0") || mode.equals("pitch90") || mode.equals("pitch-minus45")) {
                camera.poseOverride=pose(DistanceUnit.METER,1,2,3,0,0,0);
                live();
                near(number("LL Slant Distance (m)"),Math.sqrt(14),0.001,"pitch must not change spatial norm");
                double expected=mode.equals("pitch0") ? Math.sqrt(10) : mode.equals("pitch90") ? Math.sqrt(5) : Math.sqrt(1.5);
                near(number("LL Horizontal Distance (m)"),expected,0.001,"adjustable mounting pitch");
            } else if (mode.startsWith("z-")) {
                double roll=mode.contains("roll90")?90:mode.contains("roll180")?180:0;
                double pitch=mode.equals("z-pitch90")?90:0;
                double yaw=mode.contains("yaw90")?90:0;
                camera.poseOverride=pose(DistanceUnit.METER,0,0,2,roll,pitch,yaw);
                live(); require(flag("LL 3D Valid"),"normal offset invalid");
                if(mode.equals("z-forward")) {
                    near(number("LL Slant Distance (m)"),2.2,.001,"normal depth");
                    near(number("LL Horizontal Distance (m)"),2.2/Math.sqrt(2),.001,"normal projected range");
                } else if(mode.equals("z-roll90")) {
                    near(number("LL Slant Distance (m)"),Math.sqrt(4.04),.001,"rolled normal norm");
                    near(number("LL Horizontal Distance (m)"),1.8/Math.sqrt(2),.001,"rolled normal direction");
                } else if(mode.equals("z-roll180")) {
                    near(number("LL Slant Distance (m)"),1.8,.001,"opposite normal sign");
                } else {
                    near(number("LL Aim Error (deg)"),Math.toDegrees(Math.atan2(.2,2)),.001,"normal rotation order");
                    near(number("LL Horizontal Distance (m)"),Math.sqrt(2.04),.001,"normal horizontal vector");
                }
            } else if (mode.equals("invalid-z")) {
                live(); require(flag("LL Target Seen")&&!flag("LL 3D Valid"),"NaN normal offset accepted");
            } else if (mode.equals("invalid-pitch")) {
                live(); require(flag("LL Target Seen") && !flag("LL 3D Valid"),"bad installation angle accepted");
            } else {
                double roll=0,pitch=0,yaw=0;
                if (mode.equals("x-right-yaw90")) yaw=90;
                if (mode.equals("x-right-pitch90")) pitch=90;
                if (mode.equals("y-up-roll90")) roll=90;
                if (mode.equals("y-up-upright-tag")) roll=-45;
                camera.poseOverride=pose(DistanceUnit.METER,0,0,2,roll,pitch,yaw);
                live(); require(flag("LL Target Seen") && flag("LL 3D Valid"),"offset point not valid");
                if (mode.equals("x-right") || mode.equals("x-left")) {
                    double sign=mode.equals("x-right") ? 1 : -1;
                    near(number("LL Aim Error (deg)"),sign*Math.toDegrees(Math.atan2(0.2,2)),0.001,"cm offset converted into angular error");
                    near(number("LL Slant Distance (m)"),Math.sqrt(4.04),0.001,"offset slant");
                    near(number("LL Horizontal Distance (m)"),Math.sqrt(2.04),0.001,"offset horizontal");
                } else if (mode.equals("y-up")) {
                    near(number("LL Slant Distance (m)"),Math.sqrt(4.04),0.001,"up offset spatial norm");
                    near(number("LL Horizontal Distance (m)"),1.8/Math.sqrt(2),0.001,"user Y up maps to negative target Y");
                } else if (mode.equals("x-right-yaw90")) {
                    near(number("LL Aim Error (deg)"),0,1e-4,"90-degree target yaw rotates local X into camera Y");
                    near(number("LL Horizontal Distance (m)"),2.2/Math.sqrt(2),0.001,"yaw-rotated physical point");
                } else if (mode.equals("x-right-pitch90") || mode.equals("y-up-roll90")) {
                    near(number("LL Slant Distance (m)"),1.8,0.001,"offset rotation into optical depth");
                    near(number("LL Horizontal Distance (m)"),1.8/Math.sqrt(2),0.001,"rotated optical depth projection");
                } else if (mode.equals("y-up-upright-tag")) {
                    near(number("LL Horizontal Distance (m)"),Math.sqrt(2),0.001,"vertical physical offset must not change horizontal range");
                    near(number("LL Slant Distance (m)"),Math.sqrt(2+Math.pow(Math.sqrt(2)+0.2,2)),0.001,"vertical physical offset changes spatial norm");
                } else throw new AssertionError("unknown test mode "+mode);
            }
        });
        if (mode.equals("x-right") || mode.equals("x-left")) {
            check(mode+"-drives-offset-correct-direction",() -> {
                camera.poseOverride=pose(DistanceUnit.METER,0,0,2,0,0,0);
                Sim.stopAtMotion=0.03;
                boolean[] returned={false};
                new LiveRoute() {
                    @Override protected void runPath() {
                        TURN_Target(7); returned[0]=true; Sim.routeDone();
                    }
                }.runOpMode();
                Sim.assertStopped();
                require(!returned[0],"centred tag with nonzero physical X offset must still turn");
                require(mode.equals("x-right") ? Sim.heading>0 : Sim.heading<0,"offset steering direction wrong");
            });
        }
        System.out.println("CASES\t"+count);
    }
}
