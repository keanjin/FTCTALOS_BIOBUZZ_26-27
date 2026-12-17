import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.teamcode.opmodes.Subcode;
import org.firstinspires.ftc.teamcode.opmodes.test;
import testsupport.Sim;

/** Command-channel regression at the actual user start, not a physical wheel-calibration model. */
public class ManualBindingActualStartTest {
    static int count,failed;
    static double start(String name) throws Exception {
        var field=test.class.getDeclaredField(name); field.setAccessible(true); return field.getDouble(null);
    }
    static void setup() throws Exception {
        Sim.reset(start("START_X_CM"),start("START_Y_CM"),start("START_HEADING_DEG"));
        Sim.stopAtTime=.5;
        Sim.devices.put("intake",new DcMotor()); Sim.devices.put("intake2",new DcMotor());
    }
    static double[] powers() { return new double[]{Sim.lf.getPower(),Sim.lb.getPower(),Sim.rf.getPower(),Sim.rb.getPower()}; }
    static double[] actual(float x,float y,float turn) throws Exception {
        setup(); double[][] captured={null};
        test op=new test(); op.gamepad1.left_stick_x=x; op.gamepad1.left_stick_y=y; op.gamepad1.right_stick_x=turn;
        Sim.onAdvance=() -> { if(captured[0]==null && Sim.motorsPowered()) captured[0]=powers(); };
        op.runOpMode(); Sim.assertStopped();
        if(captured[0]==null) throw new AssertionError("actual user test never issued a drive command");
        return captured[0];
    }
    static double[] reference(double forward,double left,double turn) throws Exception {
        setup(); double[][] captured={null};
        new Subcode(start("START_X_CM"),start("START_Y_CM"),start("START_HEADING_DEG")) {
            @Override protected void runPath() {
                driveManual(forward,left,turn); captured[0]=powers(); Sim.routeDone();
            }
        }.runOpMode();
        Sim.assertStopped(); return captured[0];
    }
    static void check(String name,float x,float y,float turn,double forward,double left) {
        count++;
        try {
            double[] got=actual(x,y,turn),want=reference(forward,left,turn);
            for(int i=0;i<4;i++) if(Math.abs(got[i]-want[i])>1e-7) throw new AssertionError("wheel "+i+" channel mismatch");
            System.out.println("PASS\t"+name);
        } catch(Throwable error) { failed++; System.out.println("FAIL\t"+name+"\t"+error); }
    }
    public static void main(String[] args) throws Exception {
        System.out.println("ACTUAL_START\t"+start("START_X_CM")+"\t"+start("START_Y_CM")+"\t"+start("START_HEADING_DEG"));
        check("actual-start-forward-sign-corrected",0,-1,0,0,-1);
        check("actual-start-right-channel-swap",1,0,0,-1,0);
        check("actual-start-right-stick-turn-unchanged",0,0,1,0,0);
        check("actual-start-diagonal-plus-turn",.4f,-.6f,.3f,-(double).4f,-(double).6f);
        System.out.println("CASES\t"+count);
        if(failed>0) throw new AssertionError(failed+" failed");
    }
}
