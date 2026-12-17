import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.opmodes.Subcode;
import testsupport.Sim;
import java.lang.reflect.Field;

public class PedroIntegrationContractTest {
    static class Route extends Subcode {
        Route(){super(0,0,0);}
        @Override protected void runPath(){MOVE(90,15);Sim.routeDone();}
    }
    public static void main(String[] args)throws Exception {
        String origin=Follower.class.getProtectionDomain().getCodeSource().getLocation().toString();
        if(!origin.contains("core-2.0.5.jar"))throw new AssertionError("must execute actual Pedro jar, not a fake follower: "+origin);
        Sim.reset(0,0,0);Route route=new Route();boolean[] observed={false};
        Sim.onAdvance=()->{
            for(Field field:Subcode.class.getDeclaredFields())if(Follower.class.isAssignableFrom(field.getType())){
                try{field.setAccessible(true);Follower follower=(Follower)field.get(route);if(follower!=null&&follower.isBusy()&&follower.getCurrentPath()!=null)observed[0]=true;}
                catch(IllegalAccessException error){throw new AssertionError(error);}
            }
        };
        route.runOpMode();Sim.assertStopped();
        if(!observed[0])throw new AssertionError("MOVE never activated a real Pedro Follower path");
        if(Math.abs(Sim.x-15)>1.6||Math.abs(Sim.y)>0.01)throw new AssertionError("Pedro did not preserve field/cm MOVE contract");
        System.out.println("PASS\tactual-Pedro-Follower-executes-MOVE");System.out.println("CASES\t1");
    }
}
