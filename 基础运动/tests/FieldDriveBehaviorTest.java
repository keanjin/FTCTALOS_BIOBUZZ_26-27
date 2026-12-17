import org.firstinspires.ftc.teamcode.opmodes.Subcode;
import testsupport.Sim;

public class FieldDriveBehaviorTest {
    static int count,failed;
    interface Body { void run() throws Exception; }
    static void require(boolean ok,String why){if(!ok)throw new AssertionError(why);}
    static void check(String name,Body body){
        count++;try{body.run();System.out.println("PASS\t"+name);}
        catch(Throwable t){failed++;System.out.println("FAIL\t"+name+"\t"+t);}
    }
    static class Route extends Subcode {
        final double forward,left,turn;
        Route(double h,double f,double l,double t){super(37,-29,h);forward=f;left=l;turn=t;}
        @Override protected void runPath(){
            for(int i=0;i<15;i++){driveManual(forward,left,turn);sleep(20);}
            Sim.routeDone();
        }
    }
    static double config(String name)throws Exception{var f=Subcode.class.getDeclaredField(name);f.setAccessible(true);return f.getDouble(null);}
    static void drive(double h,double f,double l,double t)throws Exception{
        Sim.reset(37,-29,h);new Route(h,f,l,t).runOpMode();Sim.assertStopped();
    }
    public static void main(String[] args){
        for(double h:new double[]{0,45,90,180,270,350,450,-90}){
            double[][] inputs={{1,0,0,1},{-1,0,0,-1},{0,-1,1,0},{0,1,-1,0}};
            for(int i=0;i<inputs.length;i++){
                double[] v=inputs[i];int direction=i;
                check("heading-"+h+"-field-direction-"+direction,()->{
                    drive(h,v[0],v[1],0);double dx=Sim.x-Sim.initialX,dy=Sim.y-Sim.initialY;
                    require(dx*v[2]+dy*v[3]>1,"wrong field direction");
                    require(Math.abs(dx*v[3]-dy*v[2])<1e-7,"translation followed car heading");
                    require(Math.abs(Sim.heading-h)<1e-7,"translation rotated chassis");
                });
            }
        }
        check("independent-translation-and-turn-limits",()->{
            var tf=Subcode.class.getDeclaredField("TRANSLATION_POWER");tf.setAccessible(true);
            var rf=Subcode.class.getDeclaredField("TURN_POWER");rf.setAccessible(true);
            double linear=tf.getDouble(null),angular=rf.getDouble(null);
            drive(0,1,0,0);require(Math.abs(Sim.maxAbsPower-linear)<1e-8,"linear limit not applied");
            drive(0,0,0,1);require(Math.abs(Sim.maxAbsPower-angular)<1e-8,"turn limit not independent");
        });
        check("diagonal-vector-respects-translation-limit",()->{
            drive(45,1,1,0);double vectorPower=Math.hypot(Sim.x-Sim.initialX,Sim.y-Sim.initialY)/(70*.3);
            require(Math.abs(vectorPower-config("TRANSLATION_POWER"))<1e-7,"diagonal exceeded vector power limit");
        });
        check("field-translation-while-turning",()->{
            drive(90,1,0,.7);require(Sim.y-Sim.initialY>1,"no field +Y motion");
            require(Math.abs(Sim.x-Sim.initialX)<.5,"field direction rotated with chassis");require(Sim.heading>91,"turn channel inactive");
            require(Sim.maxAbsPower<=config("MAX_POWER")+1e-8,"mixed commands exceeded wheel safety cap");
        });
        check("after-turn-stick-forward-is-still-field-plus-Y",()->{
            Sim.reset(37,-29,0);
            new Route(0,0,0,0){@Override protected void runPath(){
                TURN(90);double bx=Sim.x,by=Sim.y;for(int i=0;i<15;i++){driveManual(1,0,0);sleep(20);}
                require(Math.abs(Sim.x-bx)<1e-7&&Sim.y-by>1,"post-turn manual frame wrong");Sim.routeDone();
            }}.runOpMode();Sim.assertStopped();
        });
        check("MOVE-uses-translation-limit",()->{
            Sim.reset(0,0,0);new Subcode(0,0,0){@Override protected void runPath(){MOVE(0,30);Sim.routeDone();}}.runOpMode();Sim.assertStopped();
            require(Math.abs(Sim.y-30)<5.1,"MOVE did not finish");require(Sim.maxAbsPower<=config("TRANSLATION_POWER")+config("TURN_POWER")+1e-8,"MOVE exceeded translation plus heading-correction limits");
        });
        check("TURN-uses-independent-turn-limit",()->{
            Sim.reset(0,0,0);new Subcode(0,0,0){@Override protected void runPath(){TURN(90);Sim.routeDone();}}.runOpMode();Sim.assertStopped();
            require(Math.abs(Sim.heading-90)<1.6,"TURN did not finish");require(Sim.maxAbsPower<=config("TURN_POWER")+1e-8,"TURN ignored turn limit");
        });
        check("voltage-compensation-scales-drive-at-10V",()->{
            Sim.reset(37,-29,0);Sim.batteryVolts=10;
            new Route(0,0,0,1).runOpMode();Sim.assertStopped();
            double expected=Math.min(config("TURN_POWER")*1.2,config("MAX_POWER"));
            require(Math.abs(Sim.maxAbsPower-expected)<1e-6,"drive not compensated: "+Sim.maxAbsPower);
        });
        check("voltage-compensation-scales-uncapped-command-at-10V",()->{
            Sim.reset(37,-29,0);Sim.batteryVolts=10;
            new Route(0,0,0,0.5).runOpMode();Sim.assertStopped();
            double expected=config("TURN_POWER")*0.5*1.2;
            require(expected<=config("MAX_POWER")+1e-9,"test command must stay below the wheel cap");
            require(Math.abs(Sim.maxAbsPower-expected)<1e-6,"uncapped drive not compensated: "+Sim.maxAbsPower);
        });
        System.out.println("CASES\t"+count);if(failed>0)throw new AssertionError(failed+" failed");
    }
}
