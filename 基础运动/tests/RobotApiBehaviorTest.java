import org.firstinspires.ftc.teamcode.opmodes.Subcode;
import com.qualcomm.robotcore.hardware.*;
import testsupport.Sim;

public class RobotApiBehaviorTest {
    static class Collector extends DcMotor {
        double value;boolean failStop,failPositive;int positive,stops;
        @Override public void setPower(double v){if(v==0){stops++;if(failStop)throw new IllegalStateException("injected intake stop failure");}if(v!=0){if(failPositive)throw new IllegalStateException("injected intake write failure");positive++;}if(!Double.isFinite(v)||Math.abs(v)>1)throw new AssertionError("invalid collector power");if(v!=0&&(Sim.clock<Sim.startAt||Sim.stopped))throw new AssertionError("collector outside active lifecycle");value=v;}
        @Override public double getPower(){return value;}
    }
    static void require(boolean v,String why){if(!v)throw new AssertionError(why);}
    interface Body { void run() throws Exception; }
    interface Action { void run(Subcode op) throws InterruptedException; }
    static int count,failed;
    static DcMotorEx wheel;
    static Collector intake,intake1;
    static double standbyRpm;
    static double targetRpm(){
        return Sim.frames.stream().filter(f->f.values().get("Shooter Target RPM") instanceof Number)
                .reduce((first,last)->last).map(f->((Number)f.values().get("Shooter Target RPM")).doubleValue()).orElseThrow();
    }
    static void check(String name,Body body){
        count++;Sim.reset(0,0,0);wheel=new DcMotorEx();intake=new Collector();intake1=new Collector();
        Sim.devices.put("shooter",wheel);Sim.devices.put("intake",intake);Sim.devices.put("intake2",intake1);
        try{body.run();System.out.println("PASS\t"+name);}catch(Throwable t){failed++;System.out.println("FAIL\t"+name+"\t"+t);}
    }
    static Subcode route(Action body){return new Subcode(0,0,0){@Override protected void runPath()throws InterruptedException{body.run(this);Sim.routeDone();}};}
    static void run(Action body)throws Exception{route(body).runOpMode();Sim.assertStopped();require(intake.value==0&&intake1.value==0&&wheel.getPower()==0,"outputs not stopped");}
    static void safetyTests(){
        check("public-start-idempotent",()->run(op->{op.Shooter();op.Shooter();require(wheel.getPower()>0,"second call toggled off");}));
        check("intake-full-power-independent-of-chassis",()->run(op->{op.Intake(1,-1);require(intake.value==1&&intake1.value==-1,"intake was chassis capped");}));
        check("intake-stays-running-through-MOVE",()->run(op->{op.Intake(.4,-.6);op.Shooter();op.MOVE(0,10);require(intake.value==.4&&intake1.value==-.6&&Math.abs(targetRpm()-standbyRpm)<1e-8&&wheel.getPower()>0,"motion interrupted mechanism");}));
        check("unused-hardware-remains-uninitialized",()->{run(op->{});require(wheel.commands.isEmpty()&&intake.stops==0&&intake1.stops==0,"unused devices touched");});
        check("partial-intake-init-failure-leaves-no-active-side",()->{Sim.devices.remove("intake2");boolean[] continued={false};run(op->{op.Intake(.5,.5);continued[0]=true;});require(!continued[0]&&intake.positive==0,"partial initialization");});
        for(double bad:new double[]{Double.NaN,Double.POSITIVE_INFINITY,1.1,-1.1})for(int index=0;index<2;index++){
            int arg=index;check("invalid-power-"+arg+"-"+bad,()->{boolean[] continued={false};run(op->{op.Intake(.4,-.6);op.Shooter();op.Intake(arg==0?bad:0,arg==1?bad:0);continued[0]=true;});require(!continued[0],"invalid argument continued");});
        }
        check("second-intake-write-failure-stops-first-and-flywheel",()->{intake1.failPositive=true;boolean[] continued={false};run(op->{op.Shooter();op.Intake(.5,.6);continued[0]=true;});require(!continued[0]&&intake.positive>0,"write failure not exercised");});
        check("intake-stop-failure-still-stops-other-groups",()->{
            boolean caught=false;try{route(op->{op.Intake(.4,-.6);op.Shooter();intake.failStop=true;}).runOpMode();}catch(IllegalStateException expected){caught=true;}
            require(caught&&Sim.stopped&&intake1.value==0&&wheel.getPower()==0&&!Sim.motorsPowered(),"failure skipped other outputs");
        });
        check("drive-stop-failure-still-stops-intakes",()->{
            boolean caught=false;try{route(op->{op.Intake(.4,-.6);op.Shooter();Sim.lf.failZeroPower=true;}).runOpMode();}catch(IllegalStateException expected){caught=true;}
            require(caught&&intake.value==0&&intake1.value==0&&wheel.getPower()==0,"drive fault skipped intake stop");
        });
        check("STOP-stops-active-mechanisms",()->{Sim.stopAtTime=.4;run(op->{op.Intake(.4,-.6);op.Shooter();while(op.opModeIsActive()){op.MOVE(0,0);op.sleep(20);}});require(intake.positive>0&&wheel.positiveCommands>0,"devices never enabled");});
        check("sensor-fault-stops-active-mechanisms",()->{run(op->{op.Intake(.4,-.6);op.Shooter();Sim.fault="imu-zero-timestamp";Sim.faultAt=-1;op.MOVE(0,0);});require(Sim.stopped,"sensor fault did not stop");});
        check("Intake-before-START-rejected",()->{boolean caught=false;try{route(op->{}).Intake(.4,.6);}catch(IllegalStateException expected){caught=true;}require(caught&&intake.positive==0,"prestart intake");});
        check("Shooter-before-START-rejected",()->{boolean caught=false;try{route(op->{}).Shooter();}catch(IllegalStateException expected){caught=true;}require(caught&&wheel.positiveCommands==0,"prestart flywheel");});
        check("stop-before-start-does-not-initialize",()->{route(op->{}).StopShooter();require(wheel.commands.isEmpty(),"stop initialized motor");});
    }
    public static void main(String[] args)throws Exception {
        var rpm=Subcode.class.getDeclaredField("STANDBY_RPM");rpm.setAccessible(true);
        standbyRpm=rpm.getDouble(null);
        Sim.reset(0,0,0);DcMotorEx wheel=new DcMotorEx();Collector intake=new Collector(),intake1=new Collector();
        Sim.devices.put("shooter",wheel);Sim.devices.put("intake",intake);Sim.devices.put("intake2",intake1);
        new Subcode(0,0,0){@Override protected void runPath(){
            Shooter();require(wheel.getPower()>0,"no-tag standby must produce power");
            Intake(.4,-.6);require(intake.getPower()==.4&&intake1.getPower()==-.6,"pow1 must control intake port2, pow2 intake1 port1");
            Intake(0,0);StopShooter();require(wheel.getPower()==0,"explicit shooter stop");Sim.routeDone();
        }}.runOpMode();Sim.assertStopped();require(intake.getPower()==0&&intake1.getPower()==0&&wheel.getPower()==0,"all outputs stopped");
        System.out.println("PASS\tpublic-api-lazy-init-standby-intake-mapping-stop");safetyTests();System.out.println("CASES\t"+(count+1));if(failed>0)throw new AssertionError(failed+" failed");
    }
}
