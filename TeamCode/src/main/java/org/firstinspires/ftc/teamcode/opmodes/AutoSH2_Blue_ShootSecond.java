package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "AutoSH2_Blue_ShootSecond", group = "Basic")
public class AutoSH2_Blue_ShootSecond extends Subcode {
    // 本程序独立起点：厘米、厘米、顺时针角度。
    private static final double START_X_CM = 32.4;
    private static final double START_Y_CM = -164.3;
    private static final double START_HEADING_DEG = 0;

    private static final int AUDIENCE_TAG_ID = 38;
    private static final double HIVE_BOTTOM_X_CM = 32.4; // 红方计分侧CELL地面投影X，cm；HIVE中心距的一半。当前程序未调用粗瞄。
    private static final double HIVE_BOTTOM_Y_CM = -39.2; // 蓝方观众侧CELL地面投影Y，cm；远离观众为正，待实测。

    public AutoSH2_Blue_ShootSecond() {
        super(START_X_CM, START_Y_CM, START_HEADING_DEG);
        setAimTarget(AUDIENCE_TAG_ID); // INIT 即显示瞄准目标，不影响 START 后的行为。
        enableShooter(false); // 构造时创建飞轮对象，INIT 即显示目标转速；由路线控制启停，不用 gamepad2 B。
    }

    @Override
    protected void runPath() throws InterruptedException {
        wait_ms(5000);//等待时间,需与队友沟通并修改
        Shooter();
        waitShooterReady();
        Intake(INTAKE_RT_POWER1, INTAKE_RT_POWER2);
        wait_ms(5000);
        StopShooter();
        Intake(0,0);
        MOVE_To(152,-121.92);
        requestOpModeStop();
    }
}
