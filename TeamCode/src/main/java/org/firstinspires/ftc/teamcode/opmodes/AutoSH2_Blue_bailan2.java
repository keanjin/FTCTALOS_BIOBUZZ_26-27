package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "AutoSH2_Blue_bailan2", group = "Basic")
public class AutoSH2_Blue_bailan2 extends Subcode {
    // 本程序独立起点：厘米、厘米、顺时针角度。
    private static final double START_X_CM = 165;
    private static final double START_Y_CM = -164.3;
    private static final double START_HEADING_DEG = 0;

    private static final double HIVE_BOTTOM_X_CM = 32.4; // 蓝方计分侧CELL地面投影X，cm；HIVE中心距的一半。当前程序未调用粗瞄 。
    private static final double HIVE_BOTTOM_Y_CM = 39.2; // 蓝方计分侧CELL地面投影Y，cm；远离观众为正，待实测。

    public AutoSH2_Blue_bailan2() {
        super(START_X_CM, START_Y_CM, START_HEADING_DEG);
    }

    @Override
    protected void runPath() throws InterruptedException {
        //MOVE_To(155,-121.92);
        //MOVE(0,60);
        MOVE_To(152,-60.96);
        requestOpModeStop();
    }
}
