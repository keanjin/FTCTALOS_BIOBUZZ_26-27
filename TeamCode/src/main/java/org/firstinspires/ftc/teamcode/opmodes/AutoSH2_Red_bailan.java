package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "AutoSH2_Red_bailan", group = "Basic")
public class AutoSH2_Red_bailan extends Subcode {
    // 本程序独立起点：厘米、厘米、顺时针角度。
    private static final double START_X_CM = -165;
    private static final double START_Y_CM = 164.3;
    private static final double START_HEADING_DEG = 180;

    private static final double HIVE_BOTTOM_X_CM = -32.4; // 红方计分侧CELL地面投影X，cm；HIVE中心距的一半。当前程序未调用粗瞄。
    private static final double HIVE_BOTTOM_Y_CM = -39.2; // 红方观众侧CELL地面投影Y，cm；远离观众为正，待实测。

    public AutoSH2_Red_bailan() {
        super(START_X_CM, START_Y_CM, START_HEADING_DEG);
    }

    @Override
    protected void runPath() throws InterruptedException {
        wait_ms(25000);
        MOVE_To(-155,121.92);
        requestOpModeStop();
    }
}
