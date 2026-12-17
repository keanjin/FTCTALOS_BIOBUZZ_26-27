package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleopSH2_Red ", group = "Basic")
public class TeleopSH2_Red extends Subcode {
    private static final int SCORING_TAG_ID = 30; // 红方计分侧CELL标签（远离观众）。
    private static final double SCORING_HIVE_X_CM = -32.4; // 红方计分侧CELL地面粗瞄点X，cm；HIVE中心距的一半。
    private static final double SCORING_HIVE_Y_CM = 39.2; // 红方计分侧CELL地面粗瞄点Y，cm；远离观众为正，待实测。
    private static final int AUDIENCE_TAG_ID = 34; // 红方观众侧CELL标签，与计分侧同属红方。
    private static final double AUDIENCE_HIVE_X_CM = -32.4; // 红方观众侧CELL地面粗瞄点X，cm。
    private static final double AUDIENCE_HIVE_Y_CM = -39.2; // 红方观众侧CELL地面粗瞄点Y，cm；待实测。
    // 本程序独立起点：厘米、厘米、顺时针角度。
    private static final double START_X_CM = -165;
    private static final double START_Y_CM = 164.3;
    private static final double START_HEADING_DEG = 180;

    private boolean dpadUpHeld; // 上一循环 gamepad1 方向上键状态，用于检测按下瞬间。
    private boolean audienceHive; // gamepad2.a 切换：false 计分侧CELL，true 观众侧CELL（同为红方）。
    private boolean shooterReverseHeld; // 上一循环 gamepad2 LT 是否达到反转阈值，用于按下/松开边沿检测。

    public TeleopSH2_Red() {
        super(START_X_CM, START_Y_CM, START_HEADING_DEG);
        POSE_InheritIfAvailable(); // 有自动阶段位姿则继承，否则使用上方填写的起点。
        selectHive(true); // 初始瞄准观众侧CELL（标签37，(-32.4,-39.2)）；A键切换到计分侧（标签30）。
        enableShooter(); // 飞轮由 gamepad2 B 点按开启/关闭；INIT 积压的按键在 START 时丢弃。
    }

    private void selectHive(boolean audience) {
        audienceHive = audience;
        int tag = audience ? AUDIENCE_TAG_ID : SCORING_TAG_ID;
        setAimTarget(tag); // INIT 就开始识别和测距，无需先按 A。
        setHiveFallback(tag,
                audience ? AUDIENCE_HIVE_X_CM : SCORING_HIVE_X_CM,
                audience ? AUDIENCE_HIVE_Y_CM : SCORING_HIVE_Y_CM); // 仅当前所选标签启用定位粗瞄。
    }

    @Override
    protected void runPath() throws InterruptedException {
        gamepad2.aWasPressed(); // 丢弃START前积压的切换键，不在开始时误切换。
        while (opModeIsActive()) {
            if (gamepad2.aWasPressed()) {
                selectHive(!audienceHive); // 点按gamepad2 A在本方两个CELL之间切换，同时切换标签与粗瞄点。
            }
            // 点按A：无所选标签先转向对应HIVE底部，出现有效3D立即精瞄；长按不重复。
            if (gamepad1.aWasPressed()) {
                TURN_Target(audienceHive ? AUDIENCE_TAG_ID : SCORING_TAG_ID);
            }
            if (gamepad1.dpad_up && !dpadUpHeld) POSE_Reset(164.35, 164.68, 180); // gamepad1 方向上键按下时复位位姿。
            dpadUpHeld = gamepad1.dpad_up;
            driveManual(-gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x); // 推杆向左为场地+Y（远离观众），向上为场地+X；转向不变。
            sleep(MANUAL_LOOP_MS);
        }
    }

    @Override
    protected void updateMechanismControls() {
        // 飞轮正转仍由 gamepad2 B 切换；按住 gamepad2 LT 反转清卡球，松开恢复按下前状态。
        boolean reverseHeld = gamepad2.left_trigger > INTAKE_TRIGGER_DEADZONE;
        if (reverseHeld && !shooterReverseHeld) Shooter_reverse(SHOOTER_REVERSE_RPM); // 按下瞬间进入反转。
        else if (!reverseHeld && shooterReverseHeld) Shooter_stopReverse(); // 松开恢复正转或停转。
        shooterReverseHeld = reverseHeld;
        // 吸球优先级RT > RB > LB > 无操作；使用按住状态，自瞄的公共采样期间也持续执行。
        boolean shooterFastEnough = Shooter_actualRpm() >= INTAKE_MIN_SHOOTER_RPM; // 飞轮未达标（含NaN）时 RT 不喂球。
        if (gamepad1.right_trigger > INTAKE_TRIGGER_DEADZONE && shooterFastEnough) {
            Intake(INTAKE_RT_POWER1, INTAKE_RT_POWER2);
        } else if (gamepad2.right_bumper) {
            Intake(INTAKE_RB_POWER1, INTAKE_RB_POWER2);
        } else if (gamepad2.left_bumper) {
            Intake(INTAKE_LB_POWER1, INTAKE_LB_POWER2);
        } else {
            Intake(0,0);
        }
    }
}
