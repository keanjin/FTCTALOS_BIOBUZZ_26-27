package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import static org.firstinspires.ftc.teamcode.opmodes.Subcode.*;

/** 基于红方30号CELL的单点标定弹道模型（其余标签共用同一曲线）；闭环控制的是电机转速，不是命中率。 */
public final class Shooter {
    // 所有实测标定、PIDF与保护阈值在 Subcode 顶部；这里不另存一份参数。

    private final DcMotorEx motor; // 可选硬件shooter；未配置时不影响普通底盘。
    private final DcMotorEx motor2; // 第二飞轮电机shooter2；未配置时为null，仅单电机运行。
    private double rawRpm2 = Double.NaN; // 第二电机原始转速，rpm；与 rawRpm 同向定义。
    private double smoothedRpm = Double.NaN; // 滤波后的视觉目标转速，rpm；未识别标签时为NaN。
    private final ElapsedTime speedStable = new ElapsedTime(); // 编码器转速连续达标计时器。
    private final ElapsedTime spinAttempt = new ElapsedTime(); // 本次起转响应计时器。
    private final ElapsedTime controlTimer = new ElapsedTime();
    private boolean controllerPrimed;
    private double integralPower, lastActualRpm, outputPower;
    private double rawRpm = Double.NaN;
    private boolean enabled; // 由Shooter()或点按开启；丢标签保持预转，STOP/主动停机关闭。
    private boolean faultLatched; // 编码器/超速/I/O硬故障锁定；反复调用Shooter()不能绕过，需重启OpMode。
    private boolean mismatchActive; // 两电机转速差当前是否超过阈值。
    private final ElapsedTime mismatchTimer = new ElapsedTime(); // 转速差连续超过阈值的时长计时器，s。
    private boolean atSpeed; // 仅表示编码器RPM连续达标，不表示球一定命中。
    private boolean settling; // 是否正在连续达标计时。
    private double targetRpm; // 当前电机目标RPM，停止时为0。
    private double actualRpm = Double.NaN; // 当前编码器实测RPM；未读到前无值，不把命令值当实测。
    private double muzzleRangeM = Double.NaN; // 出球口到当前瞄准点水平投影的距离，m。
    private double cameraRangeM = Double.NaN; // 当前镜头到瞄准点水平距离，m；与LL遥测同义。
    private double observedAimHeightM = Double.NaN; // 从镜头高度+3D向量估计的瞄准点高度，m；可核对是否仍瞄着底部贴纸。
    private String status = "OFF"; // 当前停机/模型/速度状态；仅供遥测。
    private boolean reversing; // 反转模式：由 reverse() 开启，由 start()/stop()/停机清除；开启时 update() 跳过正常视觉闭环。
    private double reverseRpm; // 反转目标转速的绝对值，rpm；正数，内部按负转速下发。
    private boolean reverseHadForward; // 进入反转前飞轮是否在正转；松开反转键时据此恢复。

    Shooter(DcMotorEx motor) { this(motor, null); }

    Shooter(DcMotorEx motor, DcMotorEx motor2) { // motor：DS配置名shooter；motor2：配置名shooter2，两者同轴驱动同一飞轮，可为null。
        this.motor = motor;
        this.motor2 = motor2;
        if (motor == null) { status = "shooter not configured"; return; }
        configure(motor, SHOOTER_DIRECTION);
        if (motor2 != null) configure(motor2, SHOOTER2_DIRECTION);
    }

    private static void configure(DcMotorEx m, DcMotor.Direction direction) {
        m.setPower(0);
        m.setDirection(direction);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // 仍可读取编码器，但不让Hub内部速度环干预功率。
    }

    void toggle() {
        if (enabled) { stop(); return; }
        start();
    }

    void start() {
        if (enabled || faultLatched) return;
        if (motor == null) { status = "shooter not configured"; return; }
        resetController();
        enabled = true;
        reversing = false;
        reverseHadForward = false;
        status = "checking target and calibration";
    }

    /** 以 rpm 反转飞轮（清卡球/退球/测试）；rpm<=0 等价于停止，超过标称转速按标称封顶。 */
    void reverse(double rpm) {
        if (motor == null) { status = "shooter not configured"; return; }
        if (faultLatched) return;
        if (!Double.isFinite(rpm) || rpm <= 0) { stop(); return; }
        double cmd = Math.min(rpm, RATED_RPM); // 反转不需要超过空载标称；免得用超限功率硬转。
        if (!reversing) reverseHadForward = enabled; // 只在首次进入反转时记住按下前的正转状态，供松开时恢复。
        resetController();
        enabled = false; // 反转与正常视觉闭环互斥。
        smoothedRpm = Double.NaN;
        atSpeed = settling = false;
        reversing = true;
        reverseRpm = cmd;
        status = "REVERSE " + Math.round(cmd) + " rpm";
        updateReversePower();
    }

    /** 结束反转：进入反转前飞轮在正转则恢复正转，否则停转。 */
    void endReverse() {
        if (!reversing) return;
        if (reverseHadForward && !faultLatched) {
            reversing = false;
            start(); // 重新进入正向闭环；start() 内部会清空 reversing 与 reverseHadForward。
        } else {
            stop();
        }
    }

    private void updateReversePower() {
        double target = -reverseRpm; // 负转速=反转，与编码器反向读数同号。
        double power = PID_F * target; // 前馈为主，空载即可接近目标。
        if (Double.isFinite(actualRpm)) power += PID_P * (target - actualRpm); // 有读数再叠加比例修正；卡球时误差大但不积分累积。
        if (!Double.isFinite(power)) { hardwareFault("reverse output invalid"); return; }
        outputPower = Math.max(-SHOOTER_MAX_POWER, Math.min(0, power)); // 只允许反向，不越过0变成正转。
        targetRpm = target; // 遥测显示负目标；waitShooterReady 依赖 >0，不会误判就绪。
        atSpeed = Double.isFinite(actualRpm) && Math.abs(actualRpm - target) <= RPM_TOLERANCE;
        motor.setPower(outputPower);
        if (motor2 != null) motor2.setPower(outputPower);
    }

    void update(
            boolean seen, // 本轮是否新鲜识别到指定标签；false时不复用旧射程，使用STANDBY_RPM。
            boolean valid, // 本轮指定标签3D新鲜有效，不接受旧帧/全零占位。
            int tagId, // 当前选中的标签ID，不使用画面默认主目标。
            double cameraRightM, // 水平向量右分量，m；不是场地X。
            double cameraForwardM, // 已修正镜头上仰的水平前分量，m。
            double cameraUpM // 已修正上仰的向上分量，m；用于核对瞄准点高度。
    ) {
        cameraRangeM = valid ? Math.hypot(cameraRightM, cameraForwardM) : Double.NaN;
        muzzleRangeM = valid ? Math.hypot(cameraRightM - MUZZLE_RIGHT_OF_CAMERA_M,
                cameraForwardM - MUZZLE_FORWARD_OF_CAMERA_M) : Double.NaN;
        observedAimHeightM = valid ? EXIT_HEIGHT_M - MUZZLE_UP_OF_CAMERA_M + cameraUpM : Double.NaN;
        if (motor == null) return;
        try {
            if (!Double.isFinite(ENCODER_TICKS_PER_REV) || ENCODER_TICKS_PER_REV <= 0
                    || !Double.isFinite(RATED_RPM) || RATED_RPM <= 0
                    || !Double.isFinite(MAX_COMMAND_RPM) || MAX_COMMAND_RPM <= 0 || MAX_COMMAND_RPM > RATED_RPM
                    || (SHOOTER_ENCODER_SIGN != 1 && SHOOTER_ENCODER_SIGN != -1)
                    || !Double.isFinite(PID_P) || PID_P < 0 || !Double.isFinite(PID_I) || PID_I < 0
                    || !Double.isFinite(PID_D) || PID_D < 0 || !Double.isFinite(PID_F) || PID_F < 0
                    || !Double.isFinite(SHOOTER_MAX_POWER) || SHOOTER_MAX_POWER <= 0 || SHOOTER_MAX_POWER > 1
                    || !Double.isFinite(SHOOTER_MAX_INTEGRAL_POWER) || SHOOTER_MAX_INTEGRAL_POWER < 0 || SHOOTER_MAX_INTEGRAL_POWER > 1
                    || !Double.isFinite(SHOOTER_PID_MAX_GAP_SECONDS) || SHOOTER_PID_MAX_GAP_SECONDS <= 0
                    || !Double.isFinite(RESPONSE_TIMEOUT_SECONDS) || RESPONSE_TIMEOUT_SECONDS <= 0
                    || !Double.isFinite(MIN_RESPONSE_RPM) || MIN_RESPONSE_RPM <= 0
                    || !Double.isFinite(REVERSE_FAULT_RPM) || REVERSE_FAULT_RPM >= 0
                    || !Double.isFinite(OVERSPEED_RATIO) || OVERSPEED_RATIO < 1) {
                hardwareFault("invalid encoder / velocity / PIDF configuration"); return;
            }
            rawRpm = motor.getVelocity() * 60 / ENCODER_TICKS_PER_REV;
            if (motor2 != null) {
                // SDK 的编码器读数随 setDirection 反号；方向不同时把 shooter2 读数换算到 shooter 的同一符号约定。
                double dirSign2 = SHOOTER2_DIRECTION == SHOOTER_DIRECTION ? 1 : -1;
                rawRpm2 = dirSign2 * motor2.getVelocity() * 60 / ENCODER_TICKS_PER_REV;
                if (Math.abs(rawRpm - rawRpm2) > SHOOTER_MOTOR_MISMATCH_RPM) {
                    if (!mismatchActive) { mismatchActive = true; mismatchTimer.reset(); }
                    if (mismatchTimer.seconds() >= SHOOTER_MOTOR_MISMATCH_SECONDS) { hardwareFault("shooter motors disagree; check shooter2 wiring/direction"); return; }
                } else {
                    mismatchActive = false;
                }
                actualRpm = SHOOTER_ENCODER_SIGN * (rawRpm + rawRpm2) / 2; // 两编码器平均，与物理正确方向同号。
            } else {
                actualRpm = SHOOTER_ENCODER_SIGN * rawRpm; // 与物理正确方向同号，直接参与下面的功率反馈。
            }
            if (!Double.isFinite(actualRpm)) { hardwareFault("encoder speed invalid"); return; }
            if (reversing) { updateReversePower(); return; } // 反转时跳过视觉闭环与正向故障判定；反向读数会误触发反向/超速故障。
            if (!enabled) return;
            double requestedRpm = STANDBY_RPM; // 未见目标只用固定预转，不要求参考距离或伪造3D向量。
            if (seen && (!valid || !Double.isFinite(cameraRightM) || !Double.isFinite(cameraForwardM) || !Double.isFinite(cameraUpM))) {
                requestedRpm = Double.isNaN(smoothedRpm) ? STANDBY_RPM : smoothedRpm; // 本帧3D无效：沿用上一次目标转速，不停机；从未有有效目标时用待机转速。
            } else if (seen) {
                if (!isCalibratedTag(tagId)) { reject("selected ID not calibrated; stopped"); return; }
                if (!configurationValid()) { reject("fill REFERENCE_CAMERA_DISTANCE_M and check shooter constants"); return; }
                if (cameraForwardM - MUZZLE_FORWARD_OF_CAMERA_M <= 0) { reject("target behind muzzle"); return; }
                // shortcut: 单点+无阻力固定角弹道，仅作初始曲线；多距离偏差明显时改用多点实测插值。
                double referenceRange = Math.hypot(MUZZLE_RIGHT_OF_CAMERA_M,
                        REFERENCE_CAMERA_DISTANCE_M - MUZZLE_FORWARD_OF_CAMERA_M); // 样本必须水平对准；把同样的镜头外参应用于参考与当前点。
                double referenceV2 = requiredSpeedSquared(referenceRange, HIVE_AIM_HEIGHT_M - REFERENCE_EXIT_HEIGHT_M,
                        90 - REFERENCE_ANGLE_FROM_VERTICAL_DEG); // 样本所需球速平方，m²/s²；用3150RPM拟合轮-球传递比例。
                double currentV2 = requiredSpeedSquared(muzzleRangeM, HIVE_AIM_HEIGHT_M - EXIT_HEIGHT_M,
                        90 - LAUNCH_ANGLE_FROM_VERTICAL_DEG); // 当前所需球速平方，m²/s²；模型高度不是底部标签高度。
                requestedRpm = REFERENCE_RPM * Math.sqrt(currentV2 / referenceV2); // 同轮径/传动比下比例抵消；换轮/球/压缩量必须重新标定。
                if (Double.isFinite(requestedRpm) && requestedRpm > 0) {
                    requestedRpm += entryMarginRpm(cameraRangeM); // 近于参考距离时补偿入口：轨迹在开口前沿下方，需更高转速；远距不加。
                }
            }
            if (seen && Double.isFinite(requestedRpm)) {
                smoothedRpm = Double.isNaN(smoothedRpm) ? requestedRpm : smoothedRpm + TARGET_RPM_FILTER * (requestedRpm - smoothedRpm);
                requestedRpm = smoothedRpm; // 滤波后的目标：减小距离抖动造成的每帧跳变。
            } else {
                smoothedRpm = Double.NaN; // 丢失标签后重新获取时从新值开始，不沿用旧滤波状态。
            }
            if (!Double.isFinite(requestedRpm) || requestedRpm <= 0 || requestedRpm > MAX_COMMAND_RPM) {
                reject("trajectory unreachable or required RPM above limit"); return;
            }
            if (actualRpm < REVERSE_FAULT_RPM || actualRpm > RATED_RPM * OVERSPEED_RATIO) { hardwareFault("encoder reversed or overspeed"); return; }
            if (targetRpm == 0) spinAttempt.reset();
            if (Math.abs(targetRpm - requestedRpm) > RPM_TOLERANCE) {
                resetController();
                atSpeed = settling = false;
            }
            targetRpm = requestedRpm;
            if (spinAttempt.seconds() > RESPONSE_TIMEOUT_SECONDS && actualRpm < MIN_RESPONSE_RPM) {
                hardwareFault("no encoder response / flywheel stalled"); return;
            }
            updatePower();
            if (!enabled) return;
            if (Math.abs(actualRpm - targetRpm) <= RPM_TOLERANCE) {
                if (!settling) speedStable.reset();
                settling = true;
                atSpeed = speedStable.seconds() >= READY_SECONDS;
            } else {
                settling = false;
                atSpeed = false;
            }
            status = (seen ? "AUTO: " : "STANDBY " + STANDBY_RPM + ", no selected tag: ")
                    + (atSpeed ? "RPM ready only; check aim before feeding" : "spinning / tracking RPM");
        } catch (RuntimeException error) { // error：控制器读写异常；先撤销开启并尝试停轮，停车失败继续向基类传播。
            hardwareFault("shooter I/O fault: " + error.getMessage());
        }
    }

    private void resetController() {
        integralPower = 0;
        controllerPrimed = false;
        controlTimer.reset();
    }

    private void updatePower() {
        double dt = controlTimer.seconds();
        controlTimer.reset();
        if (!Double.isFinite(dt) || dt < 0) { hardwareFault("invalid PID update interval"); return; }
        boolean sampled = controllerPrimed && dt > 0;
        double step = Math.min(dt, SHOOTER_PID_MAX_GAP_SECONDS); // 积分步长上限；慢循环（如RT的按键等待）不清零已学到的负载补偿。
        double error = targetRpm - actualRpm;
        double derivative = sampled ? -(actualRpm - lastActualRpm) / dt : 0;
        double basePower = PID_F * targetRpm + PID_P * error + PID_D * derivative;
        if (sampled) {
            double candidate = Math.max(-SHOOTER_MAX_INTEGRAL_POWER,
                    Math.min(SHOOTER_MAX_INTEGRAL_POWER, integralPower + PID_I * error * step));
            double proposed = basePower + candidate;
            // 饱和时只允许帮助脱离饱和的积分变化，不继续积累同向误差。
            if ((proposed >= 0 && proposed <= SHOOTER_MAX_POWER)
                    || (proposed > SHOOTER_MAX_POWER && error < 0)
                    || (proposed < 0 && error > 0)) integralPower = candidate;
        }
        double requestedPower = basePower + integralPower;
        if (!Double.isFinite(requestedPower)) { hardwareFault("PID output invalid"); return; }
        outputPower = Math.max(0, Math.min(SHOOTER_MAX_POWER, requestedPower)); // 只撤力减速，不反转飞轮制动。
        lastActualRpm = actualRpm;
        controllerPrimed = true;
        motor.setPower(outputPower);
        if (motor2 != null) motor2.setPower(outputPower);
    }

    static double requiredSpeedSquared(
            double rangeM, // 发射点到目标的水平距离，m；必须>0。
            double riseM, // 目标高度减出球高度，m；允许目标低于出口。
            double angleAboveHorizontalDeg // 相对水平发射仰角，°；不是用户填写的离竖直角。
    ) {
        if (!Double.isFinite(rangeM) || !Double.isFinite(riseM) || !Double.isFinite(angleAboveHorizontalDeg)
                || rangeM <= 0 || angleAboveHorizontalDeg <= 0 || angleAboveHorizontalDeg >= 90) return Double.NaN;
        double angle = Math.toRadians(angleAboveHorizontalDeg); // 模型发射仰角，rad。
        double denominator = 2 * Math.pow(Math.cos(angle), 2) * (rangeM * Math.tan(angle) - riseM); // 弹道方程分母，m；非正意味着该角度不可达。
        return denominator > 0 ? 9.80665 * rangeM * rangeM / denominator : Double.NaN;
    }

    static double entryMarginRpm(double cameraRangeM) {
        if (cameraRangeM >= REFERENCE_CAMERA_DISTANCE_M) return 0;
        return ENTRY_RPM_BASE * cameraRangeM / REFERENCE_CAMERA_DISTANCE_M;
    }

    private static boolean isCalibratedTag(int tagId) {
        for (int id : CALIBRATED_TAG_IDS) if (id == tagId) return true;
        return false;
    }

    private boolean configurationValid() {
        return Double.isFinite(REFERENCE_CAMERA_DISTANCE_M) && REFERENCE_CAMERA_DISTANCE_M > MUZZLE_FORWARD_OF_CAMERA_M
                && Double.isFinite(REFERENCE_RPM) && REFERENCE_RPM > 0 && REFERENCE_RPM <= MAX_COMMAND_RPM
                && Double.isFinite(HIVE_AIM_HEIGHT_M) && HIVE_AIM_HEIGHT_M > 0
                && Double.isFinite(EXIT_HEIGHT_M) && EXIT_HEIGHT_M >= 0
                && Double.isFinite(REFERENCE_EXIT_HEIGHT_M) && REFERENCE_EXIT_HEIGHT_M >= 0
                && Double.isFinite(MUZZLE_FORWARD_OF_CAMERA_M) && Double.isFinite(MUZZLE_RIGHT_OF_CAMERA_M)
                && Double.isFinite(MUZZLE_UP_OF_CAMERA_M)
                && Double.isFinite(MAX_COMMAND_RPM) && MAX_COMMAND_RPM > 0 && MAX_COMMAND_RPM <= RATED_RPM
                && Double.isFinite(ENCODER_TICKS_PER_REV) && ENCODER_TICKS_PER_REV > 0;
    }

    private void hardwareFault(String reason) { // reason：硬故障，后续显式启动也不能自动抹掉此锁定。
        faultLatched = true;
        reject(reason);
    }

    private void reject(String reason) { // reason：停止原因；禁止将不可达解钳成看似有效的RPM。
        stop();
        status = reason;
    }

    void stop() {
        enabled = false;
        reversing = false;
        reverseHadForward = false;
        smoothedRpm = Double.NaN;
        atSpeed = settling = false;
        targetRpm = 0;
        outputPower = 0;
        resetController();
        if (!faultLatched) status = motor == null ? "shooter not configured" : "OFF";
        if (motor != null) motor.setPower(0); // 始终使用功率模式；FLOAT下仍会惯性滑行。
        if (motor2 != null) motor2.setPower(0);
    }

    boolean isEnabled() { return enabled; }
    boolean isAtSpeed() { return atSpeed; }
    double getTargetRpm() { return targetRpm; }
    double getActualRpm() { return actualRpm; }
    double getCameraRangeM() { return cameraRangeM; }

    private static Object measured(double value) { // value：测量值；不可用时显示--，不伪装成0。
        return Double.isFinite(value) ? value : "--";
    }

    void addTelemetry(Telemetry telemetry) { // telemetry：只追加字段；由基类统一update，避免拆包丢字段。
        telemetry.addData("Shooter Enabled", enabled);
        telemetry.addData("Shooter Status", status);
        telemetry.addData("Shooter Calibration Required", !Double.isFinite(REFERENCE_CAMERA_DISTANCE_M));
        telemetry.addData("Shooter Ref Distance (m)", measured(REFERENCE_CAMERA_DISTANCE_M));
        telemetry.addData("Shooter Target RPM", targetRpm);
        telemetry.addData("Shooter Actual RPM", measured(actualRpm));
        telemetry.addData("Shooter Raw RPM", measured(rawRpm));
        telemetry.addData("Shooter2 Raw RPM", motor2 == null ? "not configured" : measured(rawRpm2));
        telemetry.addData("Shooter Power", outputPower);
        telemetry.addData("Shooter RPM Ready", atSpeed);
        telemetry.addData("Shooter Camera Range (m)", measured(cameraRangeM));
        telemetry.addData("Shooter Muzzle Range (m)", measured(muzzleRangeM));
        telemetry.addData("Shooter Observed Aim Height (m)", measured(observedAimHeightM));
        telemetry.addData("Shooter Model Aim Height (m)", HIVE_AIM_HEIGHT_M);
        telemetry.addData("Shooter Wheel Surface (m/s)", measured(actualRpm / 60 * WHEEL_PER_MOTOR_REV * Math.PI * WHEEL_DIAMETER_M));
    }
}
