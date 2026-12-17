package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import com.pedropathing.Drivetrain;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Vector;
import com.pedropathing.paths.PathConstraints;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/** 场心原点，厘米；+X 蓝方、+Y 远离观众；0° 朝 +Y，顺时针为正。 */
public abstract class Subcode extends LinearOpMode {
    // ==================== 实车调参区：修改后重新编译部署 ====================
    // 保留现有值；容差不是实车精度承诺。各路线起点、路径动作仍在各自 OpMode 中。

    // ---------- 1. 底盘功率、手动输入 ----------
    private static final double MAX_POWER = 1; // 【可调】单轮功率绝对上限，须大于 0 且不超过 1；增大输出前先防打滑与过冲。
    private static final double TRANSLATION_POWER = 1; // 【可调】平移向量功率上限，0～1；手动与MOVE共用，与转向单独调整。
    private static final double TURN_POWER = 0.9; // 【可调】转向功率上限，0～1；右摇杆、TURN、TURN_to、视觉/粗瞄与保向共用。
    private static final double MANUAL_INPUT_DEADZONE = 0.05; // 摇杆死区；自瞄与手动共用。
    private static final DcMotor.Direction DRIVE_LEFT_DIRECTION = DcMotor.Direction.FORWARD;
    private static final DcMotor.Direction DRIVE_RIGHT_DIRECTION = DcMotor.Direction.REVERSE;

    // ---------- 2. Pinpoint / Hub IMU 安装与启动 ----------
    private static final double PINPOINT_X_OFFSET_MM = -65; // X轮横向偏移，mm；左正。
    private static final double PINPOINT_Y_OFFSET_MM = -75; // Y轮纵向偏移，mm；前正。
    private static final double PINPOINT_TICKS_PER_MM = 19.894; // 按实际轮径/编码器标定。
    private static final GoBildaPinpointDriver.EncoderDirection PINPOINT_X_DIRECTION = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    private static final GoBildaPinpointDriver.EncoderDirection PINPOINT_Y_DIRECTION = GoBildaPinpointDriver.EncoderDirection.REVERSED;
    private static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO_DIRECTION = RevHubOrientationOnRobot.LogoFacingDirection.LEFT;
    private static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB_DIRECTION = RevHubOrientationOnRobot.UsbFacingDirection.UP;
    private static final double PINPOINT_STARTUP_TIMEOUT_SECONDS = 5.0; // 【可调】START后最多等待Pinpoint校准的时间，s；等待时无动力，超时仍安全退出。
    private static final int PINPOINT_BAD_READ_RETRIES = 3; // 【可调】单次坏读后的额外重读次数，0～10；每次间隔10ms且无动力，失败仍停车报错。

    private static final long PINPOINT_RECOVERY_MS = 200; // 运行中瞬时通信异常恢复窗口，待实车验证。
    private static final double PINPOINT_RECOVERY_MAX_CM_PER_S = 300;
    private static final double PINPOINT_RECOVERY_MAX_DEG_PER_S = 720;

    // ---------- 3. 电压补偿 ----------
    private static final double NOMINAL_VOLTAGE = 12.0; // 【可调】电压补偿参考值，V；驱动与吸球功率按 参考值/实测电压 缩放。
    private static final double MIN_COMPENSATION_VOLTAGE = 9.0; // 【可调】补偿计算使用的最低电压，V；读数过低时不会把功率放大过头。

    // ---------- 4. 自定义视觉/粗瞄航向 PD、运动完成判定 ----------
    // MOVE / TURN / TURN_to 使用下方 Pedro 参数，不使用下列自定义航向 PD。
    private static final double HEADING_KP = 0.020; // 【可调】航向 P，功率/°；增大转向更积极，过大易摆动。
    private static final double HEADING_KD = 0.0015; // 【可调】航向 D，功率/(°/s)；增大制动更强，过大可能迟钝或放大噪声。
    private static final double POSITION_TOLERANCE_CM = 1.5; // 【可调】位置完成容差，cm；增大更易结束，但允许的终点误差更大。
    private static final double HEADING_TOLERANCE_DEG = 1.5; // 【可调】角度完成容差，°；平移保向与普通转向共用；视觉另用 AIM_DEADBAND_DEG。
    private static final double SETTLE_SECONDS = 0.05; // 【可调】连续达标时长，s；增大确认更久，不是实车精度保证。
    private static final double MOVE_POSITION_DEADZONE_CM = 5.0; // 【可调】MOVE 位置死区，cm；进入此范围即视为到位（实车停在4cm附近未达标，故放宽）。
    private static final double MOVE_HEADING_DEADZONE_DEG = 3.0; // 【可调】MOVE 车头死区，°；进入此范围即视为车头到位。
    private static final double TURN_SEGMENT_DEG = 90.0; // Pedro 转向分段最大角，°。
    private static final double MOTION_MAX_TIMEOUT_SECONDS = 30; // MOVE / TURN 最大时限，s。
    private static final double MOTION_BASE_TIMEOUT_SECONDS = 3; // 距离/角度超时的基础时间，s。
    private static final double MOVE_TIMEOUT_CM_PER_SECOND = 15; // MOVE超时估计速度，cm/s；不是速度指令。
    private static final double MOVE_FINE_ENTRY_CM = 15; // 估计值：距目标小于此距离后停止 Pedro，改由收尾比例控制；待实测。
    private static final double MOVE_FINE_KP = 0.03; // 估计值：收尾平移比例系数，功率/cm；待实测。
    private static final double MOVE_FINE_MIN_POWER = 0.12; // 估计值：克服静摩擦的最小平移功率；待实测。
    private static final double MOVE_FINE_MAX_POWER = 0.3; // 估计值：收尾最大功率，平移与转向共用；待实测。
    private static final double MOVE_FINE_TURN_KP = 0.02; // 估计值：收尾车头比例系数，功率/°；待实测。
    private static final double MOVE_FINE_TURN_MIN_POWER = 0.1; // 估计值：克服静摩擦的最小转向功率；待实测。
    private static final double TURN_TIMEOUT_DEG_PER_SECOND = 45; // TURN超时估计角速度，°/s。

    // ---------- 4b. Pedro Pathing（MOVE / TURN / TURN_to） ----------
    // 显式列出2.0.5原有默认值，尚未实测；每次初始化创建新对象，不跨OpMode共用可变参数。
    private static FollowerConstants pedroConstants() {
        return new FollowerConstants()
                .translationalPIDFCoefficients(new PIDFCoefficients(0.1, 0, 0, 0)) // 平移 P/I/D/F
                .headingPIDFCoefficients(new PIDFCoefficients(1, 0, 0, 0.01)) // 航向 P/I/D/F
                .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.025, 0, 0.00001, 0.6, 0.01)) // 驱动 P/I/D/T/F；T为D滤波系数
                .mass(10.65) // kg
                .forwardZeroPowerAcceleration(-41.278) // 英寸/s²，松动力后的前向减速度
                .lateralZeroPowerAcceleration(-59.7819) // 英寸/s²，横向减速度
                .centripetalScaling(0.0005)
                .holdPointTranslationalScaling(0.45)
                .holdPointHeadingScaling(0.35);
        // 未列项沿用库默认；secondary PIDF默认关闭，不擅自启用。
    }

    // ---------- 5. Limelight、偏移点与定位粗瞄 ----------
    private static final double AIM_OFFSET_X_CM = 16.5; // 【可调】瞄准点相对标签中心的 X 偏移，cm；采用标签局部 +X（正面看向右）。
    private static final double AIM_OFFSET_Y_CM = 10; // 【可调】瞄准点相对标签中心的向上偏移，cm；内部换成 Limelight Target Space 的负 Y。
    private static final double AIM_OFFSET_Z_CM = 5; // 【可调】标签局部+Z法向偏移，cm；正负按Full3D坐标核对，HIVE开口不在底部标签平面。
    private static final double CAMERA_PITCH_DEG = 40.0; // 【可调】镜头相对水平面的俯仰角，°；上仰正、下俯负，当前假定无侧倾。
    private static final double HORIZONTAL_DISTANCE_OFFSET_M = 0.40; // 【可调】LL Horizontal Distance 固定减量，m；实测读数恒大约40cm。
    private static final double AIM_DEADBAND_DEG = 0.5; // 【可调】视觉角度死区，°；有效目标的误差绝对值严格小于此值时立即结束。
    private static final int LIMELIGHT_POLL_HZ = 55; // HTTP轮询频率，不是相机帧率。
    private static final long VISION_MAX_AGE_MS = 50; // 最旧可接受结果，ms；过大增加使用旧帧风险。
    private static final double VISION_FREEZE_SECONDS = 0.25; // 时间戳不变判冻结，s。
    private static final double AIM_TIMEOUT_SECONDS = 5; // 粗瞄与视觉共用总时限，s。
    private static final double HIVE_COARSE_WAIT_SECONDS = 0.25; // 粗瞄达向后等标签，s。
    protected static final double HIVE_BOTTOM_X_CM = -32.4; // 红方计分侧CELL地面投影X，cm；HIVE中心距的一半。
    protected static final double HIVE_BOTTOM_Y_CM = -39.2; // 红方初始瞄准的观众侧CELL地面投影Y，cm；远离观众为正，待实测。

    // ---------- 6. 吸球机构 ----------
    private static final DcMotor.Direction INTAKE1_DIRECTION = DcMotor.Direction.FORWARD;
    private static final DcMotor.Direction INTAKE2_DIRECTION = DcMotor.Direction.REVERSE;
    protected static final float INTAKE_TRIGGER_DEADZONE = 0.1f; // gamepad1 RT 按压阈值。
    protected static final double INTAKE_RT_POWER1 = 0.69; // RT吸球功率；第二轮安装反向在方向设置 中处理。
    protected static final double INTAKE_RT_POWER2 = 0.5;
    protected static final double INTAKE_RB_POWER1 = 0.85;
    protected static final double INTAKE_RB_POWER2 = -0.5;
    protected static final double INTAKE_LB_POWER1 = -0.6;
    protected static final double INTAKE_LB_POWER2 = 0;
    protected static final double INTAKE_MIN_SHOOTER_RPM = 2000; // 飞轮实测转速低于此值时，gamepad1 RT 不吸球，避免慢转速喂球卡住；rpm。

    // ---------- 7. 飞轮电机、编码器与速度 PIDF（由 Shooter 直接引用） ----------
    static final DcMotor.Direction SHOOTER_DIRECTION = DcMotor.Direction.REVERSE; // 已确认物理转向。
    static final DcMotor.Direction SHOOTER2_DIRECTION = DcMotor.Direction.FORWARD; // 配置名shooter2；安装方向与shooter相反，设为FORWARD使其与shooter同向射球。
    static final double SHOOTER_MOTOR_MISMATCH_RPM = 300; // 两电机编码器转速差超过此值开始计时；连续超过 SHOOTER_MOTOR_MISMATCH_SECONDS 才判为有一台未转或打滑，停车锁定。
    static final double SHOOTER_MOTOR_MISMATCH_SECONDS = 2.5; // 用户指定：连续超差多久才锁定，s；中途任一采样回到阈值内即清零。
    static final double SHOOTER_ENCODER_SIGN = -1; // 原始编码器负值对应正确射球方向；用于程序侧PID反馈，不能用绝对值代替。
    static final double ENCODER_TICKS_PER_REV = 28; // 直出5203，ticks/电机转；对应Motor3编码器口。
    static final double WHEEL_DIAMETER_M = 0.072; // 飞轮直径，m。
    static final double WHEEL_PER_MOTOR_REV = 1.0; // 飞轮转数/电机转数。
    static final double RATED_RPM = 6000; // 标称空载RPM，非负载实测。
    static final double MAX_COMMAND_RPM = 5500; // 请求超过此值停止，不钳成可达解。
    static final double STANDBY_RPM = 3213; // 未见指定标签时预转RPM。
    protected static final double SHOOTER_REVERSE_RPM = 500; // 手动按住反转清卡球时的飞轮反转转速，rpm；估计值，自行调整。
    // 程序侧速度PIDF，输出为0～1功率；单位与旧Hub PIDF不同，不能照搬旧10/3/0。
    static final double PID_P = 0.0005; // 功率/RPM；误差1000RPM增加0.1功率，待实测。
    static final double PID_I = 0.00025; // 功率/(RPM·s)；消除所有转速点同向偏低的稳态误差，误差60RPM约每秒加0.036功率；振荡/过冲就调小。
    static final double PID_D = 0; // 功率/(RPM/s)；对测量值微分，避免目标改变引起微分冲击。
    static final double PID_F = 1.0 / RATED_RPM; // 功率/RPM；理论空载初值，需按负载实测。
    static final double SHOOTER_MAX_POWER = 1.0; // 功率上限；1.0为硬件最大，等于不额外限制。需要保护时改小。
    static final double SHOOTER_MAX_INTEGRAL_POWER = 0.15; // 积分贡献绝对上限，带饱和抗积分累积。
    static final double SHOOTER_PID_MAX_GAP_SECONDS = 0.1; // 积分单步时间上限，s；更新间隔超过此值时按此值积分，不清零积分也不补积长时间误差。
    static final double TARGET_RPM_FILTER = 0.34; // 视觉目标转速一阶滤波系数（0～1）；越小每帧变化越平缓，1为不滤波。
    static final double RPM_TOLERANCE = 75; // RPM连续达标容差，不代表命中精度。
    static final double READY_SECONDS = 0.25; // 转速连续达标时间，s。
    static final double RESPONSE_TIMEOUT_SECONDS = 2; // 起转响应超时，s。
    static final double MIN_RESPONSE_RPM = 100; // 超时后低于此值判卡死/编码器无响应。
    static final double REVERSE_FAULT_RPM = -50; // 修正后的读数低于此值判反向。
    static final double OVERSPEED_RATIO = 1.05; // 标称RPM的超速保护倍率，不要为掩盖异常而放宽。

    // ---------- 8. 飞轮弹道样本与出球口 / 相机外参 ----------
    static final int[] CALIBRATED_TAG_IDS = {30, 34, 38, 42}; // 红30/34、蓝38/42；同一曲线按镜头实测距离计算，不按标签另行标定。
    // 新结构样本：发射点记录为(164.346, 0.3048)，单位未确认且不参与计算；模型只需要下面的镜头水平距离。
    static final double REFERENCE_CAMERA_DISTANCE_M = 1.17; // 发射点已水平瞄准时的修正后 LL Horizontal Distance，m；原始读数约1.57m，减去 HORIZONTAL_DISTANCE_OFFSET_M。
    static final double REFERENCE_RPM = 3150; // 新结构命中样本RPM（用户实测约值3150）；机械/球型/瞄准点改变后重测。
    static final double REFERENCE_ANGLE_FROM_VERTICAL_DEG = 18; // 样本发射角离竖直（法线）角度，°。
    static final double REFERENCE_EXIT_HEIGHT_M = 0.32; // 样本出球高度，m；按用户“未变化”保留。
    static final double LAUNCH_ANGLE_FROM_VERTICAL_DEG = 18; // 当前离竖直的发射角，°；与样本同为新结构。
    static final double EXIT_HEIGHT_M = 0.32; // 当前出球口离地高度，m。
    static final double MUZZLE_FORWARD_OF_CAMERA_M = -0.085; // 出球口相对镜头前后差，m；前正。出球口在镜头后方8.5cm，故为负。
    static final double MUZZLE_RIGHT_OF_CAMERA_M = 0.0; // 出球口相对镜头左右差，m；右正。
    static final double MUZZLE_UP_OF_CAMERA_M = 0.05; // 出球口相对镜头高低差，m；上正。出球口离地32cm、镜头离地27cm，故出球口高5cm。
    static final double HIVE_AIM_HEIGHT_M = 1.60; // 开口高度1.36～1.67m，原取中部1.51m会打到下沿；改取上部，球以足够高度入口，待实测。
    static final double ENTRY_RPM_BASE = 40; // 近于参考距离（1.57m）时的入口余量上限，RPM；按距离/参考距离线性缩小，越近补偿越小，待实测。

    // ---------- 9. 通信与控制循环周期（不是速度参数） ----------
    private static final int TELEMETRY_INTERVAL_MS = 50;
    protected static final int MANUAL_LOOP_MS = 20;
    private static final int MOTION_LOOP_MS = 10;
    private static final int PINPOINT_RETRY_MS = 10;
    // ==================== 调参区结束 ====================

    private static final double CM_PER_INCH = 2.54; // 单位换算常量，不调参。
    private double startXcm; // 各程序独立起点，cm；POSE_Inheritance / POSE_Reset 可改写。
    private double startYcm;
    private double startHeadingDeg; // 顺时针，°。
    private static double lastRunXcm = Double.NaN; // 上一个正常结束程序的实测位姿，cm；同一APP进程内供 POSE_Inheritance 使用。
    private static double lastRunYcm = Double.NaN;
    private static double lastRunHeadingDeg = Double.NaN;
    private boolean poseReady; // START 后已由传感器建立位姿；只有此时结束的程序才会保存位姿。

    /** 每个 OpMode 的无参构造函数独立传入起点：厘米、厘米、顺时针角度。 */
    protected Subcode(double startXcm, double startYcm, double startHeadingDeg) {
        this.startXcm = startXcm;
        this.startYcm = startYcm;
        this.startHeadingDeg = startHeadingDeg;
    }

    private final DcMotor[] intakeMotors = new DcMotor[2]; // 首次Intake调用才初始化；顺序为Control2 intake、Control1 intake2。
    private int hiveFallbackTag = -1; // 允许定位粗瞄的指定ID；默认-1，未配置的路线仍保持旧的无目标停车行为。
    private double hiveFallbackXcm = HIVE_BOTTOM_X_CM; // 可在子程序独立配置。
    private double hiveFallbackYcm = HIVE_BOTTOM_Y_CM;
    private final DcMotor[] motors = new DcMotor[4]; // 四轮对象，顺序左前/左后/右前/右后；端口仍由 DS 配置绑定。
    private IMU imu; // Control Hub 内置 IMU 对象，配置名 imu；不是调参项。
    private GoBildaPinpointDriver odo; // Pinpoint 定位对象，配置名 odo；不是位置数值。
    private boolean shooterRequested; // 子程序构造函数显式启用飞轮功能，普通自动路线不初始化无关机构。
    private boolean shooterGamepadControl = true; // 是否允许gamepad2 B切换飞轮；enableShooter(false) 时由子程序自行控制。
    private boolean mechanismControlsUpdating; // 机构采样回调重入保护；避免回调内Shooter()再次递归采样。
    private Shooter shooter; // 可选飞轮速度控制器；参数集中在本类顶部。
    private double aimRightM = Double.NaN; // 瞄准点相对镜头的右分量，m；用于出球口外参修正。
    private double aimLevelForwardM = Double.NaN; // 瞄准点相对镜头的水平前分量，m。
    private double aimUpM = Double.NaN; // 瞄准点相对镜头的向上分量，m。
    private Limelight3A limelight; // Limelight 对象，配置名 limelight；未配置时为 null。
    private String visionStatus = "not configured"; // 相机/对准状态文字，仅用于遥测，不影响控制增益。
    private int aimTargetId = -1; // 当前遥测/瞄准的指定标签 ID；-1 表示尚未选择，子程序可在构造函数调用 setAimTarget。
    private boolean targetSeen; // 当前新鲜画面是否识别到指定 ID；其他 ID 不算，运行时状态勿手改。
    private boolean aimPointValid; // 指定标签的 3D 位姿与偏移点解算是否有效；无效时不输出假距离。
    private boolean aimAligned; // 当前有效画面的瞄准误差是否小于视觉死区；不是历史成功标志。
    private double aimErrorDeg = Double.NaN; // 偏移后瞄准点的镜头水平角误差，°；右正左负，运行时计算值。
    private double slantDistanceM = Double.NaN; // 镜头光心到偏移瞄准点的空间直线距离，m；无效为 NaN。
    private double horizontalDistanceM = Double.NaN; // 上述向量投影到水平面后的长度，m；用 CAMERA_PITCH_DEG 修正，再减 HORIZONTAL_DISTANCE_OFFSET_M。
    private double lastVisionFrame = Double.NaN; // 最近读到的相机帧时间戳原值；跨目标切换保留，防止重置冻结检测。
    private final ElapsedTime visionFrameAge = new ElapsedTime(); // 相机帧时间戳未更新的持续时间，s；与 Hub 接收年龄分开检查。
    private String faultPhase = "validate start pose/power"; // 当前执行阶段，仅用于持久错误诊断，不改变停车保护。
    private int pinpointBadReadCount; // 本次程序累计拒绝的Pinpoint坏帧数；运行时统计，不是容许继续使用旧定位的次数。
    private int pinpointNotReadyCount;
    private int pinpointRecoveryCount;
    private long lastPinpointSampleNs;
    private double lastPinpointX, lastPinpointY, lastPinpointHeading;
    private boolean armed; // 运动初始化是否完成；安全状态，勿手动设为 true 绕过检查。
    private boolean aborted; // 故障闩锁；true 后本次程序禁止继续驱动，勿当作调参开关。
    private double initialHeading; // 归一化的起始朝向，°；运行时基准，来自子程序起点。
    private double initialSin; // 起始朝向的正弦，无量纲；固定坐标变换的计算值，勿手改。
    private double initialCos; // 起始朝向的余弦，无量纲；固定坐标变换的计算值，勿手改。
    private double lastYaw; // 上一帧 Hub 原始 yaw，°；用于跨 ±180° 累加，勿手改。
    private double heading; // Hub IMU 连续累计场地角，°、顺时针正；可超过 360，勿手动归零。
    private double pinpointHeading; // Pinpoint 换算的场地朝向，°、顺时针正；用于遥测对照。
    private double clockwiseRate; // Pinpoint 测得的顺时针角速度，°/s；D 项反馈，不是目标转速。
    private double x; // 当前场地 X，cm；定位计算值，遥测除以 100 显示 m，勿手改。
    private double y; // 当前场地 Y，cm；定位计算值，遥测除以 100 显示 m，勿手改。
    private double velocityX; // 当前场地 X 速度，cm/s；由 Pinpoint 本地速度旋转得到，仅供 Pedro 适配使用。
    private double velocityY; // 当前场地 Y 速度，cm/s；同上。
    private Follower follower; // Pedro Follower；仅 MOVE/TURN/TURN_to 使用，手动驾驶与视觉对准不经过它。
    private VoltageSensor batteryVoltage; // Control Hub 电压计；首次初始化时获取，用于驱动与吸球的电压补偿。
    private double batteryVolts = NOMINAL_VOLTAGE; // 最近一次采样的电池电压，V；未采样前视为参考值，倍率为 1。

    @Override
    public final void runOpMode() throws InterruptedException {
        try {
            if (!Double.isFinite(startXcm) || !Double.isFinite(startYcm)
                    || !Double.isFinite(startHeadingDeg)) {
                throw new IllegalStateException("Set this program's start X / Y / heading in its constructor");
            }
            if (!Double.isFinite(MAX_POWER) || MAX_POWER <= 0 || MAX_POWER > 1
                    || !Double.isFinite(TRANSLATION_POWER) || TRANSLATION_POWER < 0 || TRANSLATION_POWER > 1
                    || !Double.isFinite(TURN_POWER) || TURN_POWER < 0 || TURN_POWER > 1
                    || !Double.isFinite(PINPOINT_STARTUP_TIMEOUT_SECONDS) || PINPOINT_STARTUP_TIMEOUT_SECONDS <= 0
                    || PINPOINT_BAD_READ_RETRIES < 0 || PINPOINT_BAD_READ_RETRIES > 10) {
                throw new IllegalArgumentException("Check power / PINPOINT_STARTUP_TIMEOUT_SECONDS / PINPOINT_BAD_READ_RETRIES");
            }
            initialHeading = normalize360(startHeadingDeg);
            initialSin = Math.sin(Math.toRadians(initialHeading));
            initialCos = Math.cos(Math.toRadians(initialHeading));
            faultPhase = "initialize hardware";
            initializeHardware();
            telemetry.setMsTransmissionInterval(TELEMETRY_INTERVAL_MS);
            x = startXcm; // INIT 阶段尚未采样定位，先显示程序设定的起点位姿；START 后由实测覆盖。
            y = startYcm;
            heading = initialHeading;

            while (opModeInInit()) {
                faultPhase = "INIT sensor polling";
                updatePinpoint();
                updateVision();
                updateShooter();
                telemetry.addData("Pinpoint", odo.getDeviceStatus());
                telemetry.addData("Pinpoint Bad Reads", pinpointBadReadCount);
                telemetry.addData("START Pinpoint Ready", odo.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY);
                telemetry.addData("Config intake (expected CH2)", hardwareMap.tryGet(DcMotor.class, "intake") != null ? "present" : "MISSING: intake");
                telemetry.addData("Config intake2 (expected CH1)", hardwareMap.tryGet(DcMotor.class, "intake2") != null ? "present" : "MISSING: intake2");
                telemetry.addData("Config shooter2", hardwareMap.tryGet(DcMotorEx.class, "shooter2") != null ? "present" : "MISSING: shooter2 (shooter runs on one motor)");
                telemetry.addLine("Wait for Pinpoint READY before pressing START.");
                telemetry.addData("Start X / Y (m)", "%.3f / %.3f", startXcm / 100, startYcm / 100);
                telemetry.addData("Start heading (deg)", initialHeading);
                telemetry.addLine("Keep robot still during calibration; START defines the origin of relative position.");
                addMainTelemetry();
                telemetry.update();
                sleep(MANUAL_LOOP_MS); // 实际周期还包含传感器读写耗时。
            }
            if (isStopRequested()) return;

            faultPhase = "START Pinpoint readiness";
            ElapsedTime startupTimer = new ElapsedTime(); // START后校准等待计时器，s；不能在循环里重启Pinpoint校准。
            while (!isStopRequested() && !Thread.currentThread().isInterrupted()) {
                updatePinpoint();
                GoBildaPinpointDriver.DeviceStatus startupStatus = odo.getDeviceStatus(); // 当前定位状态；仅CALIBRATING/NOT_READY允许等待，硬故障立即退出。
                if (startupStatus == GoBildaPinpointDriver.DeviceStatus.READY) break;
                if (startupStatus != GoBildaPinpointDriver.DeviceStatus.CALIBRATING
                        && startupStatus != GoBildaPinpointDriver.DeviceStatus.NOT_READY) requireReady();
                if (startupTimer.seconds() >= PINPOINT_STARTUP_TIMEOUT_SECONDS) {
                    throw new IllegalStateException("Pinpoint not READY after " + PINPOINT_STARTUP_TIMEOUT_SECONDS + "s: " + startupStatus);
                }
                updateVision();
                updateShooter();
                telemetry.addData("Pinpoint", startupStatus);
                telemetry.addData("Pinpoint Bad Reads", pinpointBadReadCount);
                telemetry.addData("Startup", "Waiting for calibration; keep robot still");
                telemetry.addData("START wait (s)", startupTimer.seconds());
                addMainTelemetry();
                telemetry.update();
                sleep(MANUAL_LOOP_MS);
            }
            if (isStopRequested() || Thread.currentThread().isInterrupted()) return;
            faultPhase = "START pose reference";
            // Pinpoint 保持启动前方 X、启动左侧 Y 的本地坐标，避免顺/逆时针基准混用。
            lastPinpointSampleNs = 0;
            odo.setPosition(new Pose2D(DistanceUnit.CM, 0, 0, AngleUnit.DEGREES, 0));
            faultPhase = "START IMU first sample";
            lastYaw = readYaw();
            heading = initialHeading;
            if (shooter != null) gamepad2.bWasPressed(); // 丢弃START前最后一个包积压的点按；START后重新点按才允许起转。
            armed = true;
            readSensors();
            poseReady = true;
            faultPhase = "runPath";
            runPath();
            saveLastRunPose();
            armed = false;
            stopAll();

            while (opModeIsActive()) {
                readSensors();
                report("IDLE", "--");
                sleep(MANUAL_LOOP_MS); // 实际周期还包含传感器读写耗时。
            }
        } catch (RuntimeException error) { // error：当前捕获的异常对象，不是角度误差或调参项。
            aborted = true;
            boolean operatorStop = isStopRequested() || Thread.currentThread().isInterrupted(); // STOP 已请求后的异常多为停机时设备被关闭，不作为硬件故障报告。
            requestOpModeStop();
            try {
                stopAll();
            } finally {
                if (!operatorStop) {
                    RobotLog.ee("FTC-Subcode", error, "Stopped at " + faultPhase);
                    RobotLog.setGlobalErrorMsg(error, "Subcode [" + faultPhase + "]");
                }
                telemetry.clearAll();
                telemetry.addData(operatorStop ? "STOP" : "FAULT - stopped", error.getMessage());
                telemetry.addData("FAULT phase", faultPhase);
                telemetry.update();
            }
        } finally {
            saveLastRunPose();
            armed = false;
            try {
                stopAll();
            } finally {
                if (limelight != null) limelight.stop();
            }
        }
    }

    /** 子路线只重写这里；硬件初始化、等待 START 和结束后的遥测由基类处理。 */
    protected void runPath() throws InterruptedException { }

    /** 保存传感器最后一次有效实测位姿（非路径规划的理论位姿），供下一个手动程序继承；正常结束和异常中止都会保存。 */
    private void saveLastRunPose() {
        if (poseReady) { // 只要求START后已建立过位姿；异常中止时x/y/heading仍是最后一次成功采样的值。
            lastRunXcm = x;
            lastRunYcm = y;
            lastRunHeadingDeg = heading;
        }
    }

    /** 构造函数中、START 之前调用：把上一个正常结束程序的实测位姿（x、y、朝向）作为本程序起点。 */
    protected final void POSE_InheritIfAvailable() {
        if (Double.isNaN(lastRunXcm) || Double.isNaN(lastRunYcm) || Double.isNaN(lastRunHeadingDeg)) return;
        startXcm = lastRunXcm;
        startYcm = lastRunYcm;
        startHeadingDeg = lastRunHeadingDeg;
    }

    protected final void POSE_Inheritance() {
        if (Double.isNaN(lastRunXcm) || Double.isNaN(lastRunYcm) || Double.isNaN(lastRunHeadingDeg)) {
            throw new IllegalStateException("No pose to inherit: run the previous program to its end first");
        }
        startXcm = lastRunXcm;
        startYcm = lastRunYcm;
        startHeadingDeg = lastRunHeadingDeg;
    }

    /** runPath 中调用：不移动车体，把定位重置为 (posXcm, posYcm) cm、朝向 deg°（顺时针）。 */
    protected final void POSE_Reset(double posXcm, double posYcm, double deg) {
        if (!armed) throw new IllegalStateException("POSE_Reset only works inside runPath after START");
        finite(posXcm, "POSE_Reset X");
        finite(posYcm, "POSE_Reset Y");
        finite(deg, "POSE_Reset heading");
        if (follower != null) follower.breakFollowing();
        startXcm = posXcm;
        startYcm = posYcm;
        initialHeading = normalize360(deg);
        initialSin = Math.sin(Math.toRadians(initialHeading));
        initialCos = Math.cos(Math.toRadians(initialHeading));
        lastPinpointSampleNs = 0;
        odo.setPosition(new Pose2D(DistanceUnit.CM, 0, 0, AngleUnit.DEGREES, 0)); // 与START相同：Pinpoint局部原点即新位姿。
        lastYaw = readYaw();
        heading = initialHeading;
        readSensors();
    }

    /** 只在需要飞轮的子程序构造函数调用；不使电机起转。 */
    protected final void enableShooter() { enableShooter(true); }

    protected final void enableShooter(boolean gamepadControl) { // gamepadControl：true允许2号B启停，false由子程序的机构逻辑独占飞轮。
        shooterRequested = true;
        shooterGamepadControl = gamepadControl;
    }

    /** 有效传感器采样后更新机构；默认无动作，子程序仅放快速机构控制，勿写阻塞运动。 */
    protected void updateMechanismControls() { }

    /** START后调用一次开启飞轮；没有识别到标签时保持待机转速STANDBY_RPM，选定标签后按距离实时调速。 */
    public final void Shooter() {
        try {
            requireRunning();
            faultPhase = "Shooter start";
            if (shooter == null) {
                shooter = new Shooter(hardwareMap.get(DcMotorEx.class, "shooter"), hardwareMap.tryGet(DcMotorEx.class, "shooter2"));
                gamepad2.bWasPressed(); // 延迟初始化时丢弃此前积压的按键，不误切换本次启动。
            }
            shooter.start();
            if (!mechanismControlsUpdating) readSensors(); // 回调已位于本次有效采样中，避免递归与重复I2C读取。
            faultPhase = "runPath";
        } catch (RuntimeException error) { // error：启动或必需传感器异常，停止全部输出并终止后续动作。
            aborted = true;
            stopAll();
            throw error;
        }
    }

    /** 可在路线中主动停飞轮；不初始化尚未使用的设备。 */
    public final void StopShooter() { if (shooter != null) shooter.stop(); }

    /** 让飞轮以给定RPM反转（清卡球、退球或测试）；rpm<=0等价于停止。路线结束或STOP时自动停转。 */
    public final void Shooter_reverse(double rpm) {
        try {
            requireRunning();
            faultPhase = "Shooter reverse";
            if (shooter == null) {
                shooter = new Shooter(hardwareMap.get(DcMotorEx.class, "shooter"), hardwareMap.tryGet(DcMotorEx.class, "shooter2"));
                gamepad2.bWasPressed(); // 与Shooter()一致：丢弃此前积压的点按，不误切本次反转。
            }
            shooter.reverse(rpm);
            faultPhase = "runPath";
        } catch (RuntimeException error) { // error：启动或必需设备异常，停止全部输出并终止后续动作。
            aborted = true;
            stopAll();
            throw error;
        }
    }

    /** 结束反转：松开反转键时调用；若按下前飞轮在正转则恢复正转，否则停转。 */
    public final void Shooter_stopReverse() { if (shooter != null) shooter.endReverse(); }

    /** 当前飞轮实测转速，rpm；飞轮未初始化或尚无有效读数时为NaN。 */
    protected final double Shooter_actualRpm() { return shooter == null ? Double.NaN : shooter.getActualRpm(); }

    /** 路线中的等待：期间持续采样定位、视觉和飞轮，避免 sleep 导致 PID 与遥测停止更新。 */
    protected final void wait_ms(long ms) throws InterruptedException {
        ElapsedTime timer = new ElapsedTime();
        while (timer.milliseconds() < ms) {
            requireRunning();
            readSensors();
            addMainTelemetry();
            telemetry.update();
            sleep(MOTION_LOOP_MS);
        }
    }

    private static final long SHOOTER_READY_TIMEOUT_MS = 5000; // 送球前等待上限，ms；估计值，超时即报错停止，避免无瞄准空送。

    /** 送球前等待：本轮识别到指定标签且实际转速已达到目标转速；超时抛错。 */
    protected final void waitShooterReady() throws InterruptedException {
        ElapsedTime timer = new ElapsedTime();
        while (!(targetSeen && shooter != null && shooter.getTargetRpm() > 0
                && shooter.getActualRpm() >= shooter.getTargetRpm())) {
            if (timer.milliseconds() > SHOOTER_READY_TIMEOUT_MS) {
                throw new IllegalStateException("Shooter not ready before feeding: LL Target Seen=" + targetSeen
                        + ", target=" + (shooter == null ? "--" : shooter.getTargetRpm())
                        + ", actual=" + (shooter == null ? "--" : shooter.getActualRpm()));
            }
            wait_ms(MOTION_LOOP_MS);
        }
    }

    /** Control2 intake取pow1；Control1 intake2取pow2。功率-1～1，0停止；intake2 在初始化时已设为REVERSE，同号功率两轮同向。 */
    public final void Intake(
            double pow1, // 配置名intake，Control Hub Motor2；正反方向由功率正负决定。
            double pow2 // 配置名intake2，Control Hub Motor1；与pow1独立。
    ) {
        try {
            requireRunning();
            faultPhase = "Intake power validation";
            finite(pow1, "Intake pow1");
            finite(pow2, "Intake pow2");
            if (Math.abs(pow1) > 1 || Math.abs(pow2) > 1) throw new IllegalArgumentException("Intake power must be in [-1,1]");
            String[] names = {"intake", "intake2"}; // 已确认的形参顺序，不按端口数字顺序交换。
            for (int i = 0; i < intakeMotors.length; i++) { // i：pow1/pow2对应的数组索引0/1。
                if (intakeMotors[i] != null) continue;
                faultPhase = "Intake configure " + names[i];
                intakeMotors[i] = hardwareMap.get(DcMotor.class, names[i]);
                intakeMotors[i].setPower(0);
                intakeMotors[i].setDirection(i == 1 ? INTAKE2_DIRECTION : INTAKE1_DIRECTION);
                intakeMotors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                intakeMotors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            faultPhase = "Intake setPower intake / CH2";
            intakeMotors[0].setPower(clip(pow1 * voltageScale(), 1));
            faultPhase = "Intake setPower intake2 / CH1";
            intakeMotors[1].setPower(clip(pow2 * voltageScale(), 1));
            faultPhase = "runPath";
        } catch (RuntimeException error) { // error：缺设备、非法功率或控制器异常，不能留下单边电机继续转。
            aborted = true;
            stopAll();
            throw error;
        }
    }


    /** 在需要粗瞄的子程序构造函数配置；只有对应ID的TURN_Target启用定位后备。 */
    public final void setHiveFallback(
            int num, // 此地面点对应的标签ID；不让其他阵营标签误用这份粗瞄坐标。
            double fieldXcm, // HIVE中心正下方场地X，cm；不是相对起点的偏移。
            double fieldYcm // HIVE中心正下方场地Y，cm。
    ) {
        if (num < 0) throw new IllegalArgumentException("AprilTag ID must be non-negative");
        finite(fieldXcm, "HIVE ground X");
        finite(fieldYcm, "HIVE ground Y");
        hiveFallbackXcm = fieldXcm;
        hiveFallbackYcm = fieldYcm;
        hiveFallbackTag = num;
    }

    /** 可在子程序构造函数中选择实时遥测的目标，不会驱动机器人。 */
    public final void setAimTarget(int num) { // num：指定 AprilTag 的非负 ID；TURN_Target 也会自动选择它。
        if (num < 0) throw new IllegalArgumentException("AprilTag ID must be non-negative");
        if (aimTargetId != num) {
            aimTargetId = num;
            clearVisionMeasurement();
            visionStatus = "waiting for selected tag";
        }
    }

    /** 向场地 deg 方向移动 dis 厘米，保持调用时车头；负距离反向。 */
    public void MOVE(
            double deg, // 场地移动方向，°；0 朝 +Y、90 朝蓝方，不是相对车头方向。
            double dis // 移动距离，cm；负值沿相反方向，零值不驱动。
    ) {
        try {
            requireRunning();
            finite(deg, "MOVE direction");
            finite(dis, "MOVE distance");
            readSensors();
            follower.updatePose();
            double direction = Math.toRadians(normalize360(deg)); // 移动方向转成的弧度，rad；三角计算值，勿手改。
            double targetX = finite(x + Math.sin(direction) * dis, "MOVE target X"); // 本段目标场地 X，cm；由方向和距离计算，不是另一个标定值。
            double targetY = finite(y + Math.cos(direction) * dis, "MOVE target Y"); // 本段目标场地 Y，cm；由方向和距离计算。
            double holdHeading = heading; // 本次移动需保持的车头角，°；记录调用瞬间朝向。
            if (dis == 0) return;

            ElapsedTime timer = new ElapsedTime(); // 本段动作总计时器；seconds() 单位 s，运行时对象。
            ElapsedTime settled = new ElapsedTime(); // 连续进入容差的计时器；seconds() 单位 s。
            boolean settling = false; // 是否正在连续达标计时；运行时判定状态，勿手改。
            double timeout = Math.min(MOTION_MAX_TIMEOUT_SECONDS, MOTION_BASE_TIMEOUT_SECONDS + Math.abs(dis) / MOVE_TIMEOUT_CM_PER_SECOND);
            String target = String.format(java.util.Locale.US, "x=%.3f y=%.3f m; h=%.1f deg",
                    targetX / 100, targetY / 100, normalize360(holdHeading)); // 目标遥测文字，位置显示 m、角度显示 °；不参与运动计算。
            follower.followPath(follower.pathBuilder()
                    .addPath(new BezierLine(pedroPose(x, y, heading), pedroPose(targetX, targetY, holdHeading)))
                    .setConstantHeadingInterpolation(pedroHeadingRad(holdHeading))
                    .build(), true); // Pedro 直线跟随；终点由 Follower 保持，完成仍按本程序的位置与角度容差判定。
            boolean fine = false; // 是否已切入收尾修正：Pedro 接近到 MOVE_FINE_ENTRY_CM 后停止跟随，最后几厘米由比例控制完成。
            while (true) {
                requireRunning();
                if (timer.seconds() > timeout) throw new IllegalStateException(String.format(java.util.Locale.US,
                        "MOVE timed out: pos error %.2f cm (deadzone %.1f), heading error %.2f deg (deadzone %.1f)",
                        Math.hypot(targetX - x, targetY - y), MOVE_POSITION_DEADZONE_CM,
                        wrap180(holdHeading - heading), MOVE_HEADING_DEADZONE_DEG));
                readSensors();
                double ex = targetX - x; // 场地 X 位置误差，cm；正值需向蓝方移动。
                double ey = targetY - y; // 场地 Y 位置误差，cm；正值需远离观众移动。
                double distance = Math.hypot(ex, ey); // 距目标的直线距离，cm；由 X/Y 误差计算。
                double angleError = wrap180(holdHeading - heading); // 保向角误差，°；正值需右转，已取最短角。
                if (!fine && distance <= MOVE_FINE_ENTRY_CM) {
                    fine = true;
                    follower.breakFollowing();
                }
                if (fine) fineCorrect(ex, ey, distance, angleError);
                else follower.update();
                boolean close = distance <= MOVE_POSITION_DEADZONE_CM
                        && Math.abs(angleError) <= MOVE_HEADING_DEADZONE_DEG; // 位置和车头是否同时进入死区；计算状态。
                if (close) {
                    if (!settling) settled.reset();
                    settling = true;
                } else {
                    settling = false;
                }
                report("MOVE", target);
                if (settling && settled.seconds() >= SETTLE_SECONDS) return;
                sleep(MOTION_LOOP_MS);
            }
        } catch (RuntimeException error) { // error：当前捕获的异常对象，不是角度误差或调参项。
            aborted = true;
            throw error;
        } finally {
            endFollowing();
        }
    }

    // ---------- 障碍物（场地坐标，cm；场心为原点） ----------
    private static final double HIVE_OBSTACLE_HALF_X_CM = 65.0; // 用户指定值，cm。
    private static final double HIVE_OBSTACLE_HALF_Y_CM = 60.0; // 用户指定值，cm。
    private static final double ROBOT_FRONT_CM = 26.534; // 旋转中心到车头侧，实测值。
    private static final double ROBOT_REAR_CM = 18.534; // 旋转中心到车尾侧，实测值。
    private static final double ROBOT_SIDE_CM = 18.2; // 旋转中心到左右两侧，实测值。
    private static final double OBSTACLE_SAFETY_MARGIN_CM = 5.0; // 用户指定的HIVE安全余量，cm；叠加在车体尺寸外扩之上，花不加。
    private static final double FIELD_HALF_CM = 182.9; // 场地内壁半宽，cm。
    private static final double[][] FLOWER_CENTERS_CM = {{-60.9, 175.5}, {175.5, 60.9}, {-175.5, -60.9}, {60.9, -175.5}}; // 四个花的中心，cm；用户提供的坐标。
    private static final double FLOWER_HALF_CM = 7.5; // 花的半宽，cm；用户提供的值。

    /** 移动到场地绝对坐标 (targetXcm, targetYcm)，绕开HIVE框架；车头保持不变，逐段调用MOVE执行。 */
    public final void MOVE_To(double targetXcm, double targetYcm) {
        try {
            requireRunning();
            finite(targetXcm, "MOVE_To X");
            finite(targetYcm, "MOVE_To Y");
            readSensors();
            double[] fp = robotFootprintCm(heading);
            if (targetXcm < -FIELD_HALF_CM + fp[0] || targetXcm > FIELD_HALF_CM - fp[1]
                    || targetYcm < -FIELD_HALF_CM + fp[2] || targetYcm > FIELD_HALF_CM - fp[3]) {
                throw new IllegalArgumentException("MOVE_To target outside field: " + targetXcm + "," + targetYcm);
            }
            java.util.List<double[]> route = planObstacleFreeRoute(x, y, targetXcm, targetYcm, fp);
            for (int i = 1; i < route.size(); i++) {
                readSensors();
                double dx = route.get(i)[0] - x; // 本段场地X增量，cm；以当前实测位置为起点，避免累计误差。
                double dy = route.get(i)[1] - y; // 本段场地Y增量，cm。
                double dis = Math.hypot(dx, dy);
                if (dis < 1e-6) continue;
                double deg = Math.toDegrees(Math.atan2(dx, dy)); // MOVE的方向：0朝+Y，90朝+X。
                MOVE(deg, dis);
            }
        } catch (RuntimeException error) {
            aborted = true;
            throw error;
        }
    }

    /** 车体按当前朝向的四侧距离 {−X侧, +X侧, −Y侧, +Y侧}，cm；旋转后取外接矩形，非正交朝向偏保守。 */
    private static double[] robotFootprintCm(double headingDeg) {
        double t = Math.toRadians(headingDeg);
        double[][] corners = {{-ROBOT_SIDE_CM, -ROBOT_REAR_CM}, {ROBOT_SIDE_CM, -ROBOT_REAR_CM}, {ROBOT_SIDE_CM, ROBOT_FRONT_CM}, {-ROBOT_SIDE_CM, ROBOT_FRONT_CM}}; // {右, 前}，车体坐标。
        double[] fp = new double[4];
        for (double[] c : corners) {
            double px = c[0] * Math.cos(t) + c[1] * Math.sin(t);
            double py = -c[0] * Math.sin(t) + c[1] * Math.cos(t);
            fp[0] = Math.max(fp[0], -px);
            fp[1] = Math.max(fp[1], px);
            fp[2] = Math.max(fp[2], -py);
            fp[3] = Math.max(fp[3], py);
        }
        return fp;
    }

    /** 障碍物中心为(cx,cy)、半宽hx×半高hy时，车体中心点不能进入的矩形 {中心X, 中心Y, 半宽, 半高}。 */
    private static double[] inflateObstacle(double cx, double cy, double hx, double hy, double[] fp) {
        return new double[]{cx + (fp[0] - fp[1]) / 2, cy + (fp[2] - fp[3]) / 2, hx + (fp[0] + fp[1]) / 2, hy + (fp[2] + fp[3]) / 2};
    }

    /** 收尾修正：按位置与车头误差做比例控制，最小功率克服静摩擦；进入死区的分量输出为0。 */
    private void fineCorrect(double ex, double ey, double distance, double angleError) {
        double px = 0;
        double py = 0;
        if (distance > MOVE_POSITION_DEADZONE_CM) {
            double magnitude = Math.min(MOVE_FINE_MAX_POWER, Math.max(MOVE_FINE_MIN_POWER, MOVE_FINE_KP * distance));
            px = magnitude * ex / distance;
            py = magnitude * ey / distance;
        }
        double turn = 0;
        if (Math.abs(angleError) > MOVE_HEADING_DEADZONE_DEG) {
            double magnitude = Math.min(MOVE_FINE_MAX_POWER, Math.max(MOVE_FINE_TURN_MIN_POWER, MOVE_FINE_TURN_KP * Math.abs(angleError)));
            turn = Math.signum(angleError) * magnitude;
        }
        driveField(px, py, turn);
    }

    /** 在起点、终点与障碍物外扩矩形的四个角之间求最短可通行折线（Dijkstra）。fp为车体四侧距离。 */
    private static java.util.List<double[]> planObstacleFreeRoute(double sx, double sy, double gx, double gy, double[] fp) {
        java.util.List<double[]> boxes = new java.util.ArrayList<>(); // 障碍物：{中心X, 中心Y, 外扩半宽, 外扩半高}，cm。
        boxes.add(inflateObstacle(0, 0, HIVE_OBSTACLE_HALF_X_CM + OBSTACLE_SAFETY_MARGIN_CM, HIVE_OBSTACLE_HALF_Y_CM + OBSTACLE_SAFETY_MARGIN_CM, fp));
        for (double[] c : FLOWER_CENTERS_CM) boxes.add(inflateObstacle(c[0], c[1], FLOWER_HALF_CM, FLOWER_HALF_CM, fp));
        java.util.List<double[]> nodeList = new java.util.ArrayList<>();
        nodeList.add(new double[]{sx, sy});
        nodeList.add(new double[]{gx, gy});
        for (double[] b : boxes) { // 每个障碍物的四个外扩角作为可绕行的拐点。
            nodeList.add(new double[]{b[0] - b[2], b[1] - b[3]});
            nodeList.add(new double[]{b[0] + b[2], b[1] - b[3]});
            nodeList.add(new double[]{b[0] + b[2], b[1] + b[3]});
            nodeList.add(new double[]{b[0] - b[2], b[1] + b[3]});
        }
        double[][] nodes = nodeList.toArray(new double[0][]);
        int n = nodes.length;
        double[] dist = new double[n];
        int[] prev = new int[n];
        boolean[] done = new boolean[n];
        java.util.Arrays.fill(dist, Double.POSITIVE_INFINITY);
        java.util.Arrays.fill(prev, -1);
        dist[0] = 0;
        for (int k = 0; k < n; k++) {
            int u = -1;
            for (int i = 0; i < n; i++) if (!done[i] && (u < 0 || dist[i] < dist[u])) u = i;
            if (u < 0 || dist[u] == Double.POSITIVE_INFINITY) break;
            done[u] = true;
            for (int w = 0; w < n; w++) {
                if (done[w] || !segmentClearOfAll(nodes[u], nodes[w], boxes)) continue;
                double d = dist[u] + Math.hypot(nodes[w][0] - nodes[u][0], nodes[w][1] - nodes[u][1]);
                if (d < dist[w]) { dist[w] = d; prev[w] = u; }
            }
        }
        if (dist[1] == Double.POSITIVE_INFINITY) throw new IllegalStateException("MOVE_To: no obstacle-free route (start inside HIVE or flower clearance, or target blocked)");
        java.util.List<double[]> route = new java.util.ArrayList<>();
        for (int at = 1; at != -1; at = prev[at]) route.add(0, nodes[at]);
        return route;
    }

    /** 线段是否与以原点为中心、半宽h×v的矩形不相交（Liang-Barsky裁剪）。 */
    private static boolean segmentClearOfObstacle(double[] a, double[] b, double h, double v) {
        double dx = b[0] - a[0];
        double dy = b[1] - a[1];
        double[] p = {-dx, dx, -dy, dy};
        double[] q = {a[0] + h, h - a[0], a[1] + v, v - a[1]};
        double t0 = 0, t1 = 1;
        for (int i = 0; i < 4; i++) {
            if (p[i] == 0) {
                if (q[i] < 0) return true;
            } else {
                double r = q[i] / p[i];
                if (p[i] < 0) {
                    if (r > t1) return true;
                    if (r > t0) t0 = r;
                } else {
                    if (r < t0) return true;
                    if (r < t1) t1 = r;
                }
            }
        }
        return t1 - t0 <= 1e-6; // 仅在端点擦到外扩边界（拐点本身）时视为通过；穿过内部才算相交。
    }

    /** 线段是否与所有障碍物矩形都不相交。 */
    private static boolean segmentClearOfAll(double[] a, double[] b, java.util.List<double[]> boxes) {
        for (double[] box : boxes) {
            double[] a2 = {a[0] - box[0], a[1] - box[1]};
            double[] b2 = {b[0] - box[0], b[1] - box[1]};
            if (!segmentClearOfObstacle(a2, b2, box[2], box[3])) return false;
        }
        return true;
    }

    /** 相对转动：正数右转，负数左转，保留 270° / 360° 等完整转角。 */
    public void TURN(double deg) { // deg：相对转角，°；正右负左，270/360 不缩成最短角。
        turn(deg, false);
    }

    /** 转到场地绝对朝向，走最短角；恰好 180° 时右转。 */
    public void TURN_to(double deg) { // deg：场地绝对目标角，°；0 朝 +Y，内部选最短转角。
        turn(deg, true);
    }

    /**
     * 对准当前可见的指定 AprilTag，标签在镜头右侧时右转。
     * 有效偏移点的水平角误差绝对值 < AIM_DEADBAND_DEG 时立即返回 true。
     * 配置了对应HIVE点时，未见指定ID则定位粗瞄，发现有效3D立即精瞄；其他路线未见仍停车。
     * 已识别但3D无效则停车；粗瞄达向仍未见时返回false，不搜索，总时限5s。
     */
    public boolean TURN_Target(int num) { // num：指定 AprilTag ID；保留单形参，偏移与死区在顶部参数中调整。
        try {
            requireRunning();
            stopDrive();
            setAimTarget(num);
            ElapsedTime timer = new ElapsedTime(); // 粗瞄+视觉精瞄共用的总计时器，s，不在切换时重置。
            ElapsedTime coarseSettled = new ElapsedTime(); // 定位粗瞄到方向后的停车等帧计时器，s。
            boolean coarseSettling = false; // 仅粗瞄阶段的连续方向达标状态，不冒充视觉已瞄准。
            while (true) {
                requireRunning();
                if (manualDriveRequested()) { // 瞄准只是辅助：驾驶员一动摇杆就放弃本次自瞄，下一轮循环恢复手动。
                    stopDrive();
                    report("TURN_Target", "manual input interrupt; tag=" + num);
                    return false;
                }
                readSensors();
                if (timer.seconds() > AIM_TIMEOUT_SECONDS) return targetUnavailable(num, "aim timed out");
                if (!aimPointValid) {
                    if (targetSeen || num != hiveFallbackTag) return targetUnavailable(num, visionStatus);
                    double dx = finite(hiveFallbackXcm - x, "HIVE relative X"); // 定位中心到HIVE底部的场地X分量，cm。
                    double dy = finite(hiveFallbackYcm - y, "HIVE relative Y"); // 同一向量的场地Y分量，cm。
                    if (Math.hypot(dx, dy) <= POSITION_TOLERANCE_CM) return targetUnavailable(num, "too close to HIVE ground point to define bearing");
                    double desiredHeading = normalize360(Math.toDegrees(Math.atan2(dx, dy))); // 0朝+Y、顺时针为正，故atan2参数为X、Y。
                    double error = wrap180(desiredHeading - heading); // 粗瞄走最短角，正右负左。
                    if (error == -180) error = 180;
                    if (Math.abs(error) <= HEADING_TOLERANCE_DEG) {
                        stopDrive();
                        if (!coarseSettling) coarseSettled.reset();
                        coarseSettling = true;
                    } else {
                        coarseSettling = false;
                        driveRobot(0, 0, turnPower(error));
                    }
                    report("TURN_Target", String.format(java.util.Locale.US, "mode=POSITION; tag=%d; hive=(%.3f,%.3f)m; h=%.2f deg", num, hiveFallbackXcm / 100, hiveFallbackYcm / 100, desiredHeading));
                    if (coarseSettling && coarseSettled.seconds() >= HIVE_COARSE_WAIT_SECONDS) {
                        return targetUnavailable(num, "HIVE ground direction reached; tag still not visible");
                    }
                    sleep(MOTION_LOOP_MS);
                    continue;
                }
                coarseSettling = false;
                if (aimAligned) {
                    stopDrive();
                    report("TURN_Target", "tag=" + num);
                    return true;
                }
                driveRobot(0, 0, turnPower(aimErrorDeg));
                report("TURN_Target", String.format(java.util.Locale.US, "mode=VISION; tag=%d; error=%.4f deg", num, aimErrorDeg));
                sleep(MOTION_LOOP_MS);
            }
        } catch (RuntimeException error) { // error：STOP 或必需定位异常，结束剩余动作；不是普通目标丢失。
            aborted = true;
            throw error;
        } finally {
            stopDrive();
        }
    }

    private boolean targetUnavailable(
            int num, // 本次尝试对准的 AprilTag ID，仅用于状态显示。
            String reason // 对准不可用的原因文字，仅用于遥测。
    ) {
        stopDrive();
        visionStatus = reason;
        report("TURN_Target", "tag=" + num);
        return false;
    }

    /** 手动输入为场地+Y、场地-X、车身右转；左摇杆方向不随车头改变。 */
    protected final void driveManual(
            double forward, // 场地前后摇杆量，-1～1；正值朝远离观众的+Y，与车头无关。
            double left, // 场地左右摇杆量，-1～1；正值朝红方-X，与车头无关。
            double clockwise // 转向摇杆量，-1～1；正值仍让车身右转。
    ) {
        try {
            requireRunning();
            readSensors();
            driveField(-stick(left) * TRANSLATION_POWER, stick(forward) * TRANSLATION_POWER, stick(clockwise) * TURN_POWER);
            report("MANUAL", "field-relative sticks; forward=+Y, right=+X");
        } catch (RuntimeException error) { // error：当前捕获的异常对象，不是角度误差或调参项。
            aborted = true;
            stopDrive();
            throw error;
        }
    }

    private static double stick(double value) { // value：摇杆原始归一化输入，先检查有限值，再处理死区和限幅。
        finite(value, "joystick input");
        return Math.abs(value) < MANUAL_INPUT_DEADZONE ? 0 : clip(value, 1); // 与自瞄打断共用同一死区，避免轻微漂移误取消自瞄。
    }

    /** 驾驶员是否给出底盘平移/转向输入；自瞄循环用它在每个周期检查是否应让出控制。 */
    private boolean manualDriveRequested() {
        return Math.abs(gamepad1.left_stick_x) >= MANUAL_INPUT_DEADZONE
                || Math.abs(gamepad1.left_stick_y) >= MANUAL_INPUT_DEADZONE
                || Math.abs(gamepad1.right_stick_x) >= MANUAL_INPUT_DEADZONE;
    }

    private void turn(
            double deg, // 请求角度，°；含义由 absolute 决定，正方向均为顺时针。
            boolean absolute // true 为绝对 TURN_to；false 为相对 TURN，不是硬件方向开关。
    ) {
        try {
            requireRunning();
            finite(deg, "TURN angle");
            readSensors();
            follower.updatePose();
            double delta = deg; // 本次需转动的连续相对角，°；绝对模式会换成最短角。
            if (absolute) {
                delta = wrap180(normalize360(deg) - normalize360(heading));
                if (delta == -180) delta = 180;
            }
            double targetHeading = finite(heading + delta, "TURN target"); // 连续目标车头角，°；可超过 360，保留整圈转动。
            if (delta == 0) return;

            ElapsedTime timer = new ElapsedTime(); // 本段动作总计时器；seconds() 单位 s，运行时对象。
            ElapsedTime settled = new ElapsedTime(); // 连续进入容差的计时器；seconds() 单位 s。
            boolean settling = false; // 是否正在连续达标计时；运行时判定状态，勿手改。
            double timeout = Math.min(MOTION_MAX_TIMEOUT_SECONDS, MOTION_BASE_TIMEOUT_SECONDS + Math.abs(delta) / TURN_TIMEOUT_DEG_PER_SECOND);
            String target = String.format(java.util.Locale.US, "h=%.1f deg; delta=%.1f deg",
                    normalize360(targetHeading), delta); // 目标遥测文字；显示绝对朝向与本次相对转角，不参与控制。
            double segmentHeading = Double.NaN; // 当前交给 Pedro turnTo 的分段目标朝向，°；NaN 表示尚未发出。
            while (true) {
                requireRunning();
                if (timer.seconds() > timeout) throw new IllegalStateException("TURN timed out");
                readSensors();
                // 不取最短角：TURN(360) 必须真的转一圈；超过分段角时分段交给 Pedro turnTo。
                double error = targetHeading - heading; // 连续车头角误差，°；正值需右转，不能改为最短角否则会丢整圈。
                if (Math.abs(error) <= HEADING_TOLERANCE_DEG) {
                    if (!settling) settled.reset();
                    settling = true;
                } else {
                    settling = false;
                    if (Double.isNaN(segmentHeading) || Math.abs(segmentHeading - heading) <= HEADING_TOLERANCE_DEG) {
                        segmentHeading = heading + clip(error, TURN_SEGMENT_DEG);
                        follower.turnTo(pedroHeadingRad(segmentHeading));
                    }
                }
                follower.update();
                report(absolute ? "TURN_to" : "TURN", target);
                if (settling && settled.seconds() >= SETTLE_SECONDS) return;
                sleep(MOTION_LOOP_MS);
            }
        } catch (RuntimeException error) { // error：当前捕获的异常对象，不是角度误差或调参项。
            aborted = true;
            throw error;
        } finally {
            endFollowing();
        }
    }

    private void initializeHardware() {
        String[] names = {"leftfront", "leftback", "rightfront", "rightback"}; // 硬件名称数组，顺序左前/左后/右前/右后；必须匹配 DS 配置。
        for (int i = 0; i < motors.length; i++) { // i：电机数组索引 0～3，不是速度或实际端口自动绑定。
            motors[i] = hardwareMap.get(DcMotor.class, names[i]);
            motors[i].setPower(0);
            motors[i].setDirection(i < 2 ? DRIVE_LEFT_DIRECTION : DRIVE_RIGHT_DIRECTION);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        imu = hardwareMap.get(IMU.class, "imu");
        if (!imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                HUB_LOGO_DIRECTION, HUB_USB_DIRECTION)))) {
            throw new IllegalStateException("IMU initialization failed");
        }
        odo = hardwareMap.get(GoBildaPinpointDriver.class, "odo");
        odo.setOffsets(PINPOINT_X_OFFSET_MM, PINPOINT_Y_OFFSET_MM, DistanceUnit.MM);
        odo.setEncoderResolution(PINPOINT_TICKS_PER_MM, DistanceUnit.MM);
        odo.setEncoderDirections(PINPOINT_X_DIRECTION, PINPOINT_Y_DIRECTION);
        odo.resetPosAndIMU();
        follower = new Follower(pedroConstants(), new PedroLocalizer(), new PedroDrivetrain(), PathConstraints.defaultConstraints);
        follower.setMaxPower(1.0);
        java.util.Iterator<VoltageSensor> voltageSensors = hardwareMap.voltageSensor.iterator();
        if (!voltageSensors.hasNext()) throw new IllegalStateException("Control Hub voltage sensor not found");
        batteryVoltage = voltageSensors.next();
        if (shooterRequested) shooter = new Shooter(hardwareMap.tryGet(DcMotorEx.class, "shooter"), hardwareMap.tryGet(DcMotorEx.class, "shooter2"));
        // 不强制其他路线安装相机；读取当前管线，不擅自切换管线编号。
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.setPollRateHz(LIMELIGHT_POLL_HZ);
            limelight.start();
            visionStatus = "current pipeline; AprilTag required";
        }
    }

    private void updatePinpoint() {
        odo.update();
        GoBildaPinpointDriver.DeviceStatus status = odo.getDeviceStatus();
        if (status == GoBildaPinpointDriver.DeviceStatus.READY) return;
        // INIT/START 保留原来的校准等待机制；运行中仅恢复瞬时坏读或 NOT_READY。
        if (!armed && status != GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ) return;
        stopDrive();
        ElapsedTime recovery = new ElapsedTime();
        int retries = 0;
        while (true) {
            if (status == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ) pinpointBadReadCount++;
            else if (status == GoBildaPinpointDriver.DeviceStatus.NOT_READY) pinpointNotReadyCount++;
            else { requireReady(); return; } // CALIBRATING 或其他硬故障不自动恢复。
            if (isStopRequested() || Thread.currentThread().isInterrupted())
                throw new IllegalStateException("STOP requested during Pinpoint recovery");
            if ((!armed && retries >= PINPOINT_BAD_READ_RETRIES)
                    || (armed && recovery.milliseconds() >= PINPOINT_RECOVERY_MS)) {
                requireReady();
            }
            sleep(PINPOINT_RETRY_MS);
            if (isStopRequested() || Thread.currentThread().isInterrupted())
                throw new IllegalStateException("STOP requested during Pinpoint recovery");
            odo.update();
            retries++;
            status = odo.getDeviceStatus();
            if (status == GoBildaPinpointDriver.DeviceStatus.READY) {
                if (armed) {
                    if (recovery.milliseconds() > PINPOINT_RECOVERY_MS) {
                        invalidatePinpointPose();
                        throw new IllegalStateException("Pinpoint recovery timeout; " + pinpointDiagnosis());
                    }
                    try { validateRecoveredPinpointPose(); }
                    catch (RuntimeException error) { invalidatePinpointPose(); throw error; }
                    pinpointRecoveryCount++;
                    RobotLog.ii("FTC-Subcode", "Pinpoint recovered: " + pinpointDiagnosis());
                }
                return;
            }
            if (!armed && status == GoBildaPinpointDriver.DeviceStatus.NOT_READY) return;
        }
    }

    /** 恢复后检查局部位姿是否连续；不能保证检测出所有设备重启。 */
    private void validateRecoveredPinpointPose() {
        double px = finite(odo.getPosX(DistanceUnit.CM), "Recovered Pinpoint X");
        double py = finite(odo.getPosY(DistanceUnit.CM), "Recovered Pinpoint Y");
        double ph = finite(odo.getHeading(AngleUnit.DEGREES), "Recovered Pinpoint heading");
        if (lastPinpointSampleNs == 0) return; // 首次建立位姿或显式 POSE_Reset。
        double dt = Math.max(0, (System.nanoTime() - lastPinpointSampleNs) / 1e9);
        if (Math.hypot(px - lastPinpointX, py - lastPinpointY) > 3 + PINPOINT_RECOVERY_MAX_CM_PER_S * dt
                || Math.abs(wrap180(ph - lastPinpointHeading)) > 5 + PINPOINT_RECOVERY_MAX_DEG_PER_S * dt) {
            invalidatePinpointPose();
            throw new IllegalStateException("Pinpoint pose discontinuity after recovery; " + pinpointDiagnosis());
        }
    }

    private void invalidatePinpointPose() {
        poseReady = false;
        lastRunXcm = lastRunYcm = lastRunHeadingDeg = Double.NaN;
    }

    private void requireReady() {
        if (odo.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            if (armed) invalidatePinpointPose();
            throw new IllegalStateException("Pinpoint not READY: " + odo.getDeviceStatus() + "; " + pinpointDiagnosis());
        }
    }

    /** 报错时附带的诊断信息：坏帧累计、最近电压、飞轮负载和当前阶段，用于判断是通信、供电还是负载干扰。 */
    private String pinpointDiagnosis() {
        return String.format(java.util.Locale.US, "bad reads=%d; not ready=%d; recoveries=%d; battery=%.2f V (last sample); shooter target=%s actual=%s; phase=%s",
                pinpointBadReadCount, pinpointNotReadyCount, pinpointRecoveryCount, batteryVolts,
                shooter == null ? "--" : String.format(java.util.Locale.US, "%.0f", shooter.getTargetRpm()),
                shooter == null ? "--" : String.format(java.util.Locale.US, "%.0f", shooter.getActualRpm()),
                faultPhase);
    }

    private double readYaw() {
        org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles sample = imu.getRobotYawPitchRollAngles(); // 本次 Hub IMU 姿态样本，包含角度和采样时间戳。
        // SDK 读取失败可能返回有限的 0°，仅有时间戳 0 能识别这个占位样本。
        if (sample.getAcquisitionTime() == 0) throw new IllegalStateException("IMU sample is invalid");
        return finite(sample.getYaw(AngleUnit.DEGREES), "IMU yaw");
    }

    private void readSensors() {
        updatePinpoint();
        requireReady();
        batteryVolts = finite(batteryVoltage.getVoltage(), "Battery voltage");
        double px = finite(odo.getPosX(DistanceUnit.CM), "Pinpoint X"); // Pinpoint 启动局部 X，cm；正向为启动时车头前方，测量值。
        double py = finite(odo.getPosY(DistanceUnit.CM), "Pinpoint Y"); // Pinpoint 启动局部 Y，cm；正向为启动时车体左侧，测量值。
        double ph = finite(odo.getHeading(AngleUnit.DEGREES), "Pinpoint heading"); // Pinpoint 本地角度，°、逆时针正；用于换算显示朝向。
        clockwiseRate = -finite(odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES), "Pinpoint angular velocity");
        double yaw = readYaw(); // 当前 Hub 原始 yaw，°、逆时针正；用于连续累加车头角。
        heading = finite(heading - wrap180(yaw - lastYaw), "Accumulated heading");
        lastYaw = yaw;
        x = finite(startXcm + px * initialSin - py * initialCos, "Field X");
        y = finite(startYcm + px * initialCos + py * initialSin, "Field Y");
        double pinpointVx = finite(odo.getVelX(DistanceUnit.CM), "Pinpoint X velocity"); // Pinpoint 本地 X 速度，cm/s；与位置使用相同启动坐标系。
        double pinpointVy = finite(odo.getVelY(DistanceUnit.CM), "Pinpoint Y velocity"); // Pinpoint 本地 Y 速度，cm/s。
        velocityX = pinpointVx * initialSin - pinpointVy * initialCos;
        velocityY = pinpointVx * initialCos + pinpointVy * initialSin;
        pinpointHeading = normalize360(initialHeading - ph);
        lastPinpointX = px;
        lastPinpointY = py;
        lastPinpointHeading = ph;
        lastPinpointSampleNs = System.nanoTime();
        updateVision();
        if (armed && !aborted && opModeIsActive() && !isStopRequested() && !mechanismControlsUpdating) {
            mechanismControlsUpdating = true;
            try { updateMechanismControls(); }
            finally { mechanismControlsUpdating = false; }
        }
        updateShooter();
    }

    private void clearVisionMeasurement() {
        targetSeen = false;
        aimPointValid = false;
        aimAligned = false;
        aimErrorDeg = Double.NaN;
        slantDistanceM = Double.NaN;
        horizontalDistanceM = Double.NaN;
        aimRightM = aimLevelForwardM = aimUpM = Double.NaN;
    }

    /** 每次传感器采样与 INIT 都执行；不需要先按 A，也不会自动转动车轮。 */
    private void updateVision() {
        clearVisionMeasurement();
        if (limelight == null || !limelight.isRunning()) { visionStatus = "camera unavailable"; return; }
        LLResult result; // 本轮相机结果对象；不能把不存在的 3D 位姿当作零距离。
        try {
            result = limelight.getLatestResult();
        } catch (RuntimeException cameraError) { // cameraError：相机通信异常，仅使视觉无效，不妨碍普通手动底盘。
            visionStatus = "camera read failed";
            return;
        }
        if (result == null || !result.isValid()) { visionStatus = "no valid image"; return; }
        long age = result.getStaleness(); // Hub 收到结果后的年龄，ms；不是相机原始帧时间。
        double timestamp = result.getTimestamp(); // 相机自身的帧时间戳原值，变化才重置冻结计时。
        if (age < 0 || age > VISION_MAX_AGE_MS || !Double.isFinite(timestamp)) { visionStatus = "invalid or stale image"; return; }
        if (timestamp != lastVisionFrame) {
            lastVisionFrame = timestamp;
            visionFrameAge.reset();
        } else if (visionFrameAge.seconds() > VISION_FREEZE_SECONDS) { visionStatus = "camera frame frozen"; return; }
        if (aimTargetId < 0) { visionStatus = "select a tag with setAimTarget"; return; }
        LLResultTypes.FiducialResult target = null; // 当前指定 ID 的检测对象；不是画面的默认主标签。
        if (result.getFiducialResults() != null) {
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) { // tag：当前检查的一块标签。
                if (tag != null && tag.getFiducialId() == aimTargetId) { target = tag; break; }
            }
        }
        if (target == null) { visionStatus = "requested tag not visible"; return; }
        targetSeen = true;
        if (!calculateAimPoint(target)) { visionStatus = "3D pose/config invalid; check Full 3D and marker size"; return; }
        aimPointValid = true;
        aimAligned = Math.abs(aimErrorDeg) < AIM_DEADBAND_DEG;
        visionStatus = aimAligned ? "aligned" : "tracking offset point";
    }

    private boolean calculateAimPoint(LLResultTypes.FiducialResult target) { // target：本帧指定标签，提供相机坐标中的 3D 位姿。
        if (!Double.isFinite(AIM_OFFSET_X_CM) || !Double.isFinite(AIM_OFFSET_Y_CM) || !Double.isFinite(AIM_OFFSET_Z_CM)
                || !Double.isFinite(CAMERA_PITCH_DEG) || Math.abs(CAMERA_PITCH_DEG) > 90
                || !Double.isFinite(AIM_DEADBAND_DEG) || AIM_DEADBAND_DEG <= 0) return false;
        Pose3D pose = target.getTargetPoseCameraSpace(); // 标签到相机的位姿；相机轴为右 X、下 Y、前 Z。
        if (pose == null || pose.getPosition() == null || pose.getPosition().unit == null || pose.getOrientation() == null) return false;
        Position position = pose.getPosition().toUnit(DistanceUnit.METER); // 标签中心相对镜头的位置，统一为 m。
        YawPitchRollAngles orientation = pose.getOrientation(); // 标签局部轴到相机轴的 roll/pitch/yaw，不是安装上仰角。
        double roll = Math.toRadians(orientation.getRoll(AngleUnit.DEGREES)); // 标签姿态绕 X 的角度，rad；测量值勿手改。
        double pitch = Math.toRadians(orientation.getPitch(AngleUnit.DEGREES)); // 标签姿态绕 Y 的角度，rad；不是 CAMERA_PITCH_DEG。
        double yaw = Math.toRadians(orientation.getYaw(AngleUnit.DEGREES)); // 标签姿态绕 Z 的角度，rad；按 Rz·Ry·Rx 使用。
        if (!Double.isFinite(position.x) || !Double.isFinite(position.y) || !Double.isFinite(position.z)
                || position.z <= 0 || !Double.isFinite(roll) || !Double.isFinite(pitch) || !Double.isFinite(yaw)) return false;
        // 物理偏移跟随标签的局部轴旋转，不能直接加到相机 X/Y；用户 Y 向上，SDK 标签 Y 向下。
        double offsetX = AIM_OFFSET_X_CM / 100; // 标签局部 X 偏移，m；正值朝标签 +X。
        double offsetY = -AIM_OFFSET_Y_CM / 100; // 标签局部 Y 偏移，m；将用户的向上正值转换为 SDK 向下正值。
        double offsetZ = AIM_OFFSET_Z_CM / 100; // 标签局部法向偏移，m；用于表示不在标签平面的开口点。
        double rolledY = offsetY * Math.cos(roll) - offsetZ * Math.sin(roll); // 先绕标签X后的Y偏移，m。
        double rolledZ = offsetY * Math.sin(roll) + offsetZ * Math.cos(roll); // 先绕标签X后的Z偏移，m。
        double pitchedX = offsetX * Math.cos(pitch) + rolledZ * Math.sin(pitch); // 再绕 Y 后的 X 偏移，m。
        double pitchedZ = -offsetX * Math.sin(pitch) + rolledZ * Math.cos(pitch); // 再绕 Y 后的 Z 偏移，m。
        double aimRight = position.x + pitchedX * Math.cos(yaw) - rolledY * Math.sin(yaw); // 目标点在镜头右方向的分量，m。
        double aimDown = position.y + pitchedX * Math.sin(yaw) + rolledY * Math.cos(yaw); // 目标点在镜头下方向的分量，m。
        double aimForward = position.z + pitchedZ; // 目标点沿镜头光轴向前的分量，m；必须为正。
        if (!Double.isFinite(aimRight) || !Double.isFinite(aimDown) || !Double.isFinite(aimForward) || aimForward <= 0) return false;
        double mountPitch = Math.toRadians(CAMERA_PITCH_DEG); // 镜头安装上仰角转成 rad；无侧倾、底盘水平的假设。
        double levelForward = aimForward * Math.cos(mountPitch) + aimDown * Math.sin(mountPitch); // 投影到水平面的前向分量，m。
        aimErrorDeg = Math.toDegrees(Math.atan2(aimRight, aimForward));
        slantDistanceM = Math.hypot(Math.hypot(aimRight, aimDown), aimForward);
        double rawHorizontal = Math.hypot(aimRight, levelForward); // 镜头到瞄准点的水平距离，未修正，m。
        if (!(rawHorizontal > HORIZONTAL_DISTANCE_OFFSET_M)) return false;
        double scale = (rawHorizontal - HORIZONTAL_DISTANCE_OFFSET_M) / rawHorizontal; // 沿视线缩短固定量，方向不变。
        horizontalDistanceM = rawHorizontal - HORIZONTAL_DISTANCE_OFFSET_M;
        aimRightM = aimRight * scale;
        aimLevelForwardM = levelForward * scale;
        aimUpM = aimForward * Math.sin(mountPitch) - aimDown * Math.cos(mountPitch);
        return Double.isFinite(aimUpM) && Double.isFinite(aimErrorDeg) && Double.isFinite(slantDistanceM) && Double.isFinite(horizontalDistanceM);
        }

    private void updateShooter() {
        if (shooter == null) return;
        boolean pressed = gamepad2.bWasPressed(); // SDK点按事件；INIT/路径结束期间也消费，防跨START意外起转。
        if (!armed || aborted || !opModeIsActive() || isStopRequested()) shooter.stop();
        else if (pressed && shooterGamepadControl) shooter.toggle();
        shooter.update(targetSeen, aimPointValid, aimTargetId, aimRightM, aimLevelForwardM, aimUpM);
    }

    /** 主遥测：当前瞄准目标、飞轮目标/实际转速、当前位姿（x、y 为 cm，方向为 °）。 */
    private void addMainTelemetry() {
        telemetry.addData("当前瞄准目标", aimTargetName(aimTargetId));
        telemetry.addData("当前飞轮目标转速", shooter == null ? "--" : String.format(java.util.Locale.US, "%.0f", shooter.getTargetRpm()));
        telemetry.addData("当前飞轮实际转速", shooter == null ? "--" : String.format(java.util.Locale.US, "%.0f", shooter.getActualRpm()));
        telemetry.addData("当前位姿", String.format(java.util.Locale.US, "x=%.1f  y=%.1f  方向=%.1f°", x, y, normalize360(heading)));
        telemetry.addData("LL Horizontal Distance (m)", aimPointValid ? String.format(java.util.Locale.US, "%.3f", horizontalDistanceM) : "--");
        telemetry.addData("Shooter Camera Range (m)", shooter == null || !Double.isFinite(shooter.getCameraRangeM()) ? "--" : String.format(java.util.Locale.US, "%.3f", shooter.getCameraRangeM()));
    }

    private static String aimTargetName(int id) {
        switch (id) {
            case 30: return "红方积分侧蜂巢（30）";
            case 34: return "红方观众侧蜂巢（34）";
            case 42: return "蓝方积分侧蜂巢（42）";
            case 38: return "蓝方观众侧蜂巢（38）";
            default: return id < 0 ? "未选择" : "标签" + id;
        }
    }

    private void addVisionTelemetry() {
        telemetry.addData("LL Target ID", aimTargetId < 0 ? "not selected" : aimTargetId);
        telemetry.addData("LL Target Seen", targetSeen);
        telemetry.addData("LL Aimed", aimAligned);
        telemetry.addData("LL 3D Valid", aimPointValid);
        telemetry.addData("LL Aim Error (deg)", aimPointValid ? String.format(java.util.Locale.US, "%.4f", aimErrorDeg) : "--");
        telemetry.addData("LL Slant Distance (m)", aimPointValid ? String.format(java.util.Locale.US, "%.3f", slantDistanceM) : "--");
        telemetry.addData("LL Horizontal Distance (m)", aimPointValid ? String.format(java.util.Locale.US, "%.3f", horizontalDistanceM) : "--");
    }

    private void requireRunning() {
        if (!armed || aborted || isStopRequested() || !opModeIsActive()
                || Thread.currentThread().isInterrupted()) {
            throw new IllegalStateException("STOP requested or motion is not initialized");
        }
    }

    private double turnPower(double error) { // error：车头/标签的角度偏差，°；正值表示需要右转。
        return clip(HEADING_KP * error - HEADING_KD * clockwiseRate, TURN_POWER); // 角度环与手动转向共用独立的TURN_POWER上限。
    }

    private void driveField(
            double vx, // 场地 X 功率分量，蓝方为正；无量纲，不是 cm/s。
            double vy, // 场地 Y 功率分量，远离观众为正；无量纲。
            double clockwise // 顺时针转向功率分量，右转为正；无量纲。
    ) {
        requireRunning();
        double radians = Math.toRadians(normalize360(heading)); // 当前车头的弧度值，rad；用于场地到车身的旋转变换。
        double forward = vx * Math.sin(radians) + vy * Math.cos(radians); // 车身前进功率分量，前为正；坐标变换的计算值。
        double left = -vx * Math.cos(radians) + vy * Math.sin(radians); // 车身左移功率分量，左为正；坐标变换的计算值。
        driveRobot(forward, left, clockwise);
    }

    private void driveRobot(
            double forward, // 车身前后功率分量，前为正；尚未应用电机安装反向标定。
            double left, // 车身横移功率分量，左为正；尚未混合到四个轮子。
            double clockwise // 车身转向功率分量，右为正；尚未应用转向反向标定。
    ) {
        requireRunning();
        applyWheelPowers(mixDrive(forward, left, clockwise));
    }

    private double[] mixDrive(double forward, double left, double clockwise) {
        double translationMagnitude = Math.hypot(forward, left); // 平移合成向量的功率长度，防斜推超过独立平移上限。
        if (translationMagnitude > TRANSLATION_POWER) {
            double translationScale = TRANSLATION_POWER / translationMagnitude; // 仅缩放平移，不改转向指令。
            forward *= translationScale;
            left *= translationScale;
        }
        clockwise = clip(clockwise, TURN_POWER);
        // 沿用用户确认的整套标定：右侧 REVERSE，前进与右转取反，左移不取反。
        double f = -forward; // 已按这台车标定取反的前后分量；不是可独立随意翻转的参数。
        double t = -clockwise; // 已按这台车标定取反的转向分量；需与电机方向成套保持。
        double lf = f + left + t; // 左前轮合成功率，尚未按 MAX_POWER 统一限幅。
        double lb = f - left + t; // 左后轮合成功率，尚未按 MAX_POWER 统一限幅。
        double rf = f - left - t; // 右前轮合成功率，尚未按 MAX_POWER 统一限幅。
        double rb = f + left - t; // 右后轮合成功率，尚未按 MAX_POWER 统一限幅。
        double peak = Math.max(Math.max(Math.abs(lf), Math.abs(lb)), Math.max(Math.abs(rf), Math.abs(rb))); // 四轮合成功率的最大绝对值；用于按比例限制所有轮子。
        double scale = Math.max(1, peak / MAX_POWER); // 统一缩小倍率，至少为 1；保持混控比例并限制单轮功率。
        return new double[] {lf / scale, lb / scale, rf / scale, rb / scale};
    }

    private void applyWheelPowers(double[] powers) {
        requireRunning();
        double scale = voltageScale(); // 电压补偿倍率，无量纲；12V 时为 1，电压下降时放大。
        for (int i = 0; i < motors.length; i++) motors[i].setPower(clip(powers[i] * scale, MAX_POWER));
    }

    private double voltageScale() {
        return NOMINAL_VOLTAGE / Math.max(batteryVolts, MIN_COMPENSATION_VOLTAGE);
    }

    private static Pose pedroPose(double xCm, double yCm, double headingDeg) {
        return new Pose(xCm / CM_PER_INCH, yCm / CM_PER_INCH, pedroHeadingRad(headingDeg));
    }

    private static double pedroHeadingRad(double headingDeg) { // 本程序 0° 朝 +Y、顺时针为正；Pedro 为朝 +X 起算的逆时针弧度。
        double radians = Math.PI / 2 - Math.toRadians(headingDeg);
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    private void endFollowing() {
        try {
            if (follower != null) follower.breakFollowing();
        } finally {
            stopDrive();
        }
    }

    /** 位姿由 readSensors 统一维护；Pedro 只读取，不写回定位源。 */
    private final class PedroLocalizer implements Localizer {
        @Override public Pose getPose() { return pedroPose(x, y, heading); }

        @Override public Pose getVelocity() { return new Pose(velocityX / CM_PER_INCH, velocityY / CM_PER_INCH, 0); }

        @Override public Vector getVelocityVector() {
            Vector velocity = new Vector();
            velocity.setComponents(velocityX / CM_PER_INCH, velocityY / CM_PER_INCH);
            return velocity;
        }

        @Override public void setStartPose(Pose pose) { }

        @Override public void setPose(Pose pose) { }

        @Override public void update() { }

        @Override public double getTotalHeading() { return Math.PI / 2 - Math.toRadians(heading); }

        @Override public double getForwardMultiplier() { return 1.0; }

        @Override public double getLateralMultiplier() { return 1.0; }

        @Override public double getTurningMultiplier() { return 1.0; }

        @Override public void resetIMU() { }

        @Override public double getIMUHeading() { return pedroHeadingRad(heading); }

        @Override public boolean isNAN() { return !Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading); }
    }

    /** Pedro 的场地向量经 Subcode 的麦轮混控输出；标定符号与限幅保持不变。 */
    private final class PedroDrivetrain extends Drivetrain {
        @Override public double[] calculateDrive(Vector correctivePower, Vector headingPower, Vector pathingPower, double robotHeading) {
            Vector translation = correctivePower.plus(pathingPower);
            double cos = Math.cos(robotHeading);
            double sin = Math.sin(robotHeading);
            double forward = translation.getXComponent() * cos + translation.getYComponent() * sin;
            double left = -translation.getXComponent() * sin + translation.getYComponent() * cos;
            double counterClockwise = headingPower.getXComponent() * cos + headingPower.getYComponent() * sin;
            return mixDrive(forward, left, -counterClockwise);
        }

        @Override public void updateConstants() { }

        @Override public void breakFollowing() { stopDrive(); }

        @Override public void runDrive(double[] drivePowers) { applyWheelPowers(drivePowers); }

        @Override public void startTeleopDrive() { }

        @Override public void startTeleopDrive(boolean brakeMode) { }

        @Override public double xVelocity() { return velocityX / CM_PER_INCH; }

        @Override public double yVelocity() { return velocityY / CM_PER_INCH; }

        @Override public void setXVelocity(double xMovement) { }

        @Override public void setYVelocity(double yMovement) { }

        @Override public double getVoltage() { return nominalVoltage; }

        @Override public String debugString() { return ""; }
    }

    private void stopAll() {
        try {
            stopDrive();
        } finally {
            try {
                if (shooter != null) shooter.stop();
            } finally {
                stopMotorGroup(intakeMotors);
            }
        }
    }

    private void stopDrive() { stopMotorGroup(motors); }

    private void stopMotorGroup(DcMotor[] devices) { // devices：本轮需尝试全部停车的电机组；一台失败不跳过其余。
        RuntimeException failure = null; // 停车时最后捕获的异常；先尝试停完所有轮子，再报告失败。
        for (DcMotor motor : devices) { // motor：本轮要停止的单个电机对象；可能尚未初始化为null。
            if (motor == null) continue;
            try {
                motor.setPower(0);
            } catch (RuntimeException error) { // error：当前捕获的异常对象，不是角度误差或调参项。
                // 一个设备拒收命令时，仍尝试停止其他轮子。
                failure = error;
            }
        }
        if (failure != null) {
            aborted = true;
            requestOpModeStop();
            throw failure;
        }
    }

    private void report(
            String action, // 当前动作名称，仅供遥测显示，不是运动指令。
            String target // 当前目标说明文字；位置为 m、角度为 °，不参与闭环计算。
    ) {
        addMainTelemetry();
        telemetry.update();
    }

    private static double finite(
            double value, // 待检查的数值；单位由调用处决定，必须不是 NaN 或无穷大。
            String label // 此数值的诊断名称，仅用于故障信息。
    ) {
        if (!Double.isFinite(value)) throw new IllegalArgumentException(label + " must be finite");
        return value;
    }

    private static double normalize360(double deg) { // deg：待归一化角度，°；仅换算显示/方向，不用于删除相对转动圈数。
        return (deg % 360 + 360) % 360;
    }

    private static double wrap180(double deg) { // deg：待取最短差的角度，°；结果在 [-180,180)，整圈 TURN 误差不能用它。
        return (deg % 360 + 540) % 360 - 180;
    }

    private static double clip(
            double value, // 待限幅的有符号输入，当前用于功率或归一化摇杆量。
            double maximum // 允许的正绝对上限，与 value 同单位；不是目标速度。
    ) {
        return Math.max(-maximum, Math.min(maximum, value));
    }
}
