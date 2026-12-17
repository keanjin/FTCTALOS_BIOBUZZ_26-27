# 无硬件 Java 行为测试

无需安装依赖。使用本机 Python 标准库与 Android Studio 自带 JDK：

```bash
python 'E:/FTC/26-27/code/基础运动/tests/run_host_tests.py'
```

- 实际编译、执行 `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/Subcode.java`。
- 生产源码不改动。基础运动测试直接通过构造函数为不同实例传入独立起点；Example/test 集成测试只在临时副本中填写各自的起点常量。编译产物、运行时临时文件全部在 `C:/Users/lenovo/AppData/Local/hermes/cache/scratch/`，退出后清理。
- 先编译并执行 `FixtureSelfTest.java`，检查替身的电机方向、前/左/右转物理积分、时钟、Pinpoint 单位与局部归零、IMU yaw 归零和遥测自动清空。
- SDK 替身只覆盖此程序需要的边界，包括 `getHeadingVelocity(UnnormalizedAngleUnit)`，不取代真实 SDK 编译。IMU 故障同时覆盖 NaN 和 SDK 的有限 0°/时间戳 0 回退；另测 START 首样本无效后恢复及有效的正常零角。
- `pedro_host_support.py`：运行脚本开始时调用 `configure()`，把真实 Pedro 2.0.5 core jar 加入 CLASSPATH，并通过 Java Agent 把 Pedro 的时钟接到仿真时间。`PedroIntegrationContractTest.java` 确认 MOVE 确实启动了真实 Follower，已由 `run_host_tests.py` 调用。
- `MotionBehaviorTest.java` 派生测试路线，执行生产 `MOVE/TURN/TURN_to`（现由 Pedro Follower 执行）；真实类的方法没有被替换。电机模型以已确认右侧 REVERSE 和轮子安装镜像为基础，独立倒解车体速度、积分物理位置，再核对场地终点。
- 覆盖原点与非零起点、起始角 0/45/90/180/270/350/10、四正向和四斜向、负距/零距、转后平移、相对整圈、绝对最短路/180 右转、STOP、INIT 未 READY、读数 NaN/Infinity、I2C 异常、冻结超时、非法参数、每动作停车、路线返回/中断、单电机拒收停车命令，以及完整同帧遥测。
- `python 'E:/FTC/26-27/code/基础运动/tests/test_example.py'` 执行实际 Example 与 Subcode，保留并执行用户当前路线，验证实例起点、结束后持续遥测和 START 前 STOP；不再假定 Example 为空路线。
- `python 'E:/FTC/26-27/code/基础运动/tests/run_vision_tests.py'` 验证指定 ID 左/右/居中、其他主标签干扰、未见/丢失、陈旧和冻结帧、无效角度、相机故障、STOP、摇杆输入中断自瞄、返回后恢复手动。`vision_results.json` 为最近结果。
- `python 'E:/FTC/26-27/code/基础运动/tests/run_teleop_tests.py'` 执行实际 test.java（临时副本填写起点），验证 TeleOp 注册、空摇杆、死区、各轴方向、功率上限、米制遥测和 STOP；原始 NaN 起点必须拒绝启动。`teleop_results.json` 为最近结果。
- `python 'E:/FTC/26-27/code/基础运动/tests/run_aim_point_tests.py'` 执行实际 Java 的偏移点、测距和实时状态逻辑，临时副本仅更改五个视觉标定量（含新增Z法向偏移）；覆盖 cm/m 换算、标签姿态 Rx/Ry/Rz、左右/向上物理偏移、镜头俯仰0/45/90/-45、无效角度、即时0.5°死区、未按 A 的 INIT/手动测距、丢失/冻结清空和转走后取消“已瞄准”。`aimpoint_results.json` 为最近结果。
- 相机 3D 数据均为明确的合成边界样本，不是实车读数。SDK 缺失 3D 数组会返回零位姿；测试要求不能显示假0米。视觉现在按小于0.5°立即完成，不再要求旧的多帧稳定等待；后续冻结仍必须清空实时状态。功率上限从实际 Subcode 的 MAX_POWER 读取，不能把用户标定改回0.35来迁就测试。
- `last_results.json` 是最近真实执行结果；`first_red.json` 保留首次发现生产类缺失的失败证据。返回码非零表示存在失败，计数由测试输出解析并核对，编译失败会明确报告。

## 飞轮速度控制和跨生命周期测试

- `python 'E:/FTC/26-27/code/基础运动/tests/run_shooter_tests.py'`：实际Shooter类；缺参考距离禁止自动距离解算（无标签固定预转另测）、3150RPM/28ticks换算、向量外参、随距变速、角度/出口高度变化不篡改旧标定、连续速度就绪、丢目标按配置预转并在重获后恢复自动调速、不可达/超限拒绝、编码器反向/过速/缺响应及停输出。参数变体只修改临时副本的 `Subcode.java`。新增程序侧PIDF、负原始反馈下超目标减力、低速加力、积分抗饱和、长间隔重置、输出限幅、配置/I/O异常与启停历史清理检查。`shooter_results.json`为真实最近结果。
- `python 'E:/FTC/26-27/code/基础运动/tests/run_shooter_integration_tests.py'`：实际test/Subcode/Shooter；双手柄独立点按、INIT/START积压按键、TURN_Target阻塞内停轮与实时改速、失去Full3D/陈旧/冻结图像、定位故障、STOP、路径返回/异常/中断、单轮停车失败仍停飞轮、同帧遥测，以及普通未启用路线不访问shooter。`shooter_integration_results.json`为最近结果。
- 配置过的测试使用临时副本的**合成1.5m参考距离**；它不是用户实测命中数据，不写回生产源码。生产参考距离为用户提供的约1.11m，并单独验证该参考点回到3150RPM；NaN只作为测试副本中的缺标定边界输入。速度替身是独立的6000RPM一阶合成电机（时间常数0.15s、原始反馈为负），只根据功率随时间演化，不把目标速度伪装成反馈；调用Hub速度环会让测试立即失败。它不是实车电机模型或真实球弹道，测试通过不代表实车PID已整定。
- `first_shooter_red.json`为实现前缺控制器的失败；`first_shooter_start_edge_red.json`为START边界积压点按错误起转的失败，随后共享生命周期中清除START前事件并回归。
- 新增Shooter类已加入所有编译Subcode的主机测试调用；FTC Gradle自动纳入Java源文件，没有增加库。

## 场地驾驶、独立功率与公共接口

- `run_field_drive_tests.py`：实际Subcode，8种起始朝向下的四个场地方向、转动中平移、转向后推前、斜向向量限幅、MOVE/TURN功率。临时副本分别降低平移和转向，证明两个上限独立；不改用户生产值。MOVE 的单轮峰值上限为平移上限加转向修正，因为 Pedro 朝向闭环可能给出小幅修正。`field_drive_results.json`为最近结果。
- `run_robot_api_tests.py`：实际Shooter()/StopShooter()/Intake()，验证pow1=Control2 intake、pow2=Control1 intake2；无目标按配置预转、延迟初始化、重复启动、功率范围/NaN/Infinity、部分初始化/写命令失败、一个停车失败仍停其他组、START前拒绝及STOP/定位故障退出。另覆盖定位粗瞄、可见目标优先、转动途中出现/丢失标签的切换、短角/180度、非零场地坐标、粗瞄等帧/超时与配置元组原子校验。`robot_api_results.json`为最近结果。
- 直接执行当前生产1.11m参数的检查与合成1.5m副本分开，不能把软件归一化或理想替身说成新的实车命中证据。

## 边界

这是理想底盘模型，不含轮滑、惯性、噪声、真实 Hub/死轮延迟；模拟终点容差不能当作实车精度。替身验证不了真实端口接线、SDK 二进制兼容性、APK、烧录或实车安全。上车前仍需真实 SDK 编译，并架空低功率验证方向、坐标和 STOP。
