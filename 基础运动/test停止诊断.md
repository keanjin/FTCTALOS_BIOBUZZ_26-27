# test 静默停止：诊断版说明

这版保留持久错误诊断，并修复START时Pinpoint仍在校准就立即退出的问题；不更换运动控制器，也不删除运行中的定位/停车保护。

## 已确认并修复的诊断问题

Subcode过去捕获运行异常后请求STOP，错误只尝试发最后一包遥测，因此Driver Station可能只看到程序停止。现在停车后通过SDK RobotLog记录异常堆栈，并设置带执行阶段的全局错误。正常操作员STOP不会误标成硬件错误；已有的SDK全局错误也不会被清掉或覆盖。

用户提供的启动报错已确认：START时Pinpoint仍为CALIBRATING，旧逻辑立即报错退出。现在只在启动阶段等待CALIBRATING/NOT_READY，最多5秒；READY后才设位置基准、允许动力并进入路线。硬件故障立即退出；运行中丢失READY仍立即停车。这不能证明RB/RT阶段的所有停止也由同一原因引起。

## 上车查看

1. 重新编译、上传当前工程；只在DS重新选test而不更新RC程序，不会用到新诊断代码。备用APK是Robot Controller安装包，只用于Control Hub，不是Driver Station更新包。
2. test按INIT后看：
   - `START Pinpoint Ready`：建议为true再按START。提前按START会停车等待校准完成，最多5秒；屏幕显示`Startup`和`START wait (s)`。
   - `Config intake (expected CH2)`：应为present。预期Control Hub Motor2名称为`intake`。
   - `Config intake2 (expected CH1)`：应为present。预期Control Hub Motor1名称为`intake2`。
   - 名称区分大小写；present只证明查找到此名称/电机类型，不证明物理端口接对。
3. 如果按START或RB/RT后仍停止，记录DS红色错误完整文字，特别是 `Subcode [执行阶段]` 后的异常。
4. 常见阶段含义（启动CALIBRATING已由现场文字确认，其余仍需对应错误）：
   - `START Pinpoint readiness`：查看Pinpoint是否READY、是否仍校准或报告pod故障。
   - `START IMU first sample`：IMU首个样本无效；不能通过删除有效性检查来盲走。
   - `Intake configure intake / intake2`：设备名称/类型查找或配置阶段失败，先核对DS配置。
   - `Intake setPower ...`：写控制器输出阶段失败，需看完整异常与连接。
5. 先不放球、保留机构防护再复测。当前点按 gamepad2 A 启动/关闭飞轮，RT 调用Intake，RB也调用Intake；这些机构操作都可能触发同一吸球硬件错误。若依然没有红字，同时Hub重启、Wi-Fi断开或电池压降，要一并记录，不能直接当作Java异常。

## 本次启动修复的操作

更新RC程序后，在DS菜单执行Restart Robot清掉此前的故障状态，再INIT。校准期间不要推动车体。`Subcode.java`的`PINPOINT_STARTUP_TIMEOUT_SECONDS`默认5.0秒，可调但须大于0；不要靠无限加大时间或删除READY检查掩盖持续故障。整个等待过程不重复resetPosAndIMU，STOP/线程中断均可取消，飞轮与底盘不会提前获得运行授权。

## FAULT_BAD_READ处理

`FAULT_BAD_READ`表示SDK判定本次I2C数据无效，可能是LOCAL_TEST发现无数据/异常值，也可能是在启用CRC时校验失败，不能仅凭此认定飞轮、线缆或供电中的某一项已损坏。SDK可能保留上次好数据，不能拿这个缓存继续驱动。

当前公共读取会先撤销底盘、飞轮和已初始化吸球机构的输出，最多额外重读3次，每次先等10ms；实际耗时还包含I2C读写。重读得到有效状态后继续由原有READY检查决定是否能运行，不关闭SDK数据校验，不重置位置或IMU；连续坏读、硬故障仍停车并保留错误。STOP和线程中断可取消重读。

`Pinpoint Bad Reads`显示本次程序拒绝的坏帧累计数。方法本身不重放旧机构功率，但后续Shooter()调用、持续按住的RT或 gamepad2 点按仍可能重新开启机构。持续坏读仍需断电检查I2C接线、供电及模块状态，软件短重试不能修复硬件通信问题。

最新test已按反馈交换手动平移输入X/Y通道作补偿，保留起点(-165,164.3)cm、180°初始朝向、右摇杆转向，以及用户现场修改的RT/LB和吸球松键停车逻辑。21项手动通道检查（含4项实际起点检查）与全套862项主机检查通过，SDK构建通过；这不是实车轴向已经标定的证明。历史坏读版的6项飞轮手动启停冲突对应旧的每轮自动开轮入口，不能套用到用户已更新的当前入口。最新记录见tests/manual_axis_release_verification.json。

## Pedro状态

已添加官方 `com.pedropathing:core:2.0.5`，MOVE、TURN、TURN_to 现已由 Pedro Follower 执行。位置来自 `PedroLocalizer`（Pinpoint 位置 + Hub IMU 朝向，英寸与弧度换算在适配层内完成），输出经 `PedroDrivetrain` 沿用原麦轮混控与限幅。手动驾驶与 `TURN_Target` 仍是原控制。

## 验证边界

启动回归覆盖提前START后校准完成继续运行、已READY不额外等待、持续校准5秒超时、等待中STOP/线程中断、硬故障立即退出、运行中失去READY立即停车，以及按键在等待期间不能提前开启机构。此前的RB/RT缺设备持久报错测试继续保留。真实SDK编译通过，但未替用户烧录或做实车复测。
