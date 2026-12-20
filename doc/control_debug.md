# C 板控制与诊断

从输入到执行器的整车流程见 [整车数据链路与控制逻辑](../../doc/vehicle_data_flow.md)。

## 2026-12-11 Pitch 力矩限幅试调

手动和自瞄的 `rate.param.limit_output` 均由 2 提到 3 N·m；此参数同时约束速度 PID 输出和叠加前馈后的总力矩。速度限幅、积分限幅、PID 增益、前馈系数及机械行程保持原值。

本次为出力余量试调，尚未烧录或实测，不能视为自瞄低频抖动已解决。烧录后先回读 `control_info.gimbal.pitch.manual.rate.param.limit_output` 和 `.vision.rate.param.limit_output`，再比较相同小幅动作下 `.output.torque_nm` 是否持续饱和、目标和实测角是否振荡。


## 2026-12-11 Pitch 数据统一入口

运行时数据统一在 `control_info.gimbal.pitch`，不再使用独立的 `pitch_control` 全局变量：

| 路径（前缀均为 `control_info.gimbal.pitch`） | 内容 |
| --- | --- |
| `.target` / `.measure` | 目标和实测角度、角速度，实测编码器位置 |
| `.manual` / `.vision` | 两套串级 PID，含 `.angle.param`、`.rate.param` 和积分等历史状态 |
| `.reference` | 本周期视觉参考角、角速度及角加速度 |
| `.feedforward` | 可调的重力模型系数和等效惯量 |
| `.output` | 分项力矩及最终 `.torque_nm`，单位 N·m |

`gimbal_control_init(GimbalInfo *gimbal)` 初始化指定对象的 PID 和前馈默认值，保持该对象已有目标与反馈。上电 PID 默认值仍在 `config.c` 的 `pitch_pid_defaults`，前馈默认值仍在 `config.h`。本次只调整数据归属，未修改 PID 默认值、控制公式和自瞄目标失效时的控制分支；不代表自瞄抖动已解决。


## 2026-11-26 Fold 加速与起步复测

- Fold 运行速度由 `1.2` 改为 `1.8 rad/s`；收回末段由 `0.10` 改为 `0.20 rad/s`，末段区间由 `0.25` 缩为 `0.15 rad`，仍从剩余 `0.65 rad` 开始减速。
- MIT（电机驱动器的位置与速度控制模式）位置增益由 `32` 改为 `40`，位置误差限制仍为 `0.10 rad`，静止时位置项最大约 `4.0 N·m`。这是针对有动作趋势但抬不起的调参，是否解决实车起步失败尚待复测。
- 到位需连续三帧新电机反馈，重复读取同一帧不计数，离开到位区或重新进入动作时重新累计。
- 按用户要求暂不调整发送周期：上板底盘遥控转发仍为 `5 ms`，Fold 为 `20 ms`，Yaw 为 `1 ms`；下板四轮电流发送为 `1 ms`。周期由用户下次统一决定。
- 复现抬不起时记录 `DM_Fold_Motor.Data.State`、`.Position_Rad`、`.Torque_Nm`、`.last_update_ms`，以及 `control_info.gimbal.fold.output.position_rad`、`.fold.status.settled_samples` 和 `fold_tx_failed`。区分反馈停更、CAN 入队失败、驱动器错误及位置项力矩已顶到上限。异常不自动失能，不自动清除电机故障。
- 先验证抬起能力，再复测收回末段冲击；当前仅完成主机测试和 Debug 固件构建，尚未烧录或实车验收。

## Keil 调试器与 Windows 驱动

- F407 上板用 **J-LINK / J-TRACE Cortex** 和 SEGGER 原厂驱动。H723 下板用 **CMSIS-DAP**，本车已在 5 MHz 下通过烧录校验。
- 如果 Windows 能识别 J-Link，但 Keil 和 J-Link Commander 都打不开它，在设备管理器检查 J-Link 的 **USB 调试接口**。本机该接口的硬件 ID 为 `USB\VID_1366&PID_0105&MI_02`。如果绑定了 `emberprobe-winusb.inf`，将该接口切回匹配硬件 ID 的 SEGGER `jlink.inf`，再用 Commander 确认能打开探针，然后进入 Keil 的 **Debug → Settings** 检查 **SW Device**。Windows 分配的 `oem*.inf` 编号因机器而异。
- 用 Keil 调试上板时，保留 J-Link 的 SEGGER 原厂驱动。在其他工具提示为该接口替换 USB 驱动时，先核对当前所需的调试工具。

## 云台 IMU 热态零偏校准

停机并保持云台静止，在 EmberProbe Live Watch 或 Keil Watch 将 `ins_calibration.request` 写为 `true`。INS 任务会消费并清零该请求。上电时自动从本板 Flash 恢复零偏。Flash 无有效记录时，温控和采样仍继续，姿态在首次校准成功后开始发布。

| 调试变量 | 操作与含义 |
| --- | --- |
| `ins_calibration.request` | 写 `true` 发起一次校准。 |
| `ins_calibration.state` | `0` 空闲，`1` 预热，`2` 采样，`3` 保存并应用成功，`4` 校准失败，`5` 保存失败，`6` 仅读模式缺少有效记录，`7` 禁止人工校准。 |
| `ins_calibration.accepted_windows` | 已通过质量检查的窗口数，目标为 6。 |
| `ins_calibration.window_samples`、`ins_calibration.total_samples` | 当前窗口和本次累计的有效样本数，每个窗口 5000 点。 |
| `ins_calibration.gyro_std_rad_s` | 最近一次完整窗口的三轴角速度标准差，单位 rad/s。 |
| `ins_calibration.saved`、`ins_calibration.temperature_c` | 当前是否使用已保存的零偏，以及 BMI088 温度，单位 °C。 |

温度在 `40 ± 2°C` 内连续稳定 10 秒后开始采样。运动或噪声超限会重采当前窗口，温度离开范围会清空本轮进度并重新温稳。沿用 C 板实测门限，三轴角速度标准差上限为 `0.02 rad/s`。整轮请求最多 120 秒，单段采样最多 60 秒，每个窗口最多尝试 15000 点。

六个合格窗口的均值等权平均。写入 Flash 并回读校验通过后，固件更新 `BMI088_Info.Offsets_Gyro_X/Y/Z`。失败时继续使用原有零偏。F407 原有记录可继续读取，交替使用扇区 10 和 11。Keil 下载选择 **Erase Sectors**，以保留这两个扇区中的校准记录。

2026-12-15：保存期间只将加热 PWM 暂时置零，保留温控 PID 的维温输出和误差历史，下一次有效温控更新继续计算。保存失败也保留该状态；传感器异常或解算故障仍关闭加热并清空温控 PID。此调整用于减少保存后的重新升温过程，实际温降需上板复测。

默认启用六轴 VQF。INS 使用 DWT 实测时间间隔，视觉 SP 帧从 `ins_info.imu.quaternion` 读取同一姿态的四元数，数组顺序为 `[w,x,y,z]`。校准保存后，VQF 清除旧的残余偏置估计并保留姿态。可观察 `vqf_info.bias`、`vqf_info.restDetected`、`vqf_info.fault`、`ins_info.valid` 和 `ins_info.last_update_ms`。

在 `config.h` 中按使用场景选好两项默认值，再重新编译。

| 场景 | `INS_ALGORITHM_DEFAULT` | `IMU_CALIBRATION_MODE_DEFAULT` |
| --- | --- | --- |
| 首次校准或需要重校 | `INS_ALGORITHM_VQF` | `IMU_CALIBRATION_FLASH_CALIBRATE` |
| 已校准，日常使用保存值 | `INS_ALGORITHM_VQF` | `IMU_CALIBRATION_FLASH_ONLY` |
| 用同一份已保存零偏对比 EKF | `INS_ALGORITHM_EKF` | `IMU_CALIBRATION_FLASH_ONLY` |
| 直接使用实测的固定零偏 | 任选 VQF 或 EKF | `IMU_CALIBRATION_FIXED_OFFSET` |

固定模式需要定义本板实测的 `IMU_FIXED_GYRO_OFFSET_X_RAD_S`、`IMU_FIXED_GYRO_OFFSET_Y_RAD_S` 和 `IMU_FIXED_GYRO_OFFSET_Z_RAD_S`。构建参数 `INS_ALGORITHM` 和 `IMU_CALIBRATION_MODE` 可以覆盖对应默认值。

调试控制轴时，`ins_info.control.angle_rad` 和 `ins_info.control.angle_deg` 分别提供映射后的弧度和度，字段为 `pitch`、`yaw`、`roll`。两组数据来自同一次姿态更新。`ins_info.imu.euler_zyx_rad` 仍是 IMU 坐标系的标准欧拉角。

## 代码分工

- `User/App/Task/control_task.c`：根据控制模式计算 Pitch、Yaw 和 Fold 控制结果，不另存输出副本。`control_get_output()` 直接复制 CAN 需要的字段。
- `User/App/Task/can_task.c`：读取一份完整的控制结果并发送，不改写 `control_info`。任务周期 1 ms，底盘遥控转发周期 5 ms。
- `User/Bsp/bsp_can.c`：按 CAN ID 解包电机反馈。在调试窗口查看对应电机的 `Data`。

上电从零输出开始。F407 收到有效遥控数据后，按[遥控器拨杆模式](../../doc/remote_control_guide.md)更新 `control_info.mode.vehicle` 和 `vision_control.status.requested`。右下时左上原地展开、到位后允许自瞄，左中原地折叠、到位后也允许自瞄，两档四轮电流为零、Yaw 保持使能。无有效视觉目标时，右摇杆横向可调节 Yaw；有效视觉目标接管时采用视觉航向。双下整车失能。左拨杆下位时，右上原地展开，右中原地折叠，均保留手动 Yaw。

## 调试器观察项

在 Watch 查看 `control_info.mode.input` 和 `control_info.gimbal.pitch.status.mode` 了解当前模式。电机反馈查看各电机的 `Data`，遥控数据查看 `remote_ctrl`。Pitch 编码器相对零点的角度看 `control_info.gimbal.pitch.measure.position_rad`。

| 观察量 | Watch 路径 |
| --- | --- |
| Pitch 角度目标、速度环目标 | `control_info.gimbal.pitch.target.angle_deg`、`control_info.gimbal.pitch.target.rate_rad_s` |
| Pitch 实测角、实测角速度 | `control_info.gimbal.pitch.measure.angle_deg`、`control_info.gimbal.pitch.measure.rate_rad_s` |
| Pitch 角度误差 | `control_info.gimbal.pitch.target.error_deg` |
| Fold 最终端点、实测位置及位置误差 | `control_info.gimbal.fold.target.position_rad`、`control_info.gimbal.fold.measure.position_rad`、`control_info.gimbal.fold.target.error_rad` |
| Fold 本周期发给驱动器的指令 | `control_info.gimbal.fold.output`，先看 `.mode` 判断位置或力矩字段是否生效 |

计算出现数值错误时保留该电机最近一次有效输出。CAN 每轮直接读取一份完整控制结果后发送。控制任务优先级为 4，高于 CAN 的 3，计算过程不主动阻塞；读取使用短临界区，避免复制时发生切换。调整任务优先级或在控制计算中增加阻塞操作时，需重新检查这项约束。

F407 使用最后一帧有效的 DR16 数据。Watch 用 `remote_ctrl.frame_sequence` 确认有没有收到新帧。新的手动拨杆命令要等到接收机送来有效帧才会生效。

### 旧版试车代码

当前 F407 固件已移除试车入口。[试车调度](../tests/bench/control_test.c) 和 [Pitch 试验](../tests/bench/pitch_test.c) 位于 `tests/bench/`，供主机回归使用。下述采样格式仅用于解读旧固件记录。

### Pitch 重力前馈与小陀螺对照

[MCU 调试 API 接入](../../doc/mcu_debug_api.md)说明 EmberProbe 和第三方 AI 的调用方式。

展开时用实测 Pitch 角计算 `-control_info.gimbal.pitch.feedforward.extended_gravity_cos_nm * cos(角度) + control_info.gimbal.pitch.feedforward.extended_gravity_sin_nm * sin(角度)`，单位 N·m。余弦系数主要调整水平附近，正弦系数增大时会加强抬头侧补偿、减弱低头侧补偿。两个默认值从遥控停稳记录估算，实车复测时每次只改一个。折叠及过渡仍用 `control_info.gimbal.pitch.feedforward.folded_gravity_nm`。速度环增益看 `control_info.gimbal.pitch.manual.rate.param`。

| Watch 变量 | 用途 |
| --- | --- |
| `control_info.gimbal.pitch.output.feedback_nm` | 速度环给出的反馈力矩 |
| `control_info.gimbal.pitch.output.gravity_ff_nm` | 实际参加求和的重力前馈力矩 |
| `control_info.gimbal.pitch.output.accel_ff_nm` | 视觉加速度前馈力矩，总限幅前的值 |
| `control_info.gimbal.pitch.feedforward.inertia_kg_m2` | 等效惯量系数，默认 0，未标定；单位 kg·m² |
| `control_info.gimbal.pitch.target.reference_rate_rad_s` | 接入速度环的视觉角速度前馈，失效或受限时回零 |
| `control_info.gimbal.pitch.target.accel_rad_s2` | 接入力矩前馈的目标角加速度，单位 rad/s² |
| `control_info.gimbal.pitch.vision.rate.Target` | 视觉分支速度环的目标，角度环输出与速度前馈相加后限幅 |
| `control_info.gimbal.pitch.output.torque_nm` | 最终输出，已经过总力矩和编码器限位 |

视觉有效时，速度环目标为“角度环输出 + 目标角速度”；总力矩为“速度环反馈 + 重力补偿 + 等效惯量 × 目标角加速度”，之后统一限幅。加速度与反馈沿用同一正方向，正的惯量系数产生同向加速力矩。目标限位会截掉向外的速度、加速度；释放控制、断流或退出视觉后不再施加加速度前馈。手动模式不使用该项。

2026-12-08：Pitch 手动、视觉总力矩限幅均为 ±2.0 N·m；抬头目标限制在 -0.28 rad，最终向外力矩截断仍在 -0.29 rad。角度环 Ki 为 0，速度环 Ki 为 0.04、积分限幅为 5。现有遥控 CSV 的视觉前馈一直为零，不能用于确定惯量系数。联调时先核对视觉速度和加速度的单位、正方向，再根据动态记录调整惯量，不能由静止重力力矩推算惯量。

2026-12-15：实车反馈关闭速度环积分后 Pitch 小幅摆动消失。手动、视觉速度环 Ki 均由 `0.04` 降至 `0.004`，原始积分累加值限幅由 `5` 提至 `50`，最大积分力矩仍为 `0.2 N·m`。保持 P、D、总力矩限幅和重力补偿原值，先验证固定目标下的摆动及稳态误差收敛；这是待实车复测的试调值。

旧试车固件每 20 ms 写入一帧到 `pitch_debug_samples`，有效帧数由 `pitch_debug_sample_count` 给出。缓冲区容纳 1000 帧，新试验开始时清空计数。

每帧 36 字节，小端排列，可用 Python 格式 `<II7f` 解析。字段依次为 `elapsed_ms`、`phase`、`target_deg`、`angle_deg`、`gyro_rad_s`、`pid_nm`、`gravity_ff_nm`、`output_nm`、`fold_position_rad`。基地址从本轮 ELF 的 `pitch_debug_samples` 符号取得。

旧版阶跃记录包含相对水平基准的双向 8° 变化。用缓冲区中的 `target_deg`、`angle_deg` 和 `output_nm` 比较双向超调、停稳时间和力矩限幅。

## INS 数据不更新

在 Watch 查看 `ins_info.valid`、`ins_info.last_update_ms` 和姿态角。若姿态停止更新，可查看 `BMI088_Info.valid`、温度和原始采样。

坏帧不再删除 INS 任务，也不阻止下一次读取；有效帧恢复后继续发布姿态。初始化仍由原启动流程负责；异常下维持任务循环，不额外增加周期性重新初始化。`last_update_ms` 仅在姿态成功更新时刷新，不用旧数据冒充新数据。此处不新增电机失能条件。

本次现场排查和修复依据见 [INS 停止更新记录](ins_debug_20261117.md)。

## 当前范围

F407 的 `0x310` 按原格式发送摇杆、拨杆和帧序号。字节 6 的 bit4 表示收到过有效遥控帧，H7 继续按帧序号判断数据是否更新。

## Pitch 和折叠轴联调

2026-12-01：折叠到位后 Pitch 继续保持 IMU 双环使能，摇杆中位保持目标，纵向输入可调整目标；折叠侧软限位继续生效。Fold 到位仍释放为零力矩，手动关闭整车时 Pitch 按原逻辑清零。

上电默认值定义在 [config.c](../User/App/config.c)。在线调参在 EmberProbe 中选择 F407 的 ELF，再添加实际要改的字段，例如 `control_info.gimbal.pitch.manual.rate.param.limit_output`。

| 环路 | Watch 参数路径 | 上电默认值 |
| --- | --- | --- |
| Pitch 手动角度环 | `control_info.gimbal.pitch.manual.angle.param` | `pitch_pid_defaults.manual.angle` |
| Pitch 手动角速度环 | `control_info.gimbal.pitch.manual.rate.param` | `pitch_pid_defaults.manual.rate` |
| Pitch 视觉角度环 | `control_info.gimbal.pitch.vision.angle.param` | `pitch_pid_defaults.vision.angle` |
| Pitch 视觉角速度环 | `control_info.gimbal.pitch.vision.rate.param` | `pitch_pid_defaults.vision.rate` |
| 折叠轴达妙 MIT 增益 | `fold_mit_param.kp`、`.kd`、`.retract_end_kd` | `fold_mit_defaults` |
| 折叠轴控制模式 | `fold_control_mode`，`0` 为纯 MIT 角度单环，`1` 为双环 | `FOLD_CONTROL_DEFAULT`，当前为纯 MIT |
| 折叠轴双环 | `fold_cascade_param` 的位置增益、速度增益和力矩上限 | `fold_cascade_defaults` |
| 折叠轴共用速度 | `fold_motion_param.run_speed_rad_s`、`.retract_end_speed_rad_s`、`.retract_slow_distance_rad`、`.retract_end_distance_rad` | `fold_motion_defaults` |
| IMU 温控 | `imu_temp_pid.param` | `imu_temp_pid_defaults` |

参数字段统一用小写，例如 `.param.kp`、`.param.ki`、`.param.kd`。上电重新加载默认值。下板入口见 [H723 调参路径](../../h723_chassis/doc/gimbal_chassis_link.md#只连接下板调-yaw)。

- Pitch DM4310 使用 F407 CAN1，控制帧 `0x02`，反馈帧 `0x12`。角度环使用 `ins_info.control.angle_deg.pitch`，速度环使用 `ins_info.imu.gyro_rad_s[0]`。电机编码器用于约束目标角和截断越限方向的力矩。调试时对照 `DM_Pitch_Motor.Data.Position_Rad`、`control_info.gimbal.pitch.manual.rate.Output` 和 `control_info.gimbal.pitch.output.torque_nm`。
- Pitch 手动、视觉总力矩上限均默认为 `2.0 N·m`，展开时水平重力补偿默认 `0.78 N·m`。右摇杆纵向中位死区为 `±10` 原始计数。Fold 电机使能并收回时，以及折叠到位后，Pitch 的低头软限位使用折叠水平实测编码器位置。其余状态使用展开低头软限位。
- Fold 收回时，编码器限位只约束新的摇杆输入和可输出的力矩，已设的 IMU 目标角会保留。若实际角度仍需低头、且编码器挡住低头力矩，暂时取消抬头方向的重力补偿，速度环仍可提供阻尼。
- 折叠 DM4340 的 CAN1 反馈 ID 为 `0x13`。两种模式共用运行速度和收回减速曲线。纯 MIT 用该速度推进位置目标，驱动器按位置误差和速度阻尼计算力矩。双环用该速度限制位置外环生成的目标速度，再按速度误差计算限幅力矩，通过 MIT 帧的力矩字段发送。双环调试时对照 `control_info.gimbal.fold.output.velocity_rad_s`、`DM_Fold_Motor.Data.Velocity_RadPS` 和 `control_info.gimbal.fold.output.torque_nm`。
- 上板每 5 ms 发 `0x310` 遥控报文，每 1 ms 发 `0x311` Yaw 目标角和 IMU 反馈，下板计算力矩。跟随和小陀螺档都用 `ins_info.control.angle_deg.yaw` 保持云台航向，右大摇杆横向修改目标，松杆后保持最后的目标角。电机实测位置参见[电机参数与标定](../../doc/motor_parameters.md)。
- Watch 可直接看 `Send2Chassis_TxFrame`、`Yaw_To_Chassis_TxFrame`、`Shoot_TxFrame`、`Pitch_TxFrame` 和 `Fold_TxFrame`。展开 `header` 和 `Data` 核对待发报文，入邮箱失败累计见 `can_diagnostics[0..1].tx_failed`。需要确认帧已上总线时，用 CAN 分析仪抓帧。

## 三台 M2006 摩擦轮与拨弹（CAN2 0x200）

C 板 CAN2 控制帧 `0x200`：字节 `0-1` 为 ID1、`2-3` 为 ID2、`4-5` 为 ID3，对应三台摩擦轮；`6-7` 为 ID4，对应拨弹。反馈 ID 依次为 `0x201~0x204`。

| 输入 | 行为 |
| --- | --- |
| 右拨杆上且左拨杆有效，或左上右中、左中右中 | 三台摩擦轮按 8500 转子 RPM 闭环，拨弹由左拨轮触发，两档发射逻辑相同 |
| 左上右下、左中右下且自瞄接管 | 三台摩擦轮预转至 8500 转子 RPM；视觉请求还受拨轮持续人工授权、重锁和三轮在线及首次达速锁定互锁约束 |
| 左下右中，或右下未接管 | 拨弹立即零电流；在线摩擦轮以零转速制动，转速绝对值 ≤ 1000 RPM 后零电流、PID 复位 |
| 左拨轮 `rc.ch[4] >= 66` | 非自瞄档按目标弹频闭环，当前默认 10 Hz（2700 转子 RPM）；保持开关关闭时松开回零；打开时按下方保持规则 |

2026-12-08 停火互锁：Pitch 未就绪、Pitch 重锁期间及重锁完成当拍、Yaw 重锁保持期间，不传递视觉开火请求。自瞄模式还必须持续按住拨轮（`rc.ch[4] >= 66`）；松开仅撤销拨弹请求，保留跟踪与摩擦轮待机。三台摩擦轮均须在线；首次带方向的转速误差不超过目标的 10% 且连续保持 50 ms 后锁定拨弹许可，之后连发掉速不再撤销。任一路反馈离线或退出自瞄时清除，恢复后重新确认。这是停火互锁初值，尚未实机验证，不含本地角差放行逻辑。

云台接管超时为 `VISION_TARGET_TIMEOUT_MS` 300 ms，开火收帧时限为 `VISION_FIRE_TIMEOUT_MS` 100 ms。拨杆离开右下、双下、回包释放或超过 100 ms 未更新后撤销视觉拨弹请求；软件在下一控制周期更新，CAN 发送及机械停转另有延迟，不能把请求撤销等同于瞬间停转。观察 `shoot_control.status` 中的 `operator_authorized`、`friction_ready` 和 `friction_timing`，重锁状态看 `control_info.gimbal.pitch.status.relock_pending`、`.yaw.relock.hold`。手动与视觉的当前许可及松手行为见下方“掉速观察与拨弹保持”。

Watch 观察 `shoot_control.status`、`.target`、`.measure`、`.output.send_value[0..3]`；调参看 `shoot_control.speed_pid[i].param`、`.Output` 和 `.Integral`。四路反馈都应在 `shoot_control.measure.online` 里先确认，离线的那一路输出为 0。

2026-11-28：仅三台摩擦轮采用独立比例制动：失能切换时复位运行 PID，制动电流为 `-SHOOT_FRICTION_BRAKE_KP × 实际转速`，受 `SHOOT_FRICTION_BRAKE_LIMIT` 限幅。转速绝对值不高于 `SHOOT_FRICTION_STOP_RPM` 或反馈离线后释放电流，直到重新使能才允许下一次制动，避免阈值附近反复启停。初始制动系数为 0.5、电流指令上限为 2000、释放阈值为 1000 RPM；剩余低速由阻力消散。实机观察停转时间及有无反转，再调整这些参数。松扳机后的拨弹行为由 `shoot_feeder_hold_enabled` 决定，见下方保持规则。

摩擦轮和拨弹方向在 [shoot_control.c](../User/App/Module/shoot_control.c) 的 `shoot_direction` 中设置，实测反转时把对应项改成 `-1`。电流上限由 `config.c` 中 `shoot_friction_pid_defaults` 和 `shoot_feeder_pid_defaults` 的 `limit_output` 控制，当前均为 `10000`。当前摩擦轮目标为 8500 转子 RPM，拨弹默认 10 Hz（2700 转子 RPM）；弹频换算按 36:1 减速和八槽拨盘计算。

下板每 10 ms 通过 CAN1 `0x312` 回传 Yaw 就绪状态，状态变化时立即发送。上板 Watch 用 `control_info.gimbal.lower_yaw_status_online` 判断状态有没有持续更新，用 `control_info.gimbal.lower_yaw_ready` 判断下板是否就绪。未收到状态、状态超过时限（35 ms）或下板报告未就绪时，撤销视觉拨弹请求，视觉跟踪继续运行。

## 2026-12-16 掉速观察与拨弹保持

当前默认只观察：`shoot_feeder_hold_enabled=false`，松开请求仍撤销拨弹目标。新增状态含义：

| `shoot_control.status.feeder_state` | 含义 |
| --- | --- |
| `SHOOT_FEEDER_IDLE`（0） | 不请求拨弹；目标为零不等于机械已经停稳 |
| `SHOOT_FEEDER_RUN`（1） | 有效请求正在拨弹 |
| `SHOOT_FEEDER_HOLD`（2） | 正常结束请求后限时保持拨弹，仅开关为 true 时进入 |

控制层用 `ShootRequest` 分开发弹请求与运行许可。视觉 `run_permit` 保留 100 ms 收帧时限、Pitch/Yaw 就绪及重锁检查，跟踪模式也可有许可，但没有开火请求。模式、手动/视觉来源或 DR16/图传切换时先取消旧周期，本周期不直接重启。手动和视觉均要求输入有效、三轮及拨弹在线、弹频有限且大于零；手动仍不增加首次达速锁定。

先采这些量：

| Watch 变量 | 用途 |
| --- | --- |
| `shoot_control.status.load_count` / `.load_event` | 候选负载次数／本周期事件 |
| `shoot_control.status.load_armed` | 轮速恢复后已准备检测下一次掉速 |
| `shoot_control.status.last_load_ms` | 最近一次事件的 MCU 时间，ms |
| `shoot_control.measure.friction_average_rpm` | 三轮按各自目标方向归一化的平均转子转速 |
| `shoot_control.measure.feeder_angle_deg` / `.last_load_angle_deg` | 当前／事件发生时的拨弹输出轴角度，deg；拨弹正向为正，沿用驱动 ±180° 回绕，不是标定槽位；角度有效性另看拨弹在线状态 |
| `shoot_control.status.fire_request` / `.run_permit` / `.trigger` | 原始请求／含本地反馈的运行许可／两者同时有效的请求 |

三轮回到目标减约 1.18% 后使能检测，随后低于目标减约 3.53% 记一次负载事件；8500 RPM 下分别约 100、300 RPM。三轮离线或摩擦轮关闭时撤销检测准备，退弹及解卡恢复期间不检测；普通停拨弹后的负载事件仍记录，便于核对延迟入轮。它不等于准确发数、出膛确认或固定停止相位。

确认空转、正常带弹、连发和卡弹录波中的误检、漏检后，再用 Watch 将 `shoot_feeder_hold_enabled` 写为 true。只有当前运行周期内、非解卡且拨弹反馈仍为正向的事件可用于结束保持，启动当拍旧事件不会结束新周期。最近有效事件后 15 ms 内正常松手直接撤销请求；否则进入 HOLD，等事件或从进入 HOLD 起最多 400 ms 后目标回零。重新请求回 RUN，下次释放重新计时；关闭开关时取消 HOLD。

运行许可失效、输入或电机离线、视觉超时/释放/重锁、G 关闭、来源切换，以及解卡期间请求撤销，都优先取消保持。保持中刚进入解卡也在同周期撤销保持。卡弹模块、速度 PID 和原有电流限幅继续使用；零目标下仍可能有制动电流。

分析停止位置时，继续同步采集 `shoot_control.measure.feeder_angle_deg`、`.measure.feeder_rpm`、`.target.feeder_rpm` 和 `.status.feeder_state`，保留同一时间轴。先找拨弹目标由非零变零时的角度，再找实际转速随后连续接近零时的角度，比较制动行程；两者不是同一个“停转角度”。离线分析先处理输出轴 ±180° 回绕，剔除反馈离线区间，再按实际转速噪声确定低速阈值与持续时间。本轮不新增在线停稳判定或停止角度字段。

本轮主机测试与固件编译不能证明负载识别准确率、实际发数、停止位置或散布改善。15 / 400 ms 为试验初值；上板验收看首末发及首撞弹群，不承诺每次一发或槽位定位。

## Keil Watch 显示不更新

调试模式下勾选 **View → Periodic Window Update**，再运行程序。原始 F4 模板开启了该选项，迁移工程此前为关闭，容易把 Watch 的旧显示误认为程序未更新。已将工程默认值设为开启。

2026-11-17 再次直接读取板上内存，INS 更新时刻由 221153 增至 223083 ms，遥控帧序号由 182 回绕至 64，遥控在线，串口配置检查为 true；与截图中停留的零值不同。该次 Flash 与当前 Keil AXF 一致，排除了调试符号地址错配。

## 控制链路命名（2026-11-26）

函数采用模块前缀和小写下划线：`task` 表示任务入口，`init` 表示初始化，`update` 表示更新状态或控制计算，`get` 表示读取数据，`pack` 表示组包，`send` 表示通信发送。

| 入口或函数 | 职责 |
| --- | --- |
| `control_task()` | 初始化后依次更新整车模式、姿态和控制输出 |
| `control_mode_update()` | 根据拨杆更新整车模式和控制模式 |
| `vehicle_mode_select()` | 将左右拨杆组合转换为整车模式 |
| `gimbal_behaviour.c` | 按整车模式及折叠状态选择 Fold 请求和 Pitch 模式 |
| `gimbal_mode_update()` | 更新云台模式、衔接 Pitch 和 Yaw 目标角，并在切换控制分支时重置 Pitch 双环 |
| `gimbal_measure_update()` | 刷新云台惯导和 Pitch 编码器反馈 |
| `gimbal_target_update()` | 生成 Pitch 和 Yaw 目标并处理重连 |
| `gimbal_output_update()` | 计算 Pitch 闭环输出，供 CAN 任务发送 |
| `gimbal_fold_mit_update()` / `gimbal_fold_cascade_update()` | 更新 Fold 的 MIT 位置指令或双环力矩指令；MIT 为驱动器位置与速度控制模式 |
| `control_get_output()` | 直接复制 CAN 所需字段，不另存共享输出副本 |
| `can_task()` | 按原周期发送控制结果和板间遥控数据 |
| `can_remote_frame_encode()` | 组包板间遥控帧 `0x310` |

控制计算中不主动阻塞，控制任务优先级 4 高于 CAN 的 3；`control_get_output()` 在短临界区复制数据。修改这些调度条件时需重新检查完整性。没有旧名包装或兼容宏，调用处和测试直接使用新名。类型、成员及 Watch 路径本轮不改。

## 2026-11-27 拨弹弹频调试

按 M2006 原装减速器 36:1、输出轴直连八槽拨盘计算，弹位频率 Hz = 转子 RPM / 270。每个弹位为输出轴 45°、转子 4.5 圈。2 / 5 / 10 / 15 / 20 Hz 分别对应 540 / 1350 / 2700 / 4050 / 5400 转子 RPM。

Watch 写入 `shoot_feeder_rate_hz` 设置弹频，当前默认 10，重启恢复源码默认值。使用现有展开模式及拨轮触发。观察 `shoot_control.target.feeder_rate_hz`、`.target.feeder_rpm`、`.measure.feeder_rpm`、`.measure.feeder_rate_hz`、`.measure.online[3]` 与 `.output.send_value[3]`。反馈换算频率取速度绝对值，离线显示零，方向仍看带符号的 RPM。此频率只反映拨盘经过弹位的速度，实际出弹需另行测量。

速度环参数使用 `shoot_control.speed_pid[3].param`，建议空盘从 2 Hz 起，观察反馈跟随、电流和积分后逐步提高。负数或非有限弹频使目标转速回零，速度环仍运行。当前连续速度模式尚无单槽定位和裁判系统热量联动，表中高弹频仅为运动学换算。

### 2026-12-08 卡弹退弹衔接

退弹目标改为输出轴 22.5°（半个弹位）。堵转判据及确认时间不变；反转速度上限保留 5000 转子 RPM，同时按剩余角度的制动距离降低末端目标速度。减速度初值为 80000 RPM/s，实际制动能力和惯性多退量待带弹采样验证，不能将目标角度等同于实际停止角度。

退够角度、反向堵转或换向/反转超时后，进入制动状态，目标速度为零、电流指令限幅 5000。实测转速绝对值不大于 150 RPM 时立即进入正转恢复阶段，无固定等待；正转目标按 108 RPM/ms 爬升，约 50 ms 达到 5400 RPM。正转恢复及正常拨弹沿用电流指令限幅 10000，松开拨轮立即取消恢复。

`shoot_feeder_jam.status.state`：0 空闲、1 正转、2 实际退弹、3 等待反向、4 制动、5 正转恢复。`shoot_feeder_jam.status.last_reason` 保留最近一次退弹退出原因，进入制动不清除。采样继续使用目标转速、`shoot_feeder_jam.measure.rpm`、指令/反馈电流、输出轴角度、状态与原因；增加 `shoot_feeder_jam.measure.retreat_deg` 可直接观察实际净退弹量。重点核对进入状态 5 前的实际转速、退弹总用时和是否反复卡弹。已通过卡弹状态机及发射模块主机测试、F407 固件编译，尚未实机验证。
