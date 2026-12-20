# Fold 轨迹模式测试记录

## 改前基线（2026-11-26）

控制链路基于 `88b33fd`。现有两种模式：0 为 MIT 位置目标推进，1 为上板双环力矩控制，上电默认 0。

Fold 参数：Kp=40，Kd=0.2，收回末段 Kd=0.6；位置目标与反馈最大差值 0.10 rad。运行速度 1.8 rad/s，收回最低速度 0.20 rad/s，剩余 0.65 rad 开始减速，末段区间 0.15 rad。

控制周期 1 ms、Fold 发送周期 20 ms、底盘遥控转发周期 5 ms，均作为本次不调整项。工作区已有的 Pitch 调参及其他未提交修改不属于本次任务。

## 第三模式接入与台架测试

- 新增 `FOLD_CONTROL_MIT_PROFILE=2`，已设为上电默认。0 和 1 两种模式保留；驱动器保持 MIT，不修改驱动器内部模式或持久参数。
- 复用工程现有的 `trajectory_limiter.c/.h`。正常跟踪时生成加速、匀速、减速到零的梯形/三角形位置轨迹，展开和收回都生效。MIT 仍发送位置、Kp、Kd，目标速度和前馈力矩仍为零。
- 新参数在 `config.c` 的 `fold_profile_defaults`；Watch 调整 `fold_profile_param.max_speed_rad_s`、`.acceleration_rad_s2`。初值分别为 `1.8 rad/s`、`4.0 rad/s²`，加速和减速使用同一个限值。旧的 `fold_motion_param` 减速区间用于模式 0/1，不用于模式 2。
- 位置目标最多领先实测位置 `0.10 rad`；触及限制时从受限位置、零规划速度重新起步，避免轨迹跑远。这种跟踪受限重置以及 OFF、失能恢复、模式切换和动作反向会重置轨迹；加速度约束指正常连续规划过程，不保证实际机构加速度。
- 两端接近终点时，复用 `fold_mit_param.retract_end_kd` 将阻尼从 0.2 增至 0.6。Fold 到位须同时满足轨迹结束、实际位置和速度合格、连续三帧新反馈。收回后仍发零力矩；OFF 才发送失能。
- 观察 `control_info.gimbal.fold.position_rad`（发送目标）、`.velocity_rad_s`（规划速度，仅供观察），对照 `DM_Fold_Motor.Data.Position_Rad`、`.Velocity_RadPS`、`.Torque_Nm`。规划状态与参数错误看 `control_info.gimbal.fold_profile.status`：0 正常、1 参数错误、2 状态错误、3 数值错误。
- 先从 OFF 进入展开，确认起步、末段减速和停稳，再测试收回。切换旧模式时先 OFF，将 `fold_control_mode` 写为 0 或 1；测试第三模式写为 2。Watch 修改重启后恢复代码默认值。
- 已完成主机回归和 Debug 固件构建，Keil 清单检查通过。未烧录、未完成实车验收。复用算法不代表已解决实车起步力矩不足或机械撞击。
