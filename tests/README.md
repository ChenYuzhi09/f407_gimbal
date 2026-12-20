# 必要修复回归

在模板根目录运行。使用桌面 GCC；先将其 bin 目录加入 PATH，让 cc1 能找到 libmpc/libgmp 等 DLL。下例适用于本机 MSYS2 UCRT64：

```powershell
$env:PATH = "C:\msys64\ucrt64\bin;" + $env:PATH
cmake -S tests -B build/host-tests -G Ninja -DCMAKE_C_COMPILER=C:/msys64/ucrt64/bin/gcc.exe
cmake --build build/host-tests
ctest --test-dir build/host-tests --output-on-failure
```

测试调用真实 BMI088/SPI、控制/PID、CAN 源码，HAL、时钟与外部设备使用桩。覆盖初始化重试、持续失败退出、采样失败锁存、坏 ID、异常只更新诊断而不失能、手动关闭及 PID 清理、失能原因、数值异常保留上次输出、控制结果快照与时钟回绕、Pitch 独立反馈、CAN 格式拒收和发送失败。控制测试直接包含控制源文件以调用现有静态函数，不为测试修改业务接口。

任务栈余量和电机响应仍需在 F407 上板测量。

`bmi088` 额外验证单帧 SPI/ID 错误后下一次有效采样能恢复。`ins_task_recovery` 运行真实 INS 任务，验证传感器、温度和解算结果异常时不删除任务、有效姿态时间戳只在成功时刷新，以及 EKF 初始化仅执行一次；传感器和解算器使用替身，不能据此证明物理 SPI 或 EKF 内部恢复能力。

`dr16_chassis_packet` 使用真实 `remote_control.c` 验证 DBUS 合法性、样本序号回绕，以及 36 字节循环 DMA 的 HT/TC/IDLE 重复位置、半帧、跨缓冲和短帧恢复。

`c_board_can_schedule` 运行真实 CAN 任务，验证 1 ms 调度、`0x310` 每 5 ms 转发、首次有效帧标记、报文字节顺序、正负电流打包，以及 32 位时间回绕。

`shoot_control` 运行真实发射模块，验证展开档三摩擦轮输出、左拨轮拨弹触发、单路离线归零、电流限幅，以及失能时正反转制动、低速释放、PID 清理和重新使能。

`feeder_jam` 验证大电流且持续低速 100 ms 触发反转、电流不足或速度恢复时清除累计、换向等待、反转堵转回正转、反退角度跨 ±180°、反转超时、取消拨弹、连续卡弹提示、稳定恢复和毫秒时钟回绕。`shoot_control` 同时验证卡弹模块接入后的电机方向、反转限流与离线退出。

卡弹参数集中在 `User/App/Module/feeder_jam.c`。2026-12-02：正转等待 10 ms 后，沿正向速度低于目标的 15% 且反馈电流绝对值 ≥9000（协议原始值）连续 100 ms，触发反转；该窗口内净正向推进达到输出轴 2°则重新计时，避免高负载仍在推进时误判堵死。

反转分两阶段：`FEEDER_JAM_REVERSING=3` 发反转指令并等待实际反向，最多 120 ms；实际反向速度达到 `min(30 RPM, 反转目标)` 后进入 `FEEDER_JAM_REVERSE=2`，重新计时，退弹最长 180 ms。两阶段都累计从反转指令开始的净退弹角度，退够输出轴 45°即回正。实际退弹等待 10 ms 后，沿反向速度低于目标的 15% 且反馈电流绝对值 ≥4500 持续 40 ms才按反向堵转退出。换向超时原因是 `FEEDER_JAM_DIRECTION_TIMEOUT=6`，退弹超时仍为 `FEEDER_JAM_REVERSE_TIMEOUT=5`。低电流低速不会提前触发反向堵转，但仍受超时限制。

反转速度上限仍为转子 5000 RPM（低弹频时不超过正转请求转速），反转命令限幅 5000、正转 10000；命令值和反馈值不能直接当作安培。同向阶段切换不重置 PID，起停及指令换向才重置。新增参数均为待高负载实测初值。

调试器观察 `shoot_feeder_jam` 的 `state`、`last_reason`、`blocked_ms`、`measured_rpm`、`measured_current`、`retreat_deg`、`consecutive_reversals` 和 `repeated_jam`。连续反转四次仅置提示，稳定正转 100 ms 清除连续计数，取消拨弹也清除计数；最近退出原因保留供排查。`shoot_control.target.feeder_rpm` 和目标弹位频率在退弹时为负，表示退弹方向。这些是待实测初值，主机测试不证明起步误触发率、退弹成功率或热表现；上板需记录正常起步和卡弹波形后调整低速比例、时间和角度。

按住拨轮时自动退弹并重试，松手立即取消解卡请求；零速目标下速度环可能有制动输出，不代表松手才触发解卡。

## 2026-12-16 掉速观察与拨弹保持回归

`shoot_control` 新增默认只观察、迟滞计数、输出轴事件角度、RUN/HOLD/IDLE、启动当拍旧事件隔离、正常松手、重新请求、保持超时及毫秒回绕测试；同时验证许可失效、手动/视觉与档位/遥控来源切换、零/非法弹频、电机离线、关闭保持以及保持期间触发卡弹都撤销目标。

`control` 验证真实控制入口分开生成请求与许可，手动不依赖视觉、视觉跟踪可有许可但无开火请求；`auto_aim_control` 验证真实云台更新中 100 ms 时限、Pitch/Yaw 就绪及重锁同时约束视觉运行许可。保持默认关闭，启用需先完成实车负载检测核对；主机测试不证明掉速对应准确出膛时刻。
