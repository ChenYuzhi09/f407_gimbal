# C 板 DR16 配置与验证

2026-11-16。上板为 DJI RoboMaster 开发板 C 型，STM32F407IGH6；下板为 DM-MC02/H723。尚未烧录或进行实际遥控接收测试。

## 本轮修改

| 文件 | 修改 |
| --- | --- |
| `CubeMX/dji_c.ioc` | 用户迁移到 CubeMX 6.18.1 / STM32Cube FW_F4 V1.28.3；DR16 候选增加 USART3 9-bit word、even parity。 |
| `CubeMX/Core/Src/usart.c` | 由安装版 CubeMX 生成 USART3：100000 baud、9-bit word、even parity、1 stop。STM32 字长包含校验位，对应 DBUS 的 8 数据位加偶校验。 |
| `User/App/app.c`、`app.h` | 将自写 `startup_task_entry()` 从生成文件的 USER CODE 区移到此处，继续调用 `app_start()` 并删除启动任务。 |
| `CubeMX/Core/Src/freertos.c` | 只在 USER CODE 中移走旧包装，随后采用 CubeMX 生成结果，避免同一文件出现弱、强启动函数重复定义。 |
| `CubeMX/Core/Inc/FreeRTOSConfig.h` | USER CODE 中重复的栈检查宏改为说明注释，配置由 IOC 生成，值仍为 2。 |
| `User/App/Task/can_task.c` | 固定 1 ms 调度，遥控每 5 ms 转发一次；暂停旧上板 Yaw CAN1 指令，Yaw 按计划由下板 CAN2 本地控制。 |
| `tests/test_can_task.c` | 验证调度不累计相对延时漂移、在线/失联转发、暂停 Yaw 指令与时间回绕。 |

不手工覆盖 CubeMX 自动管理区。串口初始化来自生成结果；迁移后的 CMSIS/HAL/USB 文件也来自安装版 CubeMX 使用的 F4 V1.28.3 包。共同步 39 个 CubeMX/SDK 文件，其中包含 IOC；没有删除文件。

C 板官方用户手册第 13/18 页（PDF 第 15/20 页）确认：专用 DBUS 接口经板载反相电路连接 USART3/PC11。官方嵌入式教程第 116 页确认 DBUS 为 100 kbit/s、8 数据位、偶校验、1 停止位。使用该接口不需要软件再次取反。

## 生成与差异核对

1. 用户先迁移并保存 IOC，保留 STM32F407IGH6 和原 MDK 输出设置。
2. 在独立副本生成迁移基线，发现旧 USER CODE 启动包装与新生成弱启动函数重复定义，暂停回写，先迁移自写包装。
3. 重新生成基线与 DR16 候选，均返回 OK、退出码 0。两者的初始化差异只有 USART3 字长和校验位；DMA、NVIC、引脚与其他外设参数未作额外调整。
4. 校验当前文件哈希后回写，保留修改前原件；核对已有非空 USER CODE 保留区没有意外变化。
5. 将回写后的工程再次复制并生成，所有再次生成的 Core、Drivers、Middlewares、USB_DEVICE 源码内容一致，IOC 一致。

原工程额外保留的 GCC FreeRTOS 端口 `portable/GCC/ARM_CM4F/port.c`、`portmacro.h` 不由 MDK 生成器输出，但 GCC 构建需要它们，因此保持原件，未按临时副本中的清理行为删除。后续手动生成前仍需备份并检查这两个文件；独立 CMake 和 Keil 工程继续作为正式构建入口，不采用临时目录生成的工程及绝对路径元数据。

## 验证结果

| 检查 | 结果 |
| --- | --- |
| C 板主机测试 | 5 项通过：BMI088、控制算法、CAN、DR16 解析/打包、CAN 调度。 |
| ARM GCC Debug | 构建成功，Flash 87700 B，RAM 43944 B。 |
| ARM GCC Release | 构建成功，Flash 48528 B，RAM 43888 B。 |
| Keil AC6 6.22 | 全量重编译通过，0 错误、0 警告。 |
| Keil 清单同步检查 | 通过。 |
| 启动及栈检查符号 | Debug/Release ELF 均选用强 `startup_task_entry` 和 `vApplicationStackOverflowHook`；反汇编确认启动入口调用 `app_start()`、`vTaskDelete()`。 |
| 安装版 CubeMX 重复生成 | 上述生成源码和 IOC 内容一致，两个额外 GCC 端口单独保留。 |

GCC 仍有旧 DSP 静态库 wchar_t ABI、GNU-stack、RWX 链接告警，本轮没有修复或掩盖这些告警。编译和主机测试不能证明实际串口、电机或滑环通信正常。

原工程、回写前文件、候选、生成日志和差异清单位于工作区 `tmp/c_board_migration_20261116_072213/`；构建及测试日志位于 `tmp/dr16_chassis_20261116/`。F407 目录未初始化 Git，本轮保持此状态，使用备份和差异清单追溯。

## 下一步

烧录 C 板后，先检查 `dr16_uart_config_valid`、`remote_ctrl.frame_sequence` 和四个摇杆通道，再检查下板 `chassis_remote_ctrl`、`detect_info.remote_online`。当前 Yaw 正式控制仍未接入，且方向、MIT 位置范围与机械零位待确认，底盘会按反馈保护保持失能。上板 Pitch 仍是旧模板 CAN2 路由，须另行迁至 CAN1；折叠尚未接入。

## 2026-11-17：切换 CMake 生成

用户将 F4 IOC 的输出方式改为 CMake、关闭删除旧生成文件，并在安装版 CubeMX 中完成生成。主 CMake 入口改为接入 `cmake/stm32cubemx/` 和外层 `User/`，与 H723 的构建组织方式一致；芯片、外设和应用逻辑未改动。生成模块保留 CubeMX 原样，GCC 改用生成的 `libarm_cortexM4lf_math.a`，Keil 保留原 `.lib` 和 RVDS FreeRTOS 端口。

Debug、Release 预设和 CLion 普通 Debug 配置均构建通过；26 个用户源码的编译清单保持一致，启动文件只有一个编译条目。Keil 清单同步后全量重编译为 0 错误、0 警告。GCC 的旧 DSP wchar_t 和 GNU-stack 警告已消失，仍有 RWX 段警告。未烧录或验证硬件。

重复的 `CubeMX/MDK-ARM/` 已移到工程外备份，CubeMX 本地生成记录 `.mxproject` 不纳入 Git。正式 Keil 工程仍位于外层 `MDK-ARM/`；此前未被生成器输出的移植文件须继续检查保留，切换输出方式仍可能导致中间件目录被重新拷贝。
