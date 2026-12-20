# f407_gimbal

DJI RoboMaster 开发板 C 型（STM32F407IGH6）云台上板工程，硬件与业务代码来自 `COD_F4_Template/Gimbal`，工程组织、CMake 预设、Keil 同步工具与编辑器配置沿用 `h723_chassis`。

## 目录与入口

- `CubeMX/`：原云台 `.ioc`、HAL、CMSIS、FreeRTOS、USB 与生成代码。
- `User/App/app.c`：设备初始化与应用任务创建；`config.h`：原云台配置。
- `User/App/Task/`：INS、视觉、控制、CAN、检测任务。
- `User/App/Module/`：功能模块。云台控制在 `gimbal_control.c`。
- `User/Device/`：BMI088、遥控、电机、图传、上位机驱动。
- `User/Algorithm/`：原云台 PID、EKF、滤波等；额外复用 H723 的 trajectory_limiter。
- `User/Bsp/`：F407 bxCAN、UART、SPI、PWM、DWT；`f407.ld` 为 GCC 链接脚本。
- `MDK-ARM/f407_framework.uvprojx`：Keil AC6 工程。
- `tools/sync_keil.bat`：从 CMake 同步 Keil 文件、宏、头文件路径。

## 编译

编译及同步步骤见[仓库编译说明](../README.md#编译)。

- GCC 固件为 `CubeMX/build/Debug/f407_framework.elf` 或 `CubeMX/build/Release/f407_framework.elf`，同目录含 `.map`。
- Keil 打开 `MDK-ARM/f407_framework.uvprojx`，使用 AC6 6.22，产物在 `build/keil/`。本机使用其他 AC6 版本时，在 Keil 的 Target 页面选择已安装版本。

## 启动与硬件

外设初始化 → FreeRTOS startup_task → app_start → MCU_Init（BSP、USB、BMI088）→ 创建五个应用任务 → 删除启动任务。任务优先级保留旧模板相对次序；应用任务使用 FreeRTOS 动态分配，创建失败进入 Error_Handler。

保留旧板 168 MHz 时钟、双 bxCAN、SPI1、TIM1/4/10、USART1/3/6、USB FS。精确引脚与波特率以 `CubeMX/dji_c.ioc` 为准。F407 使用 Cortex-M4F 单精度硬浮点，普通数据和 DMA 缓冲区位于 128 KiB SRAM；64 KiB CCM 未分配数据。没有套用 H723 的 DTCM/D2 SRAM、缓存、FDCAN 或 Flash 分区。

CubeMX 输出方式已切换为 CMake，与 H723 使用相同的构建组织方式：`CubeMX/CMakeLists.txt` 是自行维护的入口，接入 `User/`；`CubeMX/cmake/stm32cubemx/` 由 CubeMX 管理 HAL、USB、FreeRTOS 和启动文件清单。GCC 使用生成的 `libarm_cortexM4lf_math.a`，Keil 继续使用原来的 `.lib`。GCC 链接脚本仍为 `User/Bsp/f407.ld`。

重新生成时保持 CMake 输出、保留 USER CODE，并关闭“删除不再生成的文件”。生成后 Reload CMake、编译，再运行 Keil 同步脚本；同时检查 `portable/GCC/ARM_CM4F/` 和 `portable/RVDS/ARM_CM4F/` 两套 FreeRTOS 移植文件仍在。CubeMX 切换输出方式时仍可能重新拷贝中间件目录。正式 Keil 工程位于外层 `MDK-ARM/`，不使用 `CubeMX/MDK-ARM/`。自写文件放在 `User/`，不要直接用 H723 的 `.ioc` 替换本工程。

## 迁移范围与验证

详见 [迁移与验证记录](doc/migration.md)。当前为迁移适配版本，C 板 INS 采样与加热已完成上板验证，电机闭环仍待调试。旧车的电机 ID、方向、PID、视觉协议与安装轴映射仍需按新车确认。

## 云台 DR16 与底盘通信（2026-11-16）

上板每 5 ms 通过 CAN1 `0x310` 转发底盘所需的摇杆、拨杆和有效帧序号。DR16 由 USART3 循环 DMA ReceiveToIdle 接收，只在解析到有效帧时更新遥控数据和帧序号。

用户已将 `.ioc` 迁移至 CubeMX 6.18.1 / STM32Cube FW_F4 V1.28.3。USART3 已由安装版 CubeMX 在副本生成并同步为 100000 baud、9-bit word、even parity、1 stop，即 DR16 所需 8 数据位加偶校验。`dr16_uart_config_valid` 在初始化时检查实际配置；上板实际接收仍待烧录验证。下板的 Yaw ID、位置范围、方向及零位也待确认。

完整协议和调试步骤见 [云台 DR16 控制底盘](../h723_chassis/doc/gimbal_chassis_link.md)。本轮尚未完成新车 Yaw、Pitch、折叠电机控制适配。

C 板异常状态现集中在 `control_update_status()`，仅手动拨杆关闭时失能；遥控、IMU 和电机异常只更新诊断标志。变量含义、失能原因及行为边界见 [控制与诊断](doc/control_debug.md)。H7 底盘保护保持独立。

INS 已修复单帧读错后永久停止更新的问题，SPI1 由 CubeMX 修正为官方 C 板例程使用的高电平空闲、第二边沿。排查证据和复验方法见 [INS 停止更新记录](doc/ins_debug_20261117.md)。

## C 板接口确认与迁移中状态

C 板官方用户手册第 13/18 页（PDF 第 15/20 页）确认 DBUS 接口经板载反相电路连接 USART3/PC11；官方嵌入式教程第 116 页确认 100 kbit/s、8 数据位、偶校验、1 停止位。STM32 的 UART 配置对应 9-bit word + even parity，不应增加软件取反。

CAN 任务改为固定 1 ms 调度，`0x310` 仍为每 5 ms 转发；旧上板 Yaw CAN1 发送已注释，Yaw 按本车计划在下板 CAN2 本地控制。上板 Pitch 仍为旧模板 CAN2 路由，后续须按计划迁至 CAN1，折叠控制也待接入。

迁移和 DR16 配置生成已完成，原工程及回写前文件均已备份。自写 `startup_task_entry()` 已从生成文件的 USER CODE 区迁到 `User/App/app.c`，避免新生成的弱启动函数与其重复定义。详见 [C 板 DR16 验证记录](doc/c_board_dr16_validation.md)。

## 迁移目录与共享工程

工程内部使用相对路径；本机 STM32CubeCLT、ARM GCC、CMake、Ninja 和 Python 的安装位置通过 PATH、IDE Toolchain 或 `PYTHON_EXE` 配置。CMake 缓存包含创建时的绝对路径，移动或重新克隆工程后应重新配置，不能把旧 `CMakeCache.txt` 当作共享配置。

CLion 打开本工程的 `CubeMX/CMakeLists.txt`；已有项目可重新打开工程并 Reload CMake。格式规则来自项目根目录 `.clang-format`，格式化程序使用 IDE 自带的 clang-format。`.clang-format` 是配置文件，不是可执行程序路径。个人工作区、构建目录、调试会话和 EmberProbe 操作记录保持在本地。
