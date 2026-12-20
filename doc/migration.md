# 迁移与验证记录

## 来源与取舍

硬件基线：`reference templete/COD_F4_Template/Gimbal`，STM32F407IGH6。未修改旧模板或 h723_framework。

| 旧目录 | 新目录 |
| --- | --- |
| Core、Drivers、Middlewares、USB_DEVICE、Gimbal.ioc | CubeMX/（当前配置名为 dji_c.ioc） |
| Application/Tasks/Inc、Src | User/App/Task/，config.h 单独放 User/App/ |
| Components/Device/Inc、Src | User/Device/ |
| Components/Algorithm、Components/Controller | User/Algorithm/ |
| Bsp/Inc、Src | User/Bsp/ |

文件名统一为小写，include 同步；旧业务函数、类型和协议接口保留，避免将全量接口改名混入移植。旧目录根部存在的重复 bsp_uart 和图传文件未参与原工程有效源码集合，本工程选用 Inc/Src 版本。

复用 h723_framework 的目录层次、编辑器配置、Debug/Release 预设、GCC 工具链组织、Keil 同步脚本与 trajectory_limiter。保留原作者和许可证声明。FreeRTOS GCC ARM_CM4F port 来自 basic_framework，与旧内核同为 10.3.1；GNU 启动文件和 F407 链接脚本同源。sysmem/syscalls 来自 H723 的 CubeMX 生成代码，提供 GCC 的 C 库堆与系统调用入口。

## 实际调整

- 单个 CubeMX 启动任务调用 app_start，统一初始化设备和创建五个应用任务；删除旧的重复 USB 初始化路径。
- 保留应用任务原相对优先级，检查任务创建结果。
- 补齐 PID 参数：三组射击/拨弹参数补入死区 0；Yaw 键鼠速度参数补齐 7 项。修复原 PID_Init 读取第七项越界，以及六项初始化造成输出限幅为零的问题。
- 逆平方根的浮点位转换改用 memcpy，避免 Release 下违反严格别名规则。
- Keil 浮点选项与 H723 一致，使用 `-ffp-mode=full`，保证 trajectory_limiter 的 NaN/Inf 检查语义。
- Keil 同步同时加入 DSP 静态库；GCC 和 Keil 使用同一份旧 CMSIS-DSP 矩阵库。GCC 链接仍提示旧库 wchar_t ABI 差异；当前调用只传数值矩阵，不传 wchar_t。

## 构建验证（2026-11-14）

| 配置 | 结果 | 静态占用 |
| --- | --- | --- |
| GCC 14.3.1 Debug | 通过 | Flash 83,912 B；SRAM 43,904 B |
| GCC 14.3.1 Release | 通过 | Flash 46,132 B；SRAM 43,848 B |
| Keil AC6 6.22 全量重编译 | 0 错误、0 警告 | Code 83,044；RO 1,368；RW 1,392；ZI 70,840 B |
| keil_sync.py --check | 通过 | 108 个工程文件 |

GCC 的 SRAM 数值含链接器最低堆栈保留，不包含运行时堆增长；Keil 与 GCC 的 C 库和堆栈配置不同，数值不能直接比较。GCC 仍有历史未使用变量/函数，以及旧 DSP 库 wchar_t、GNU-stack/RWX 链接警告，未将警告当作全部消除。构建日志保存在 doc/validation/，包含本机工具链路径，仅用于本地追溯。

未新增硬件验收结论，也未运行 H723 的主机测试来替代 F407 验证。

## 上板待验收

1. 检查板型、供电、168 MHz 时钟、USB 枚举和五任务运行；测量任务栈余量和初始化堆空间。
2. 验证 SPI1 BMI088 ID、温控 PWM、安装方向和静止姿态。旧 EKF、旧标定参数继续使用，没有移植 H723 的 VQF 与 Flash 参数存储。
3. 检查遥控 UART、电机 ID、CAN 波特率和反馈方向，再逐轴检查小输出。PID 参数来自旧车，不代表新车已调好。
4. 检查遥控失联、电机掉线、IMU 异常后的实际输出；旧应用的保护逻辑没有经过本轮硬件验收。
5. 验证视觉数据、图传、底盘通信、射击与拨弹逻辑。控制逻辑保留旧车接口，功能模块拆分留给后续具体车辆开发。

CubeMX 再生成后检查 app_start 调用仍在、只有一个启动任务、USB 只初始化一次、GCC port 保留，并重新编译两种工具链。

## 必要修复复验（2026-11-14，后续轮次）

本节覆盖前述迁移初版的故障处理状态：

- BMI088 初始化每轮清除错误，最多重试三次；失败后保持无效。SPI 单字节超时降为 2 ms，一个采样批次首次失败后跳过后续传输；运行失败或陀螺 ID 错误锁存无效，需重新初始化或复位。
- INS 失败、姿态非有限值或温度达到 60℃ 时停止该任务并关加热；50 ms 未更新也关加热并失能控制。
- 恢复三路射击电流赋值；失联、IMU 无效或反馈离线时停机并清 PID。CAN 发送前再次检查遥控、IMU 和反馈状态，避免发送上一控制周期残留值。两轴云台与三路射击分别要求各自反馈在 100 ms 内更新，开机未收到反馈按离线处理。
- CAN 接收检查 HAL 状态、标准数据帧和 8 字节长度。两路 CAN 的共享过滤器分界为 14。
- Kalman 分配失败与任务创建失败进入故障复位；开启 FreeRTOS 栈溢出检测并关闭加热后复位。该处理不能替代电机端的通信超时停机配置。
- 保留原任务栈大小、目录、业务接口及未涉及的旧控制策略，没有附带重构。

三项主机回归全部通过；GCC Debug/Release 构建通过；Keil AC6 6.22 全量重编译 0 错误、0 警告。运行方法见 ../tests/README.md。尚未上板验证；未测量实际栈余量或验证 CubeMX 再生成。

## C 板 DR16 与 CubeMX 迁移（2026-11-16）

用户已迁移至 CubeMX 6.18.1 / F4 V1.28.3。DR16 USART3 初始化、启动包装迁移、固定 CAN 调度及上板旧 Yaw 发送暂停均已完成，详见 [本轮验证记录](c_board_dr16_validation.md)。GCC Debug/Release、Keil AC6 全量重编译和 5 项主机测试通过；尚未烧录或实车验证。

## 通用板卡配置命名（2026-11-16）

C 板配置改为 `CubeMX/dji_c.ioc`，同步 CubeMX 的 `ProjectFileName=dji_c.ioc` 和 `ProjectName=dji_c`；外设配置与固件源码保持原样。底盘配置保留 `dm_mc02.ioc`。
