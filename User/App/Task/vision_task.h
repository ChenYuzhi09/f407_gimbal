/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Vision_Task.h
  * @brief          : Vision task
  * @author         : Yan Yuanbin
  * @date           : 2023/05/21
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef VISION_TASK_H
#define VISION_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "config.h"
/* Exported types ------------------------------------------------------------*/
/* 极简二进制帧：0xA5 + 小端紧凑结构体 + 0x5A；浮点 IEEE 754 float32，角度 rad。
 * v1 上行 F407 -> 小电脑 74 字节（1 + 72 + 1），下行 小电脑 -> F407 18 字节（1 + 16 + 1）。
 * v2 上行 90 字节（A5 + 02 + 54 + 84 + CRC16 + 5A），下行 34 字节（A5 + 02 + 1C + 28 + CRC16 + 5A）。 */
#define VISION_FRAME_HEADER       0xA5U
#define VISION_FRAME_FOOTER       0x5AU
#define VISION_PROTOCOL_VERSION_1 0x01U
#define VISION_PROTOCOL_VERSION_2 0x02U
#define VISION_TX_PAYLOAD_SIZE    72U
#define VISION_TX_FRAME_SIZE      (1U + VISION_TX_PAYLOAD_SIZE + 1U)
#define VISION_RX_PAYLOAD_SIZE    16U
#define VISION_RX_FRAME_SIZE      (1U + VISION_RX_PAYLOAD_SIZE + 1U)
#define VISION_V2_TX_PAYLOAD_SIZE 84U
#define VISION_V2_TX_FRAME_SIZE   (3U + VISION_V2_TX_PAYLOAD_SIZE + 3U)
#define VISION_V2_RX_PAYLOAD_SIZE 28U
#define VISION_V2_RX_FRAME_SIZE   (3U + VISION_V2_RX_PAYLOAD_SIZE + 3U)
#define VISION_MAX_RX_FRAME_SIZE  VISION_V2_RX_FRAME_SIZE

/* 当前上位机颜色编码，未接裁判系统时由 Watch 指定。 */
#define VISION_ENEMY_RED  0U
#define VISION_ENEMY_BLUE 1U

/* 上行 flags 位定义：bit0 操作输入有效且云台允许视觉接管，bit1 IMU 有效，bit2 四元数有效。 */
#define VISION_FLAG_AIM_ENABLED 0x01U
#define VISION_FLAG_IMU_VALID   0x02U
#define VISION_FLAG_QUAT_VALID  0x04U
/* v2 下行 flags：bit0 主机速度前馈有效，bit1 兼容用 fire 边沿提示。 */
#define VISION_HOST_FLAG_FF_VALID  0x01U
#define VISION_HOST_FLAG_FIRE_EDGE 0x02U
/* v2 上行 status_flags：bit0 摩擦轮达速，bit1 拨弹盘就绪，bit2 主机前馈生效。 */
#define VISION_STATUS_FRICTION_READY 0x0001U
#define VISION_STATUS_FEEDER_READY   0x0002U
#define VISION_STATUS_FF_ACTIVE      0x0004U
/* v2 上行 error_code 位定义，记录本次启动以来出现过的错误。 */
#define VISION_ERROR_CRC             0x0001U
#define VISION_ERROR_FRAME           0x0002U
#define VISION_ERROR_TARGET_REJECTED 0x0004U

#pragma pack(push, 1)
/* 2026-12-17 下位机上报给上位机的状态负载。 */
typedef struct
{
    uint16_t seq;                    /* 下位机单调递增帧号。 */
    uint8_t  enemy_color;            /* 0=RED，1=BLUE。 */
    uint8_t  flags;                  /* VISION_FLAG_* 位组合。 */
    float    quat_wxyz[4];           /* IMU 系到世界 Z-up 系四元数 [w, x, y, z]。 */
    float    yaw_imu_rad;            /* 惯性系 yaw，rad，+CCW。 */
    float    pitch_imu_rad;          /* 惯性系 pitch，rad，+向上。 */
    float    chassis_pitch_tilt_rad; /* 底盘俯仰倾角，rad，F407 当前无该测量，固定 0。 */
    float    gyro_raw_rads[3];       /* IMU 传感器坐标系角速度，rad/s。 */
    float    accel_raw_ms2[3];       /* IMU 传感器坐标系比力加速度，m/s²。 */
    float    yaw_enc_raw_rad;        /* Yaw 编码器角，rad。 */
    float    pitch_enc_raw_rad;      /* Pitch 编码器角，rad。 */
    float    v_prev_ms;              /* 上一发弹速，m/s，当前固定给定 23.5。 */
    float    heat_remaining;         /* 剩余枪口热量，%，当前固定给定 100。 */
} McuToHostPayload;

/* 2026-12-17 上位机下发目标角与开火指令负载。 */
typedef struct
{
    uint16_t seq;            /* 上位机递增序号。 */
    uint8_t  control_active; /* 1=自瞄接管云台，0=释放控制。 */
    uint8_t  fire;           /* 1=请求开火，0=停火。 */
    float    yaw_cmd_rad;    /* 世界惯性系目标 yaw，rad，+CCW。 */
    float    pitch_cmd_rad;  /* 世界惯性系目标 pitch，rad，+向上。 */
    uint32_t reserved;       /* 保留字段。 */
} HostToMcuPayload;

/* 协议 v2 上位机下发负载（28 字节）。 */
typedef struct
{
    uint16_t seq;                /* 主机发送序号，每帧 +1。 */
    uint8_t  control_active;     /* 1=允许云台跟踪控制，0=释放/保持安全。 */
    uint8_t  fire;               /* 1=请求发射。 */
    uint8_t  flags;              /* bit0=ff_valid，bit1=fire_edge，其余保留。 */
    uint8_t  reserved;           /* 保留。 */
    uint16_t fire_req_id;        /* 单发请求唯一 ID。 */
    float    yaw_cmd_rad;        /* 目标 yaw 角，rad。 */
    float    pitch_cmd_rad;      /* 目标 pitch 角，rad。 */
    float    yaw_rate_ff_rads;   /* 主机解析 yaw 角速度前馈，rad/s。 */
    float    pitch_rate_ff_rads; /* 主机解析 pitch 角速度前馈，rad/s。 */
    uint32_t host_ts_us;         /* 主机发送时刻微秒低 32 位。 */
} HostToMcuPayloadV2;

/* 协议 v2 下位机上报负载（84 字节，前 72 字节与 v1 逐字节一致）。 */
typedef struct
{
    uint16_t seq;
    uint8_t  enemy_color;
    uint8_t  flags;
    float    quat_wxyz[4];
    float    yaw_imu_rad;
    float    pitch_imu_rad;
    float    chassis_pitch_tilt_rad;
    float    gyro_raw_rads[3];
    float    accel_raw_ms2[3];
    float    yaw_enc_raw_rad;
    float    pitch_enc_raw_rad;
    float    v_prev_ms;
    float    heat_remaining;
    uint32_t mcu_ts_us;         /* MCU 采样时刻微秒低 32 位。 */
    uint16_t status_flags;      /* VISION_STATUS_* 位组合。 */
    uint16_t last_fire_ack_id;  /* 最近处理的 fire_req_id。 */
    uint16_t shots_fired_count; /* 累计确认完成拨弹数，uint16 回绕。 */
    uint16_t error_code;        /* VISION_ERROR_* 位组合。 */
} McuToHostPayloadV2;
#pragma pack(pop)

typedef enum
{
    VISION_COMMAND_RELEASE,
    VISION_COMMAND_TRACK,
    VISION_COMMAND_FIRE,
} VisionCommandMode;

/* 小电脑发来的完整轨迹原值；控制入口再做坐标标定、有效性判断及目标限位。 */
typedef struct
{
    float             yaw_rad;            /* 绝对 Yaw 目标，rad，应与上行姿态同坐标系。 */
    float             yaw_rate_rad_s;     /* Yaw 目标角速度，rad/s，与反馈同正方向。 */
    float             yaw_accel_rad_s2;   /* Yaw 目标角加速度，rad/s²，与反馈同正方向。 */
    float             pitch_rad;          /* 绝对 Pitch 目标，rad，尚未扣除水平标定。 */
    float             pitch_rate_rad_s;   /* Pitch 目标角速度，rad/s，与反馈同正方向。 */
    float             pitch_accel_rad_s2; /* Pitch 目标角加速度，rad/s²，与反馈同正方向。 */
    uint32_t          last_update_ms;     /* MCU 收到最后一帧有效回包的时刻，ms，用于判超时。 */
    uint32_t          frame_count;        /* 已发布的有效回包计数，用于观察收帧是否持续。 */
    VisionCommandMode mode;               /* 释放、跟踪或请求开火；自瞄接管且请求有效时触发拨弹。 */
    bool              received;           /* 曾收到有效回包；为真仍须检查超时及 mode。 */
    bool              fire_req_id_valid;  /* v2 帧携带有效 fire_req_id 去重语义。 */
    uint16_t          fire_req_id;        /* v2 单发请求唯一 ID，v1 为 0。 */
} VisionTarget;

/* 2026-12-14 统一视觉回包快照与当前控制许可；原始 mode 保留最后收帧值。 */
typedef struct
{
    VisionTarget sample; /* 控制周期使用的完整回包，退出时保留原始 mode。 */
    struct
    {
        bool requested;       /* 操作输入请求视觉接管。 */
        bool online;          /* 收到过完整回包且尚未超时。 */
        bool target_valid;    /* 当前允许采用视觉轨迹。 */
        bool run_permit;      /* 有效目标、100 ms 时限和云台互锁均通过，不要求 mode=开火。 */
        bool fire_requested;  /* run_permit 有效且 mode=开火。 */
        bool aim_active;      /* 2026-12-23 上一拍已真正执行上位机自瞄目标，用于切入沿重同步。 */
        bool ff_decay_active; /* 2026-12-23 主机速度前馈失效后仍在 ≤30 ms 线性衰减，残余值可继续送入速度环。 */
    } status;
} VisionControl;

extern VisionControl vision_control;
/* 2026-12-18 最近一次实际发送的上行负载，供调试器 Watch 查看 flags 等字段。 */
extern McuToHostPayload   vision_tx_payload;
extern McuToHostPayloadV2 vision_tx_payload_v2;
/* 当前生效协议版本：默认 v1，收到合法 v2 帧后自动切到 v2 上行。 */
extern volatile uint8_t vision_protocol_version;
extern volatile uint8_t vision_enemy_color;
/* 主机 v2 速度前馈增益，Watch 可调（0~1），2026-12-25 起默认 1.0 全量补偿。 */
extern volatile float vision_host_ff_gain;
/* 当前主机速度前馈是否有效生效；用于 v2 status_flags.bit2。 */
extern volatile bool vision_host_ff_active;

/**
 * @brief 旧版模板结构保留供参考，当前 SP 接收链路不更新。
 */
typedef struct
{
    uint8_t MiniPC_ReceiveBuf[16]; /* 旧版接收缓冲区，当前未使用。 */
    struct
    {
        uint8_t Distance[4];
        uint8_t Yaw[4];
        uint8_t Pitch[4];
    } Int;
    float Distance;         /* 旧版回包的距离字段原值，单位须与上位机协议核对。 */
    bool  IF_Aiming_Enable; /* 旧版标志位，当前接收路径不更新。 */
    float Target_Pitch;     /* 旧 F4 模板标注 rad，当前保留解码原值。 */
    float Target_Yaw;       /* 旧 F4 模板标注 rad，当前保留解码原值。 */
} Vision_Info_Typedef;

/* Exported variables --------------------------------------------------------*/
extern Vision_Info_Typedef Vision_Info;

void vision_frame_receive(const uint8_t *data, uint32_t length);
/* 控制任务读取整帧快照；接口保存并恢复中断屏蔽状态，不阻塞。 */
void vision_target_snapshot(VisionTarget *target);
/* 2026-12-23 自瞄真正接管瞬间：内部目标角改取当前 IMU 姿态并清掉旧主机前馈。 */
void vision_target_resync(void);
/* Exported functions prototypes --------------------------------------------*/

void vision_task(void *argument);
#endif
