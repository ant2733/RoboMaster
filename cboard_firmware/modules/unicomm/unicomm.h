/**
 * @file  unicomm.h
 * @brief 与视觉上位机（同济 sp_vision_25）对接的通信协议
 *
 * 传输层：USB CDC 虚拟串口，Linux 侧通过 udev 映射成 /dev/gimbal
 * 链路：MicroUSB 一根线，双向
 *
 * ---------------------------------------------------------------------------
 * 下行（本板 -> 视觉，43 字节）
 *   [0..1]   'S','P'          帧头（ASCII 0x53 0x50）
 *   [2]      mode             0 空闲 1 自瞄 2 小符 3 大符
 *   [3..6]   q[0] w           云台姿态四元数（w x y z 顺序）
 *   [7..10]  q[1] x
 *   [11..14] q[2] y
 *   [15..18] q[3] z
 *   [19..22] yaw              rad，云台 yaw 角
 *   [23..26] yaw_vel          rad/s
 *   [27..30] pitch            rad
 *   [31..34] pitch_vel        rad/s
 *   [35..38] bullet_speed     m/s
 *   [39..40] bullet_count     u16，累计发弹数
 *   [41..42] crc16            u16，小端，覆盖 [0..40]
 *
 * ---------------------------------------------------------------------------
 * 上行（视觉 -> 本板，29 字节）
 *   [0..1]   'S','P'          帧头
 *   [2]      mode             0 不控制 1 控云台 2 控云台且开火
 *   [3..6]   yaw              rad，世界系绝对角
 *   [7..10]  yaw_vel          rad/s，前馈用
 *   [11..14] yaw_acc          rad/s^2，前馈用
 *   [15..18] pitch            rad
 *   [19..22] pitch_vel        rad/s
 *   [23..26] pitch_acc        rad/s^2
 *   [27..28] crc16            u16，小端，覆盖 [0..26]
 *
 * ---------------------------------------------------------------------------
 * CRC16：初值 0xFFFF，反射多项式 0x8408（即 0x1021 的反射），末尾不异或
 *        等价于标准参数 CRC-16/MCRF4XX，和视觉侧 tools/crc.cpp 完全一致
 *
 * 全部数值均为小端 IEEE754 float，双方都是小端（STM32 / x86），直接 memcpy
 */
#ifndef UNICOMM_H
#define UNICOMM_H

#include <stdint.h>

/* ---------------- 帧长 ---------------- */
#define UNICOMM_TX_SIZE 43U /* 本板 -> 视觉 */
#define UNICOMM_RX_SIZE 29U /* 视觉 -> 本板 */
#define UNICOMM_CRC_LEN (UNICOMM_TX_SIZE - 2U)

/* ---------------- 下行 mode：本板告诉视觉当前档位 ---------------- */
#define UNICOMM_MODE_IDLE 0U
#define UNICOMM_MODE_AUTO_AIM 1U
#define UNICOMM_MODE_SMALL_BUFF 2U
#define UNICOMM_MODE_BIG_BUFF 3U

/* ---------------- 上行 mode：视觉告诉本板要不要接管 ---------------- */
#define VISION_CMD_RELEASE 0U /* 放开控制，交还手动 */
#define VISION_CMD_TRACK 1U   /* 接管云台，不开火 */
#define VISION_CMD_FIRE 2U    /* 接管云台并允许开火 */

/* ==========================================================================
 * 可调参数
 * ========================================================================== */

/* 四元数来源：1 = 用 INS 的姿态解算（需要先 INS_Init 并 1kHz 调用 INS_Task）
 *              0 = 先发单位四元数，只验证链路通不通
 * 说明：单位四元数等价于"世界系 = 上电时的云台系"，视觉能出解但姿态不跟随，
 *       只能用来打通链路，不能用来打靶。
 * 当前为带 IMU 版本：1，四元数来自 INS 解算；IMU 自检失败时自动退化为单位四元数。 */
#ifndef UNICOMM_USE_INS
#define UNICOMM_USE_INS 1
#endif

/* 是否允许视觉触发发射机构：1 = mode==2 时调用 GimbalB 的一键发射
 * 上电即用，默认打开。台架调试时如果不想让它转，改回 0 重新编译。 */
#ifndef UNICOMM_FIRE_ENABLE
#define UNICOMM_FIRE_ENABLE 1
#endif

/* 视觉失联判定：超过这个时间没收到合法帧就放开云台 */
#define UNICOMM_VISION_TIMEOUT_MS 100U

/* 弹速：视觉拿它算弹道和提前量，没有裁判系统时先固定值 */
#define UNICOMM_BULLET_SPEED_DEFAULT 22.0f
#define UNICOMM_BULLET_SPEED_MIN 10.0f
#define UNICOMM_BULLET_SPEED_MAX 30.0f

/* 接收帧队列深度，必须是 2 的幂 */
#define UNICOMM_FRAME_QUEUE_SIZE 4U

/* ---------------- 对外数据类型 ---------------- */
typedef struct
{
    uint8_t mode;
    float yaw;
    float yaw_vel;
    float yaw_acc;
    float pitch;
    float pitch_vel;
    float pitch_acc;
    uint32_t last_update_tick;
} VisionCommand_t;

/* ---------------- 对外接口 ---------------- */
void UnicommInit(void);
void UnicommTask(void);

/* 在 USB 接收回调里逐字节调用。
 * 返回 1 表示该字节已被二进制帧消费；返回 0 表示应交给 ASCII 指令解析。
 * 由于 'S' 会被当作候选帧头吞掉，串口指令请统一用小写开头。 */
uint8_t UnicommFeedByte(uint8_t byte);

/* SerialPlot 指令钩子：处理 vm= / bs= 这类参数。
 * 返回 1 表示已消费，调用方就不用再往下分发了。 */
uint8_t UnicommHandleAsciiParam(const char *name, float value);

/* 查询接口 */
const VisionCommand_t *UnicommGetCommand(void);
uint8_t UnicommVisionAlive(void);

/* 设置下行字段 */
void UnicommSetGimbalMode(uint8_t mode);
void UnicommSetBulletSpeed(float speed);

#endif /* UNICOMM_H */
