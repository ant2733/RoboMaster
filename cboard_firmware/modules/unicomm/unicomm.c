/**
 * @file  unicomm.c
 * @brief 视觉通信实现：CRC16 + 定长帧状态机 + 收发调度
 *
 * 数据流
 *   USB 中断  CDC_Receive_FS
 *        └─ GM6020SerialplotRxCallback（已有）
 *              └─ UnicommFeedByte()  ← 本文件，逐字节做定长拼帧
 *                    ├─ 命中 'S','P' → 收满 29 字节 → 丢进 frame_q
 *                    └─ 否则返回 0，交给 ASCII 调参通道
 *
 *   RobotTask 200Hz
 *        └─ UnicommTask()
 *              ├─ 从 frame_q 取帧、验 CRC、下发给 GimbalSetVisionTarget()
 *              ├─ 超时判定，掉线就放开云台
 *              └─ 组 43 字节下行帧，CDC_Transmit_FS 发出
 */
#include "unicomm.h"

#include <math.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "bsp_usb.h"
#include "main.h"

#include "gimbal/gimbal.h"

#if UNICOMM_USE_INS
#include "ins_task.h"
#endif

#if UNICOMM_FIRE_ENABLE
#include "gimbal/gimbal_b.h"
#endif

/* CubeMX 生成的头文件里没有导出这个句柄，和 gm6020_serialplot.c 一样自己声明 */
extern USBD_HandleTypeDef hUsbDeviceFS;

/* ==========================================================================
 * CRC16：CRC-16/MCRF4XX，与视觉侧 tools/crc.cpp 逐位一致
 * ========================================================================== */
static uint16_t crc_tab[256];
static uint8_t crc_tab_ready = 0;

static void crc16_init(void)
{
    uint16_t i;
    for (i = 0; i < 256U; i++)
    {
        uint16_t crc = 0;
        uint16_t c = i;
        uint8_t j;
        for (j = 0; j < 8U; j++)
        {
            if ((crc ^ c) & 0x0001U)
                crc = (uint16_t)((crc >> 1) ^ 0x8408U);
            else
                crc = (uint16_t)(crc >> 1);
            c = (uint16_t)(c >> 1);
        }
        crc_tab[i] = crc;
    }
    crc_tab_ready = 1;
}

static uint16_t sp_crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    if (!crc_tab_ready)
        crc16_init();
    while (len--)
        crc = (uint16_t)((crc >> 8) ^ crc_tab[(crc ^ (uint16_t)(*data++)) & 0x00FFU]);
    return crc;
}

/* ==========================================================================
 * 小端 float 读写（不依赖结构体对齐，换个编译器也不会错位）
 * ========================================================================== */
static float get_f32(const uint8_t *p)
{
    float v;
    memcpy(&v, p, sizeof(v));
    return v;
}

static void put_f32(uint8_t *p, float v) { memcpy(p, &v, sizeof(v)); }

/* ==========================================================================
 * 内部状态
 * ========================================================================== */
/* 接收拼帧状态，只在 USB 中断里改 */
#define BIN_WAIT_S 0U
#define BIN_WAIT_P 1U
#define BIN_DATA 2U

static uint8_t bin_state = BIN_WAIT_S;
static uint8_t bin_buf[UNICOMM_RX_SIZE];
static uint8_t bin_len;

/* 拼好的整帧队列：中断写、任务读，单生产者单消费者，无需关中断 */
static uint8_t frame_q[UNICOMM_FRAME_QUEUE_SIZE][UNICOMM_RX_SIZE];
static volatile uint8_t frame_head;
static volatile uint8_t frame_tail;

/* 下行组的帧必须是静态的：CDC_Transmit_FS 是零拷贝，发完之前缓冲不能失效 */
static uint8_t tx_frame[UNICOMM_TX_SIZE];

static VisionCommand_t vision_cmd;
static volatile uint8_t vision_alive;
static volatile uint32_t vision_last_tick;

static uint8_t gimbal_mode = UNICOMM_MODE_AUTO_AIM;
static float bullet_speed = UNICOMM_BULLET_SPEED_DEFAULT;
static uint16_t bullet_count;
static uint8_t last_vision_mode = VISION_CMD_RELEASE;
static uint8_t fire_last; /* 上一帧的开火位，用于边沿触发 */

/* ==========================================================================
 * 初始化
 * ========================================================================== */
void UnicommInit(void)
{
    crc16_init();

    bin_state = BIN_WAIT_S;
    bin_len = 0U;
    frame_head = 0U;
    frame_tail = 0U;

    memset(&vision_cmd, 0, sizeof(vision_cmd));
    vision_alive = 0U;
    vision_last_tick = 0U;
    gimbal_mode = UNICOMM_MODE_AUTO_AIM;
    bullet_speed = UNICOMM_BULLET_SPEED_DEFAULT;
    bullet_count = 0U;
    last_vision_mode = VISION_CMD_RELEASE;
    fire_last = 0U;

    /* 上电先别让视觉接管 */
    GimbalSetVisionActive(0U);
}

/* ==========================================================================
 * 接收：逐字节拼帧（USB 中断上下文，只搬数据，不做控制）
 * ========================================================================== */
uint8_t UnicommFeedByte(uint8_t byte)
{
    if (bin_state == BIN_WAIT_S)
    {
        if (byte == (uint8_t)'S')
        {
            bin_buf[0] = byte;
            bin_state = BIN_WAIT_P;
            return 1U;
        }
        return 0U;
    }

    if (bin_state == BIN_WAIT_P)
    {
        if (byte == (uint8_t)'P')
        {
            bin_buf[1] = byte;
            bin_len = 2U;
            bin_state = BIN_DATA;
            return 1U;
        }
        if (byte == (uint8_t)'S')
        {
            /* 兼容 'S','S','P' 字节流，保留新的候选帧头 'S' */
            bin_buf[0] = byte;
            return 1U;
        }
        /* 这个 'S' 不是帧头，交还给 ASCII 解析 */
        bin_state = BIN_WAIT_S;
        return 0U;
    }

    /* BIN_DATA：按定长收满 29 字节 */
    bin_buf[bin_len++] = byte;

    if (bin_len < UNICOMM_RX_SIZE)
        return 1U;

    bin_state = BIN_WAIT_S;
    bin_len = 0U;

    {
        uint8_t next = (uint8_t)((frame_head + 1U) % UNICOMM_FRAME_QUEUE_SIZE);
        if (next != frame_tail) /* 队列满就丢新帧，任务读得快基本不会满 */
        {
            memcpy(frame_q[frame_head], bin_buf, UNICOMM_RX_SIZE);
            frame_head = next;
        }
    }

    return 1U;
}

/* ==========================================================================
 * 收帧处理
 * ========================================================================== */
static void apply_frame(const uint8_t *f)
{
    uint8_t mode = f[2];
    uint8_t fire_now = (mode == VISION_CMD_FIRE) ? 1U : 0U;

    /* yaw 回中完成前不接受视觉接管：此时机体系零点和机械零点还没对齐 */
    if (!GimbalYawReady())
    {
        vision_alive = 0U;
        GimbalSetVisionActive(0U);
        return;
    }

    float yaw = get_f32(&f[3]);
    float yaw_vel = get_f32(&f[7]);
    float yaw_acc = get_f32(&f[11]);
    float pitch = get_f32(&f[15]);
    float pitch_vel = get_f32(&f[19]);
    float pitch_acc = get_f32(&f[23]);

    if (mode > VISION_CMD_FIRE ||
        !isfinite(yaw) || !isfinite(yaw_vel) || !isfinite(yaw_acc) ||
        !isfinite(pitch) || !isfinite(pitch_vel) || !isfinite(pitch_acc))
    {
        return;
    }

    vision_cmd.mode = mode;
    vision_cmd.yaw = yaw;
    vision_cmd.yaw_vel = yaw_vel;
    vision_cmd.yaw_acc = yaw_acc;
    vision_cmd.pitch = pitch;
    vision_cmd.pitch_vel = pitch_vel;
    vision_cmd.pitch_acc = pitch_acc;
    vision_cmd.last_update_tick = HAL_GetTick();

    vision_last_tick = vision_cmd.last_update_tick;
    vision_alive = 1U;

#if UNICOMM_FIRE_ENABLE
    /* 一键发射是状态机：逐帧重复写同一电平会把 SPINUP / CLEARING 反复重置，
     * 拨弹斜坡永远起不来、停火也停不掉。所以只在开火位发生变化时调用一次。 */
    if (fire_now != fire_last)
        GimbalBSetPlotParam("shoot", fire_now ? 1.0f : 0.0f);
#endif
    fire_last = fire_now;

    if (mode == VISION_CMD_RELEASE)
    {
        /* 视觉没有目标或者操作手接管，立刻放开 */
        GimbalSetVisionActive(0U);
        last_vision_mode = mode;
        return;
    }

    GimbalSetVisionTarget(
        vision_cmd.yaw, vision_cmd.yaw_vel, vision_cmd.pitch, vision_cmd.pitch_vel);
    GimbalSetVisionActive(1U);

    /* 开火指令上升沿累加一次，只用于调试观察，不是真实弹丸计数 */
    if (fire_now && last_vision_mode != VISION_CMD_FIRE)
        bullet_count++;

    last_vision_mode = mode;
}

/* ==========================================================================
 * 发送：组 43 字节下行帧
 * ========================================================================== */
static void send_frame(void)
{
    float yaw = 0.0f, yaw_vel = 0.0f, pitch = 0.0f, pitch_vel = 0.0f;
    float q[4];
    uint16_t crc;
    USBD_CDC_HandleTypeDef *cdc;

    GimbalGetFeedback(&yaw, &yaw_vel, &pitch, &pitch_vel);

#if UNICOMM_USE_INS
    INS_GetQuaternion(q);
    /* IMU 自检失败或 EKF 还没收敛时 q 可能是全零，零四元数会让视觉侧 normalized() 出 NaN */
    if (!INS_IsReady() || (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]) < 0.5f)
    {
        q[0] = 1.0f;
        q[1] = 0.0f;
        q[2] = 0.0f;
        q[3] = 0.0f;
    }
#else
    q[0] = 1.0f;
    q[1] = 0.0f;
    q[2] = 0.0f;
    q[3] = 0.0f;
#endif

    tx_frame[0] = (uint8_t)'S';
    tx_frame[1] = (uint8_t)'P';
    tx_frame[2] = gimbal_mode;

    put_f32(&tx_frame[3], q[0]);
    put_f32(&tx_frame[7], q[1]);
    put_f32(&tx_frame[11], q[2]);
    put_f32(&tx_frame[15], q[3]);

    put_f32(&tx_frame[19], yaw);
    put_f32(&tx_frame[23], yaw_vel);
    put_f32(&tx_frame[27], pitch);
    put_f32(&tx_frame[31], pitch_vel);
    put_f32(&tx_frame[35], bullet_speed);

    tx_frame[39] = (uint8_t)(bullet_count & 0x00FFU);
    tx_frame[40] = (uint8_t)((bullet_count >> 8) & 0x00FFU);

    crc = sp_crc16(tx_frame, UNICOMM_CRC_LEN);
    tx_frame[41] = (uint8_t)(crc & 0x00FFU);
    tx_frame[42] = (uint8_t)((crc >> 8) & 0x00FFU);

    /* USB 中断会改 CDC 状态，和串口绘图抢同一个 IN 端点，必须互斥 */
    taskENTER_CRITICAL();
    cdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && cdc != NULL && cdc->TxState == 0U)
        CDC_Transmit_FS(tx_frame, UNICOMM_TX_SIZE);
    taskEXIT_CRITICAL();
}

/* ==========================================================================
 * 周期任务：200Hz（挂在 RobotTask 里，5ms 一次）
 * ========================================================================== */
void UnicommTask(void)
{
    /* 1. 取帧、验 CRC、下发 */
    while (frame_tail != frame_head)
    {
        const uint8_t *f = frame_q[frame_tail];
        uint16_t crc_rx = (uint16_t)((uint16_t)f[27] | ((uint16_t)f[28] << 8));

        if (sp_crc16(f, UNICOMM_RX_SIZE - 2U) == crc_rx)
            apply_frame(f);

        frame_tail = (uint8_t)((frame_tail + 1U) % UNICOMM_FRAME_QUEUE_SIZE);
    }

    /* 2. 掉线保护：没帧就放开云台，避免拿旧目标硬追 */
    if (vision_alive)
    {
        if ((HAL_GetTick() - vision_last_tick) > UNICOMM_VISION_TIMEOUT_MS)
        {
            vision_alive = 0U;
            GimbalSetVisionActive(0U);
            fire_last = 0U; /* 掉线后重新接管要能重新触发一次开火 */

#if UNICOMM_FIRE_ENABLE
            GimbalBSetPlotParam("shoot", 0.0f);
#endif
        }
    }

    /* 3. 回中完成前不上报，视觉的构造函数会阻塞等第一帧，
     *    这样它拿到的第一帧就对应"机械零点 ≡ 世界零点"。
     *    标定自由模式下也不上报，USB 口留给 SerialPlot 读角度。 */
    if (GimbalYawReady())
        send_frame();
}

/* ==========================================================================
 * 串口指令（SerialPlot 格式：name=value#）
 *   vm=1   本板档位 -> 视觉：0 空闲 1 自瞄 2 小符 3 大符
 *   bs=22  弹速 m/s
 * ========================================================================== */
uint8_t UnicommHandleAsciiParam(const char *name, float value)
{
    /* yaw 标定指令由云台模块消费（yfree / yzero / ypos / yneg / ysave / yhome / yclear） */
    if (GimbalHandleAsciiParam(name, value))
        return 1U;

    if (strcmp(name, "vm") == 0)
    {
        if (value < 0.0f || value > 3.0f)
            return 1U;
        gimbal_mode = (uint8_t)value;
        return 1U;
    }

    if (strcmp(name, "bs") == 0)
    {
        if (value < UNICOMM_BULLET_SPEED_MIN || value > UNICOMM_BULLET_SPEED_MAX)
            return 1U;
        bullet_speed = value;
        return 1U;
    }

    return 0U;
}

/* ==========================================================================
 * 查询接口
 * ========================================================================== */
const VisionCommand_t *UnicommGetCommand(void) { return &vision_cmd; }

uint8_t UnicommVisionAlive(void) { return vision_alive; }

void UnicommSetGimbalMode(uint8_t mode)
{
    if (mode <= UNICOMM_MODE_BIG_BUFF)
        gimbal_mode = mode;
}

void UnicommSetBulletSpeed(float speed)
{
    if (speed >= UNICOMM_BULLET_SPEED_MIN && speed <= UNICOMM_BULLET_SPEED_MAX)
        bullet_speed = speed;
}
