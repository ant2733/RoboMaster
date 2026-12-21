/**
 * @file  gimbal_b.c
 * @brief 云台 B 板：一台拨弹盘（M3508 + 19:1 减速箱，ID1）+ 两片摩擦轮（M3508 直驱，ID2/ID3）
 *
 * 硬件与总线
 *   - 三台电机都挂在 CAN1（1 Mbit/s），共用一条控制帧 0x200：
 *       [0..1] 拨弹盘 ID1   [2..3] 左轮 ID2   [4..5] 右轮 ID3
 *     反馈帧：0x201（拨弹盘）/ 0x202（左轮）/ 0x203（右轮）
 *   - 右轮镜像安装，用 MOTOR_DIRECTION_REVERSE 让框架反转速度参考，两轮因此向内对转。
 *
 * 控制链（谁在什么时候算）
 *   GimbalBTask      200Hz（5ms）  本文件：目标、斜坡、使能、一键发射时序
 *   DJIMotorControl  1kHz （1ms）  驱动层：速度环 PID → 电流指令 → 0x200 帧
 *
 * 单位约定
 *   - 摩擦轮：对外一律 rpm（电机轴），内部乘 6 换成 deg/s 交给框架
 *   - 拨弹盘：对外一律 rad/s（输出轴），内部乘 19×57.3 换成电机轴 deg/s
 *   - 电流指令：C620 原始值，±16384 约等于 ±20A
 *
 * 串口指令（SerialPlot 下发，格式 name=value#，GimbalB 侧带 gb_ 前缀）
 *   gb_shoot=1/0      一键发射 / 停火（带启动与清弹时序）
 *   gb_feed=x         拨弹盘速度，rad/s（0~25）
 *   gb_en=1/0         两轮同时使能 / 停
 *   gb_rpm / gb_rpml / gb_rpmr   两轮 / 左轮 / 右轮目标，rpm
 *   gb_kp / gb_ki     摩擦轮速度环增益（同时改两轮）
 *   gb_rst=1          清摩擦轮积分与斜坡
 *   gb_target=x       拨弹盘目标，rad/s（手动，不走发射时序）
 *   gb_po / gb_io / gb_do        拨弹盘 PID 参数
 *   gb_left / gb_right / gb_direct   兼容旧指令：单独 / 同时使能
 */

#include "gimbal_b.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "general_def.h"
#include "bsp_log.h"
#include <string.h>
#include <math.h>

/* ---------------- 公共参数 ---------------- */
#define GIMBAL_B_OUTPUT_SPEED_LIMIT (450.0f * RPM_2_RAD_PER_SEC) // 拨弹盘输出轴目标上限，rad/s
#define GIMBAL_B_FEEDBACK_TIMEOUT_MS 20U                         // 反馈超时判离线，ms

/* 摩擦轮闭环参数。转速统一用 rpm（电机轴），1 rpm = 6 deg/s。 */
#define GIMBAL_B_FRICTION_RPM_MAX 8000.0f           // 目标转速上限
#define GIMBAL_B_FRICTION_RAMP_RPM_PER_SEC 20000.0f // 斜坡加速度，0->6000rpm 约 300ms
#define GIMBAL_B_FRICTION_KP_DEFAULT 5.0f           // 台架起点，实弹前可放大
#define GIMBAL_B_FRICTION_KI_DEFAULT 50.0f          // Ki = Kp / Ti，这里 Ti 约 0.1s
#define GIMBAL_B_FRICTION_KP_MAX 100.0f
#define GIMBAL_B_FRICTION_KI_MAX 500.0f
#define GIMBAL_B_FRICTION_MAX_OUT 9000.0f      // 速度环输出上限，降低起转瞬间 24V 母线跌压
#define GIMBAL_B_FRICTION_INTEGRAL_LIMIT 3000.0f
#define GIMBAL_B_FRICTION_COEF_A 3000.0f // 变速积分：放宽到 3000+1500 deg/s，防止大负载下积分被锁死
#define GIMBAL_B_FRICTION_COEF_B 1500.0f
#define GIMBAL_B_FRICTION_TEMP_LIMIT 75U // 电机温度到达该值自动停机

/* 一键发射：两轮到速 (>=75%) 即开拨弹盘；停火先停拨弹，摩擦轮保持 1.5s 便于连续点射。 */
#define GIMBAL_B_SHOOT_READY_MIN_RATIO 0.75f         // 实测转速达到目标 75%（如 4500rpm）即允许供弹
#define GIMBAL_B_SHOOT_SPINUP_TIMEOUT_MS 2000U       // 到速超时，防止卡死在起转阶段
#define GIMBAL_B_SHOOT_CLEAR_MS 1500U                // 停拨弹后两轮保持热机 1.5s，便于自瞄连发/点射
#define GIMBAL_B_FEED_SPEED_DEFAULT 20.0f            // 拨弹盘输出轴目标 rad/s
#define GIMBAL_B_FEED_SPEED_MAX 25.0f
#define GIMBAL_B_SHOOT_RPM_DEFAULT 6000.0f           // 一键发射使用的轮速
#define GIMBAL_B_SHOOT_RPM_MIN 3000.0f               // 低于该值时一键发射直接改用默认轮速
#define GIMBAL_B_GEARED_KP_DEFAULT 2.5f              // 拨弹盘速度环稳定增益（避免轻惯量/背隙下左右振荡）
#define GIMBAL_B_GEARED_KI_DEFAULT 1.5f
#define GIMBAL_B_FEED_RAMP_RAD_PER_SEC2 40.0f        // 拨弹斜坡 0->20rad/s 约 0.5s
#define GIMBAL_B_JAM_SPEED_THRESH 1.0f               // 供弹中实测转速低于该值(rad/s)判堵转
#define GIMBAL_B_JAM_DETECT_MS 250U                  // 连续堵转 250ms 自动触发退弹
#define GIMBAL_B_UNJAM_REVERSE_MS 150U               // 反转退弹时长 150ms
#define GIMBAL_B_UNJAM_SPEED (-8.0f)                 // 退弹速度 rad/s

/**
 * @brief 一键发射状态机
 *
 *   gb_shoot=1          gb_shoot=0
 *   ─────────► SPINUP ───► FEEDING ───► CLEARING ───► OFF
 *               (等到速)   (拨弹中)      (清弹 250ms)
 *                  │ 超时 2s
 *                  └──────► OFF（打警告日志）
 */
typedef enum
{
    SHOOT_OFF = 0,   // 全停：两轮不转、拨弹盘停
    SHOOT_SPINUP,    // 两轮起转，等待进入目标 ±5%
    SHOOT_FEEDING,   // 两轮到速，拨弹盘按 feed_speed 供弹
    SHOOT_CLEARING,  // 停火：拨弹盘已停，两轮继续转 250ms 把余弹打出去
} ShootState_e;

/**
 * @brief 一片摩擦轮（直驱 M3508）的运行状态
 * @note  target_rpm 是操作手给的目标，ramp_rpm 是斜坡后的实际给定；
 *        两者分开是为了让目标突变（比如 0→6000）不会直接砸进 PID。
 */
typedef struct
{
    DJIMotorInstance *motor;        // 驱动层实例，CAN 注册在 DJIMotorInit 里完成
    uint32_t last_feed_cnt;         // 上次看到的反馈计数，用于判断有没有新帧
    uint32_t last_feedback_tick;    // 最近一次收到反馈的时刻（HAL_GetTick）
    uint8_t feedback_online;        // 1 = 20ms 内有反馈
    uint8_t enabled;                // 1 = 允许输出；掉线/过温会被清零
    float target_rpm;               // 目标转速，rpm（电机轴）
    float ramp_rpm;                 // 斜坡后的实际给定，rpm
} GimbalBDirectMotor;

static GimbalBDirectMotor direct_motors[2]; // 左（ID 2）、右（ID 3）
static DJIMotorInstance *geared_motor;
static float geared_target;
static uint8_t geared_feedback_online;

/* 一键发射状态。 */
static ShootState_e shoot_state = SHOOT_OFF;
static uint32_t shoot_tick;
static float feed_speed = GIMBAL_B_FEED_SPEED_DEFAULT;
static float feed_ramp; // 拨弹给定斜坡，避免一开就满速把弹挤坏
static uint32_t jam_detect_tick;  // 卡弹堵转起始时刻，0 表示未堵转
static uint32_t unjam_until_tick; // 退弹结束时刻，0 表示未处于退弹阶段

/* 使能一台摩擦轮。反馈离线时拒绝并记录，避免"发了命令没反应"的困惑。 */
static void GimbalBDirectEnable(int index, uint8_t enable)
{
    GimbalBDirectMotor *direct = &direct_motors[index];

    if (enable && !direct->feedback_online)
    {
        LOGWARNING("[gimbal_b] friction motor %d offline, enable ignored", index);
        direct->enabled = 0U;
        return;
    }
    direct->enabled = enable;
}

/* 清速度环历史：积分、微分和斜坡都从当前实测重新开始。 */
static void GimbalBDirectReset(GimbalBDirectMotor *direct)
{
    PIDInstance *pid = &direct->motor->motor_controller.speed_PID;

    pid->Iout = 0.0f;
    pid->ITerm = 0.0f;
    pid->Output = 0.0f;
    pid->Last_Err = 0.0f;
    pid->Last_Measure = direct->motor->measure.speed_aps;
    direct->motor->motor_controller.pid_ref = 0.0f;
    direct->ramp_rpm = 0.0f;
}

/* 两轮是否都已到速：用于"到速后再开拨弹"的时序判断。 */
static uint8_t GimbalBFrictionReady(void)
{
    for (size_t i = 0; i < sizeof(direct_motors) / sizeof(direct_motors[0]); ++i)
    {
        const GimbalBDirectMotor *direct = &direct_motors[i];

        if (!direct->feedback_online || !direct->enabled)
            return 0;

        const float target = direct->target_rpm * RPM_2_ANGLE_PER_SEC; // rpm -> deg/s
        if (fabsf(target) < 1.0f)
            continue; // 目标为 0 时不需要到速

        // 右轮电机轴反转，先把实测速度统一到"机器人正方向"再比较。
        // 两片摩擦轮同向达到目标转速 75% 以上即视为就绪，避免 ±5% 过严导致永远卡在 SPINUP。
        const float direction =
            direct->motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
        if (direction * direct->motor->measure.speed_aps < fabsf(target) * GIMBAL_B_SHOOT_READY_MIN_RATIO)
            return 0;
    }
    return 1;
}

/**
 * @brief 初始化三台电机，全部按速度环注册
 * @note  必须在调度器启动前调用（RobotInit 里）。
 *        拨弹盘用 19:1 减速，对外单位是输出轴 rad/s；摩擦轮直驱，对外单位是 rpm。
 */
void GimbalBInit(void)
{
    // 先配置带减速箱的 M3508，再复用配置注册两台直驱电机。
    Motor_Init_Config_s motor_config = {
        .can_init_config = {
            .can_handle = GIMBAL_B_GEARED_CAN_HANDLE,
            .tx_id = GIMBAL_B_GEARED_MOTOR_ID,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = GIMBAL_B_GEARED_KP_DEFAULT,
                .Ki = GIMBAL_B_GEARED_KI_DEFAULT,
                .Kd = 0.0f,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5500.0f,
                .MaxOut = 8000.0f,
            },
            .current_PID = {
                .Kp = 0.0f,
                .Ki = 0.0f,
                .Kd = 0.0f,
                .Improve = PID_Integral_Limit,
                .IntegralLimit = 5500.0f,
                .MaxOut = 8000.0f,
            },
        },
        .controller_setting_init_config = {
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL, // 正向为进弹方向，反转用于防卡弹退弹
        },
        .motor_type = M3508,
    };

    geared_motor = DJIMotorInit(&motor_config);
    DJIMotorStop(geared_motor); // 等待 CAN 反馈

    // 两台直驱 M3508 是摩擦轮，做成速度闭环；目标 rpm 在任务里斜坡下发。
    Motor_Init_Config_s friction_config = {
        .can_init_config = {
            .can_handle = GIMBAL_B_DIRECT_CAN_HANDLE,
            .tx_id = GIMBAL_B_LEFT_MOTOR_ID,
        },
        .controller_param_init_config = {
            .speed_PID = {
                .Kp = GIMBAL_B_FRICTION_KP_DEFAULT,
                .Ki = GIMBAL_B_FRICTION_KI_DEFAULT,
                .Kd = 0.0f, // 速度反馈已经滤波，微分只会放大噪声
                // 变速积分让爬坡阶段不堆积分，避免到速时过冲；小误差时仍然正常消静差
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_ChangingIntegrationRate,
                .CoefA = GIMBAL_B_FRICTION_COEF_A,
                .CoefB = GIMBAL_B_FRICTION_COEF_B,
                .IntegralLimit = GIMBAL_B_FRICTION_INTEGRAL_LIMIT,
                .MaxOut = GIMBAL_B_FRICTION_MAX_OUT,
            },
        },
        .controller_setting_init_config = {
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = SPEED_LOOP,
            .close_loop_type = SPEED_LOOP,
        },
        .motor_type = M3508,
    };

    direct_motors[0].motor = DJIMotorInit(&friction_config);
    DJIMotorStop(direct_motors[0].motor);

    // 右轮镜像安装：反转标志会让框架把速度参考取负，两轮因此向内对转。
    friction_config.can_init_config.tx_id = GIMBAL_B_RIGHT_MOTOR_ID;
    friction_config.controller_setting_init_config.motor_reverse_flag = MOTOR_DIRECTION_REVERSE;
    direct_motors[1].motor = DJIMotorInit(&friction_config);
    DJIMotorStop(direct_motors[1].motor);
}

/**
 * @brief 周期任务（200Hz），负责"给目标"而不是"算 PID"
 *
 * 执行顺序（顺序本身有含义，别随便调）：
 *   1. 算真实节拍 task_dt（RobotTask 会被互斥量推迟，不能写死 5ms）
 *   2. 两片摩擦轮：在线检测 → 过温保护 → 斜坡 → SetRef
 *   3. 一键发射状态机：SPINUP 到速后才允许 FEEDING
 *   4. 拨弹盘：在线检测 → 使能 → SetRef（rad/s 换成电机轴 deg/s）
 *
 * 注意：这里只写目标，真正的闭环在 DJIMotorControl（1kHz）里跑。
 */
void GimbalBTask(void)
{
    static uint32_t last_feed_cnt;
    static uint32_t last_feedback_tick;
    const volatile DJIMotorInstance *motor = geared_motor;
    uint32_t feed_cnt = motor->feed_cnt;
    uint32_t now = HAL_GetTick();

    // 斜坡按真实节拍推进：RobotTask 因互斥量竞争可能被推迟，不能用固定 5ms。
    static uint32_t last_task_tick;
    float task_dt = (now - last_task_tick) * 0.001f;
    if (last_task_tick == 0U || task_dt <= 0.0f || task_dt > 0.1f)
        task_dt = 0.005f; // 启动首拍或调度被打断时退回标称周期
    last_task_tick = now;

    for (size_t i = 0; i < sizeof(direct_motors) / sizeof(direct_motors[0]); ++i)
    {
        GimbalBDirectMotor *direct = &direct_motors[i];
        const volatile DJIMotorInstance *feedback = direct->motor;
        uint32_t direct_feed_cnt = feedback->feed_cnt;
        if (direct_feed_cnt != direct->last_feed_cnt)
        {
            direct->last_feed_cnt = direct_feed_cnt;
            direct->last_feedback_tick = now;
        }

        direct->feedback_online = direct_feed_cnt != 0U &&
                                  now - direct->last_feedback_tick < GIMBAL_B_FEEDBACK_TIMEOUT_MS;
        if (!direct->feedback_online)
            direct->enabled = 0U; // 反馈恢复后需要重新发送开启命令。

        // 摩擦轮长时间空转温升很快，过温直接撤销使能并留一条日志。
        if (direct->enabled && direct->motor->measure.temperature >= GIMBAL_B_FRICTION_TEMP_LIMIT)
        {
            LOGWARNING("[gimbal_b] friction motor %d over temperature %d, stop", (int)i,
                       direct->motor->measure.temperature);
            direct->enabled = 0U;
        }

        if (direct->enabled)
        {
            // 目标按固定加速度逼近，避免阶跃冲击胶轮和 C620。
            float step = GIMBAL_B_FRICTION_RAMP_RPM_PER_SEC * task_dt;
            float delta = direct->target_rpm - direct->ramp_rpm;
            LIMIT_MIN_MAX(delta, -step, step);
            direct->ramp_rpm += delta;
            DJIMotorSetRef(direct->motor, direct->ramp_rpm * RPM_2_ANGLE_PER_SEC); // rpm -> deg/s
            DJIMotorEnable(direct->motor);
        }
        else
        {
            // 停机期间持续清积分：滑行时误差为负，不清理会在再次使能时带着反向积分冲一下。
            GimbalBDirectReset(direct);
            DJIMotorStop(direct->motor);
            DJIMotorSetRef(direct->motor, 0.0f);
        }
    }

    /* 一键发射时序：两轮先到速，再开拨弹；停机时先停拨弹，延时清弹后停轮。 */
    switch (shoot_state)
    {
    case SHOOT_SPINUP:
        if (GimbalBFrictionReady())
        {
            jam_detect_tick = 0U;
            unjam_until_tick = 0U;
            shoot_state = SHOOT_FEEDING; // 到速，拨弹盘开始供弹（给定走斜坡）
            LOGINFO("[gimbal_b] shooter ready, feed start");
        }
        else if (now - shoot_tick >= GIMBAL_B_SHOOT_SPINUP_TIMEOUT_MS)
        {
            // 起转超时（轮子离线或卡住），整机退出，避免一直空等。
            for (size_t i = 0; i < sizeof(direct_motors) / sizeof(direct_motors[0]); ++i)
                direct_motors[i].enabled = 0U;
            geared_target = 0.0f;
            feed_ramp = 0.0f;
            jam_detect_tick = 0U;
            unjam_until_tick = 0U;
            shoot_state = SHOOT_OFF;
            LOGWARNING("[gimbal_b] shooter spinup timeout, abort");
        }
        break;

    case SHOOT_FEEDING:
    {
        if (unjam_until_tick != 0U)
        {
            if ((int32_t)(now - unjam_until_tick) < 0)
            {
                geared_target = GIMBAL_B_UNJAM_SPEED;
                break;
            }
            unjam_until_tick = 0U;
            feed_ramp = 0.0f;
            jam_detect_tick = 0U;
        }

        // 拨弹给定按固定加速度逼近，避免一开就满速把弹挤变形。
        float step = GIMBAL_B_FEED_RAMP_RAD_PER_SEC2 * task_dt;
        float delta = feed_speed - feed_ramp;
        LIMIT_MIN_MAX(delta, -step, step);
        feed_ramp += delta;
        geared_target = feed_ramp;

        // 卡弹自动检测：供弹斜坡起来后实测转速连续 250ms 低于阈值则反转退弹 150ms
        const float geared_dir =
            geared_motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
        const float actual_rad_s =
            geared_dir * geared_motor->measure.speed_aps * DEGREE_2_RAD / GIMBAL_B_GEARED_REDUCTION_RATIO;
        if (feed_ramp > 5.0f && fabsf(actual_rad_s) < GIMBAL_B_JAM_SPEED_THRESH)
        {
            if (jam_detect_tick == 0U)
                jam_detect_tick = now;
            else if (now - jam_detect_tick >= GIMBAL_B_JAM_DETECT_MS)
            {
                unjam_until_tick = now + GIMBAL_B_UNJAM_REVERSE_MS;
                jam_detect_tick = 0U;
                geared_target = GIMBAL_B_UNJAM_SPEED;
                LOGWARNING("[gimbal_b] loader jam detected, reversing");
            }
        }
        else
        {
            jam_detect_tick = 0U;
        }
        break;
    }

    case SHOOT_CLEARING:
        if (now - shoot_tick >= GIMBAL_B_SHOOT_CLEAR_MS)
        {
            for (size_t i = 0; i < sizeof(direct_motors) / sizeof(direct_motors[0]); ++i)
                direct_motors[i].enabled = 0U;
            feed_ramp = 0.0f;
            shoot_state = SHOOT_OFF;
        }
        break;

    case SHOOT_OFF:
    default:
        break;
    }

    if (feed_cnt != last_feed_cnt)
    {
        last_feed_cnt = feed_cnt;
        last_feedback_tick = now;
    }

    geared_feedback_online = feed_cnt != 0U && now - last_feedback_tick < GIMBAL_B_FEEDBACK_TIMEOUT_MS;
    if (!geared_feedback_online || fabsf(geared_target) < 0.05f)
    {
        if (!geared_feedback_online)
            geared_target = 0.0f;
        PIDInstance *gpid = &geared_motor->motor_controller.speed_PID;
        gpid->Iout = 0.0f;
        gpid->ITerm = 0.0f;
        gpid->Output = 0.0f;
        gpid->Last_Err = 0.0f;
        gpid->Last_Measure = geared_motor->measure.speed_aps;
        DJIMotorStop(geared_motor);
        DJIMotorSetRef(geared_motor, 0.0f);
    }
    else
    {
        DJIMotorEnable(geared_motor);
        // 输出轴目标 rad/s 转为电机轴 deg/s。
        DJIMotorSetRef(geared_motor, geared_target * GIMBAL_B_GEARED_REDUCTION_RATIO * RAD_2_DEGREE);
    }
}

/**
 * @brief 串口调试指令入口（由 gm6020_serialplot.c 解析 name=value# 后调用）
 * @param name  指令名（已去掉 gb_ 前缀）
 * @param value 参数值
 *
 * @note 运行在 RobotTask 里，和闭环共用 motorMutex，所以改 PID 参数是安全的。
 *       所有指令都不做"非法名字报错"，不认识的直接 return，避免误触。
 */
void GimbalBSetPlotParam(const char *name, float value)
{
    /* ---------------- 摩擦轮闭环调试指令 ---------------- */
    if (strcmp(name, "shoot") == 0)
    {
        if (value != 0.0f && value != 1.0f)
            return;

        if (value == 1.0f)
        {
            // 轮速太低（0 或之前的调试值）时直接换成发射用转速，否则沿用当前目标。
            if (direct_motors[0].target_rpm < GIMBAL_B_SHOOT_RPM_MIN)
                direct_motors[0].target_rpm = GIMBAL_B_SHOOT_RPM_DEFAULT;
            if (direct_motors[1].target_rpm < GIMBAL_B_SHOOT_RPM_MIN)
                direct_motors[1].target_rpm = GIMBAL_B_SHOOT_RPM_DEFAULT;

            // 拨弹盘增益被清过（比如上电默认 0），这里补回默认值，否则一键发射只会转轮不供弹。
            if (geared_motor->motor_controller.speed_PID.Kp <= 0.0f)
                geared_motor->motor_controller.speed_PID.Kp = GIMBAL_B_GEARED_KP_DEFAULT;
            if (geared_motor->motor_controller.speed_PID.Ki <= 0.0f)
                geared_motor->motor_controller.speed_PID.Ki = GIMBAL_B_GEARED_KI_DEFAULT;

            GimbalBDirectEnable(0, 1U);
            GimbalBDirectEnable(1, 1U);
            shoot_tick = HAL_GetTick();
            jam_detect_tick = 0U;
            unjam_until_tick = 0U;
            if (GimbalBFrictionReady())
            {
                shoot_state = SHOOT_FEEDING; // 摩擦轮已在高速热机中，立刻供弹
            }
            else
            {
                feed_ramp = 0.0f;
                shoot_state = SHOOT_SPINUP; // 拨弹盘要等到速后才开
            }
        }
        else
        {
            geared_target = 0.0f; // 先停供弹，防止继续吐弹
            feed_ramp = 0.0f;
            jam_detect_tick = 0U;
            unjam_until_tick = 0U;
            shoot_tick = HAL_GetTick();
            shoot_state = SHOOT_CLEARING;
        }
        return;
    }

    if (strcmp(name, "feed") == 0) // 拨弹盘输出轴线速度，rad/s
    {
        LIMIT_MIN_MAX(value, 0.0f, GIMBAL_B_FEED_SPEED_MAX);
        feed_speed = value;
        if (shoot_state == SHOOT_FEEDING)
            geared_target = feed_speed;
        return;
    }

    if (strcmp(name, "en") == 0)
    {
        if (value != 0.0f && value != 1.0f)
            return;
        GimbalBDirectEnable(0, value == 1.0f);
        GimbalBDirectEnable(1, value == 1.0f);
        return;
    }

    if (strcmp(name, "rpm") == 0) // 两轮同一目标
    {
        LIMIT_MIN_MAX(value, 0.0f, GIMBAL_B_FRICTION_RPM_MAX);
        direct_motors[0].target_rpm = value;
        direct_motors[1].target_rpm = value;
        return;
    }

    if (strcmp(name, "rpml") == 0) // 只改左轮
    {
        LIMIT_MIN_MAX(value, 0.0f, GIMBAL_B_FRICTION_RPM_MAX);
        direct_motors[0].target_rpm = value;
        return;
    }

    if (strcmp(name, "rpmr") == 0) // 只改右轮
    {
        LIMIT_MIN_MAX(value, 0.0f, GIMBAL_B_FRICTION_RPM_MAX);
        direct_motors[1].target_rpm = value;
        return;
    }

    if (strcmp(name, "kp") == 0)
    {
        LIMIT_MIN_MAX(value, 0.0f, GIMBAL_B_FRICTION_KP_MAX);
        for (size_t i = 0; i < sizeof(direct_motors) / sizeof(direct_motors[0]); ++i)
            direct_motors[i].motor->motor_controller.speed_PID.Kp = value;
        return;
    }

    if (strcmp(name, "ki") == 0)
    {
        LIMIT_MIN_MAX(value, 0.0f, GIMBAL_B_FRICTION_KI_MAX);
        for (size_t i = 0; i < sizeof(direct_motors) / sizeof(direct_motors[0]); ++i)
        {
            direct_motors[i].motor->motor_controller.speed_PID.Ki = value;
            direct_motors[i].motor->motor_controller.speed_PID.Iout = 0.0f; // 换 Ki 先清积分
        }
        return;
    }

    if (strcmp(name, "rst") == 0)
    {
        if (value == 0.0f)
            return;
        for (size_t i = 0; i < sizeof(direct_motors) / sizeof(direct_motors[0]); ++i)
            GimbalBDirectReset(&direct_motors[i]);
        return;
    }

    /* ---------------- 兼容旧指令：left/right 单独开关，direct 同时开关 ---------------- */
    if (strcmp(name, "left") == 0 || strcmp(name, "right") == 0 || strcmp(name, "direct") == 0)
    {
        if (value != 0.0f && value != 1.0f)
            return;

        if (strcmp(name, "right") == 0)
            GimbalBDirectEnable(1, value == 1.0f);
        else if (strcmp(name, "left") == 0)
            GimbalBDirectEnable(0, value == 1.0f);
        else
        {
            GimbalBDirectEnable(0, value == 1.0f);
            GimbalBDirectEnable(1, value == 1.0f);
        }
        return;
    }

    PIDInstance *pid = &geared_motor->motor_controller.speed_PID;
    if (strcmp(name, "target") == 0)
    {
        LIMIT_MIN_MAX(value, -GIMBAL_B_OUTPUT_SPEED_LIMIT, GIMBAL_B_OUTPUT_SPEED_LIMIT);
        geared_target = geared_feedback_online ? value : 0.0f;
        return;
    }

    if (strlen(name) != 2U || name[1] != 'o' || value < 0.0f || value > 1000.0f)
        return;

    switch (name[0])
    {
    case 'p':
        pid->Kp = value;
        break;
    case 'i':
        pid->Ki = value;
        pid->Iout = 0.0f;
        break;
    case 'd':
        pid->Kd = value;
        break;
    }
}

/**
 * @brief 打包一帧示波数据（0xAC 帧，11 个 float）
 *
 * 通道映射（与 GimbalB-ID1-SerialPlot.ini 一一对应）：
 *   ch1  拨弹盘输出轴实测速度        rad/s
 *   ch2  拨弹盘目标                  rad/s
 *   ch3  拨弹盘 CAN 在线             0/1
 *   ch4  左轮实测转速                rpm（已按安装方向取正）
 *   ch5  左轮电流反馈                C620 原始值
 *   ch6  左轮速度环输出（电流指令）   C620 原始值
 *   ch7  左轮在线                    0/1
 *   ch8~ch11  右轮同上四路
 */
void GimbalBGetPlotData(float data[GIMBAL_B_PLOT_CHANNELS])
{
    const volatile DJI_Motor_Measure_s *measure = &geared_motor->measure;

    const float geared_dir =
        geared_motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
    data[0] = geared_dir * measure->speed_aps * DEGREE_2_RAD / GIMBAL_B_GEARED_REDUCTION_RATIO;
    data[1] = geared_target;
    data[2] = geared_feedback_online;
    for (size_t i = 0; i < sizeof(direct_motors) / sizeof(direct_motors[0]); ++i)
    {
        const GimbalBDirectMotor *direct = &direct_motors[i];
        const volatile DJI_Motor_Measure_s *direct_measure = &direct->motor->measure;
        // 右轮反转：三路数据统一到机器人正方向，两轮曲线才能直接对比。
        const float direction =
            direct->motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE ? -1.0f : 1.0f;
        float *channels = &data[3U + i * 4U];
        channels[0] = direction * direct_measure->speed_aps / RPM_2_ANGLE_PER_SEC; // rpm
        channels[1] = direction * (float)direct_measure->real_current;
        channels[2] = direct->enabled
                          ? direction * direct->motor->motor_controller.speed_PID.Output
                          : 0.0f; // 停机时驱动层会把这两个字节清零，图上就画 0
        channels[3] = direct->feedback_online;
    }
}
