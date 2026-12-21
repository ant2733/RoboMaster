#include "gimbal.h"
#include "robot_def.h"
#include "dji_motor.h"
#include "dmmotor.h"
#include "ins_task.h"
#include "bsp_flash.h"
#include "bsp_log.h"
#include <string.h>
#include <math.h>

#define GIMBAL_YAW_SPEED_LIMIT 500.0f // deg/s
#define GIMBAL_YAW_ANGLE_LIMIT 180.0f // deg

static DJIMotorInstance *yaw_motor;
static DMMotorInstance *pitch_motor;
static float yaw_angle_zero;
static float yaw_target = 0.0f; // 相对于上电位置，单位 deg；0 = 上电后原地保持
static uint8_t yaw_angle_mode = 1;
static uint8_t yaw_feedback_started;
static uint8_t yaw_running; // 当前是否已使能，用于掉线后自动恢复
static const float pitch_target = 0.0f; // 相对于电机编码器零位，单位 rad

/* ---------------- 视觉接管 ---------------- */
/* 视觉（同济 sp_vision_25）给出的 yaw/pitch 是世界系绝对角，单位 rad。
 * 这里把它换算到本板的编码器坐标系：
 *   yaw   : 零点 = 上电时记录的 yaw_angle_zero
 *   pitch : 零点 = 首帧反馈时记录的 pitch_angle_zero
 *
 * 下面三个宏必须上实车确认，接反了会直接往反方向打死：
 *   GIMBAL_VISION_YAW_SIGN   视觉 yaw 增大时，GM6020 total_angle 是否也增大
 *   GIMBAL_VISION_PITCH_SIGN 视觉 pitch 向上为负，DM 电机 position 是否向上增大
 * 确认方法：手动把云台转到 0.2rad，看上报的角度是不是 +0.2 左右。 */
#define GIMBAL_VISION_YAW_SIGN (1.0f)
#define GIMBAL_VISION_PITCH_SIGN (1.0f)

/* 视觉 pitch 相对水平零点的机械限幅，防止解算跳变把云台顶死 */
#define GIMBAL_VISION_PITCH_MIN_RAD (-0.40f)
#define GIMBAL_VISION_PITCH_MAX_RAD (0.35f)
#define GIMBAL_VISION_PITCH_STEP_RAD (0.02f) /* 5ms 周期每拍最多 0.02 rad (4 rad/s) */

#define GIMBAL_RAD_TO_DEG 57.29578f
#define GIMBAL_DEG_TO_RAD 0.017453293f

static uint8_t vision_active; // 视觉是否正在接管
static float vision_yaw_rad, vision_yaw_vel_rad;
static float vision_pitch_rad, vision_pitch_vel_rad;
/* 视觉 yaw 角速度前馈，deg/s。dji_motor 每拍把它加进速度环参考。 */
static float vision_yaw_vel_aps;
static float pitch_angle_zero;
static float pitch_hold_ref;
static uint8_t pitch_zero_ready;

/* ==========================================================================
 * yaw 标定与限位
 *
 * 线缆长度决定 yaw 只能在中位左右各 30° 内活动。零点必须跨断电固定，
 * 所以用 GM6020 的绝对单圈编码器：标定时把三个物理位置（0°、+30°、-30°）
 * 对应的绝对角写进 Flash，之后每次上电都能换算回同一个物理零点。
 * ========================================================================== */
#define YAW_CAL_MAGIC 0x59415731UL /* "YAW1" */
#define YAW_CAL_FLASH_ADDR ADDR_FLASH_SECTOR_11
#define YAW_HOME_SPEED_DPS 60.0f          /* 回中速度 deg/s */
#define YAW_HOME_STEP_DEG (YAW_HOME_SPEED_DPS * 0.005f) /* 任务周期 5ms */
#define YAW_HOME_WINDOW_DEG 2.0f          /* 到位判定窗口 */
#define YAW_HOME_SETTLE_TICKS 60U         /* 连续 300ms 到位才算完成 */
/* 越界保护：正常越界不撒手，电机继续顶在限位上；
 * 只有被硬扳到明显离谱才停机，避免长时间堵转，回到 RECOVER 以内自动恢复。 */
/* 虚拟墙：没有视觉接管时，云台在 ±限位内是"松"的（手可以自由转），
 * 只有接近/超出限位才由电机顶住。这样手推时感觉像一根软绳 + 两端硬挡。 */
#define YAW_WALL_ENGAGE_DEG 2.0f          /* 距限位多少度开始顶住 */
#define YAW_WALL_RELEASE_DEG 8.0f         /* 回到距限位多少度才松开（滞回） */
#define YAW_LIMIT_TRIP_DEG 20.0f          /* 被外力硬扳到"限位+20°"才停机 */
#define YAW_LIMIT_RECOVER_DEG 5.0f        /* 回到限位+5°以内恢复 */
#define YAW_HOME_TIMEOUT_MS 8000U         /* 回中超时，超时后放开视觉 */

typedef struct
{
    uint32_t magic;
    float zero_abs;  /* 0° 对应的 GM6020 绝对角（0~360） */
    float plus_abs;  /* 正方向限位对应的绝对角 */
    float minus_abs; /* 负方向限位对应的绝对角 */
    uint32_t crc;
} YawCalib_s;

static YawCalib_s yaw_calib;
static uint8_t yaw_calib_valid;
static uint8_t yaw_cap_mask; /* bit0 零点 bit1 正限位 bit2 负限位 */
static float yaw_limit_pos = 30.0f;
static float yaw_limit_neg = -30.0f;
static uint8_t yaw_free;  /* 标定自由模式：电机不输出，可手转 */
static uint8_t yaw_homed; /* 回中完成 */
static uint8_t yaw_fault; /* 超限停机 */
/* 默认 0：虚拟墙。上电仍然会先回中到零点（回中在 homed 之前执行），
 * 回中完成后松开电机，±限位内无阻力、到边界顶住。
 * 想让云台回中后一直保持，发 yhold=1#。 */
static uint8_t yaw_hold_mode;
static uint8_t yaw_wall_hold;      /* 虚拟墙正在顶住 */
static uint8_t yaw_released;       /* 主动松开电机（虚拟墙范围内） */
static uint32_t home_settle;
static uint32_t yaw_boot_tick;
static float yaw_home_ref;      /* 回中斜坡的参考值（独立推进） */
static uint8_t home_ref_valid;  /* 参考值是否已用当前位置初始化 */
static float yaw_lock_offset; /* 编码器→IMU yaw 的锁定偏置（rad） */

/* 角度归到 [-180,180) */
static float wrap180f(float deg)
{
    while (deg >= 180.0f)
        deg -= 360.0f;
    while (deg < -180.0f)
        deg += 360.0f;
    return deg;
}

/* 弧度归到 [-π,π) */
static float wrap_pi(float rad)
{
    while (rad >= 3.14159265f)
        rad -= 6.28318531f;
    while (rad < -3.14159265f)
        rad += 6.28318531f;
    return rad;
}

static uint32_t YawCalibCrc(const YawCalib_s *c)
{
    const uint32_t *w = (const uint32_t *)c;
    uint32_t sum = 0x5A5A5A5AU;
    uint32_t i;
    for (i = 0U; i < 4U; ++i)
        sum = (sum << 1) ^ (sum >> 31) ^ w[i];
    return sum;
}

/* 根据三个标定点重算限位区间 */
static void YawCalibApplyLimits(void)
{
    float rel_plus = wrap180f(yaw_calib.plus_abs - yaw_calib.zero_abs);
    float rel_minus = wrap180f(yaw_calib.minus_abs - yaw_calib.zero_abs);

    yaw_limit_pos = (rel_plus > rel_minus) ? rel_plus : rel_minus;
    yaw_limit_neg = (rel_plus > rel_minus) ? rel_minus : rel_plus;

    LOGINFO("[gimbal] yaw limit +%d/-%d mdeg", (int)(yaw_limit_pos * 1000.0f),
            (int)(-yaw_limit_neg * 1000.0f));
}

static void YawCalibLoad(void)
{
    uint32_t i;
    flash_read(YAW_CAL_FLASH_ADDR, (uint32_t *)&yaw_calib, sizeof(yaw_calib) / 4U);

    if (yaw_calib.magic != YAW_CAL_MAGIC || yaw_calib.crc != YawCalibCrc(&yaw_calib))
    {
        for (i = 0U; i < sizeof(yaw_calib) / 4U; ++i)
            ((uint32_t *)&yaw_calib)[i] = 0U;
        yaw_calib_valid = 0U;
        LOGWARNING("[gimbal] yaw calib not found, power-on position used as zero");
        return;
    }

    yaw_calib_valid = 1U;
    YawCalibApplyLimits();
    LOGINFO("[gimbal] yaw calib loaded, zero=%d mdeg", (int)(yaw_calib.zero_abs * 1000.0f));
}

static uint8_t YawCalibSave(void)
{
    yaw_calib.magic = YAW_CAL_MAGIC;
    yaw_calib.crc = 0U;
    yaw_calib.crc = YawCalibCrc(&yaw_calib);

    flash_erase_address(YAW_CAL_FLASH_ADDR, 1U);
    if (flash_write_single_address(YAW_CAL_FLASH_ADDR, (uint32_t *)&yaw_calib,
                                   sizeof(yaw_calib) / 4U) != 0)
    {
        LOGERROR("[gimbal] yaw calib save failed");
        return 0U;
    }

    yaw_calib_valid = 1U;
    YawCalibApplyLimits();
    LOGINFO("[gimbal] yaw calib saved");
    return 1U;
}

void GimbalInit(void)
{
    YawCalibLoad();
    yaw_boot_tick = HAL_GetTick();

    /* 配置 yaw 轴 GM6020。 */
    Motor_Init_Config_s yaw_config = {
        .can_init_config = {
            .can_handle = GIMBAL_YAW_CAN_HANDLE,
            .tx_id = GIMBAL_YAW_CAN_ID,
        },
        .controller_param_init_config = {
            .angle_PID = {
                /* 比例增益 */
                .Kp = 8,
                /* 角度环积分增益设为0 */
                .Ki = 0,
                /* 微分增益设为0 */
                .Kd = 0,
                /* 误差绝对值小于0.1时不再进行PID输出，减少静止抖动 */
                .DeadBand = 0.1,
                /* 启用梯形积分、积分限幅和测量微分先行 */
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                /* 限制角度环积分项累积量 */
                .IntegralLimit = 100,
                /* 限制角度环输出，即限制速度环参考量 */
                .MaxOut = 500,
            },
            .speed_PID = {
                /* 比例增益 */
                .Kp = 50,
                /* 积分增益 */
                .Ki = 200,
                /* 微分增益设为0 */
                .Kd = 0,
                /* 启用梯形积分、积分限幅和测量微分先行 */
                .Improve = PID_Trapezoid_Intergral | PID_Integral_Limit | PID_Derivative_On_Measurement,
                /* 限制速度环积分项累积量 */
                .IntegralLimit = 3000,
                /* 限制速度环输出，即限制电机电流参考量 */
                .MaxOut = 20000,
            },
        },
        .controller_setting_init_config = {
            .angle_feedback_source = MOTOR_FEED,
            .speed_feedback_source = MOTOR_FEED,
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_AND_SPEED_LOOP,
        },
        .motor_type = GM6020,
    };

    /* 配置 pitch 轴 DM-J4310P。 */
    Motor_Init_Config_s pitch_config = {
        .can_init_config = {
            .can_handle = GIMBAL_PITCH_CAN_HANDLE,
            .tx_id = GIMBAL_PITCH_CAN_ID,
            .rx_id = GIMBAL_PITCH_MASTER_ID,
        },
        .controller_param_init_config = {
            .angle_PID = {
                .Kp = 10.0f, // N·m/rad
                .Kd = 1.0f, // N·m·s/rad
            },
        },
        .controller_setting_init_config = {
            .outer_loop_type = ANGLE_LOOP,
            .close_loop_type = ANGLE_LOOP,
            .motor_reverse_flag = MOTOR_DIRECTION_NORMAL,
        },
    };

    yaw_motor = DJIMotorInit(&yaw_config);
    /* 速度前馈的数据源，具体是否生效由 feedforward_flag 决定 */
    yaw_motor->motor_controller.speed_feedforward_ptr = &vision_yaw_vel_aps;
    DJIMotorStop(yaw_motor); // 收到首帧角度反馈后再使能
    pitch_motor = DMMotorInit(&pitch_config);
    DMMotorSetRef(pitch_motor, pitch_target);
}

void GimbalTask(void)
{
    static uint32_t last_feed_cnt;
    static uint32_t last_feedback_tick;

    // feed_cnt 保存最近一帧电机反馈的 DWT 周期计数。
    const volatile DJIMotorInstance *motor = yaw_motor;
    uint32_t feed_cnt = motor->feed_cnt;
    uint32_t now = HAL_GetTick();

    if (feed_cnt != last_feed_cnt)
    {
        last_feed_cnt = feed_cnt;
        last_feedback_tick = now;

        if (!yaw_feedback_started)
        {
            /* 用 Flash 标定的绝对零点换算 total_angle 坐标系里的零点；
             * 没标定过就退回上电位置（限位仍然生效）。 */
            if (yaw_calib_valid)
            {
                float boot_rel = wrap180f(motor->measure.angle_single_round - yaw_calib.zero_abs);
                yaw_angle_zero = motor->measure.total_angle - boot_rel;
            }
            else
            {
                yaw_angle_zero = motor->measure.total_angle;
            }
            yaw_feedback_started = 1;
        }

        if (yaw_free || yaw_fault || yaw_released)
        {
            DJIMotorStop(yaw_motor);
            yaw_running = 0;
        }
        else if (!yaw_running)
        {
            yaw_motor->motor_controller.angle_PID.Last_Measure = motor->measure.total_angle;
            yaw_motor->motor_controller.speed_PID.Last_Measure = motor->measure.speed_aps;
            DJIMotorEnable(yaw_motor);
            yaw_running = 1;
        }
    }

    /* 回中一直不成功（电机离线或卡住）也要放行，不能让视觉一直等帧 */
    if (!yaw_homed && !yaw_free && (now - yaw_boot_tick > YAW_HOME_TIMEOUT_MS))
    {
        yaw_homed = 1;
        LOGWARNING("[gimbal] yaw home timeout, release");
    }

    if (yaw_feedback_started)
    {
        float cur = motor->measure.total_angle;

        if (yaw_free)
        {
            /* 标定模式：电机不输出，编码器照常反馈，可以手转 */
            DJIMotorStop(yaw_motor);
            yaw_running = 0;
            yaw_homed = 0;
            home_settle = 0;
            home_ref_valid = 0U;
        }
        else if (!yaw_homed)
        {
            /* 上电回中：用一个独立推进的参考值 yaw_home_ref 做斜坡。
             *
             * 注意不能写成 "目标 = cur + 一小步"：那样角度环的误差永远只有
             * 那一小步（0.3°），PID 输出只有 ~2.4deg/s，云台会以每秒两三度
             * 的速度爬回去。参考值必须自己按速率往前走，误差才会累积成
             * "需要的速度"，云台才会真的按 YAW_HOME_SPEED_DPS 转。 */
            float err;

            if (!home_ref_valid)
            {
                yaw_home_ref = cur;
                home_ref_valid = 1U;
            }

            err = yaw_angle_zero - yaw_home_ref;
            LIMIT_MIN_MAX(err, -YAW_HOME_STEP_DEG, YAW_HOME_STEP_DEG);
            yaw_home_ref += err;

            if (fabsf(yaw_angle_zero - cur) < YAW_HOME_WINDOW_DEG)
                home_settle++;
            else
                home_settle = 0;

            if (home_settle >= YAW_HOME_SETTLE_TICKS)
            {
                yaw_homed = 1;
                home_ref_valid = 0U;
                LOGINFO("[gimbal] yaw homed");
            }

            yaw_motor->motor_settings.feedforward_flag = FEEDFORWARD_NONE;
            DJIMotorSetRef(yaw_motor, yaw_home_ref);
        }
        else
        {
            /* 正常运行：视觉目标或手动目标，统一夹到标定出来的左右限位 */
            float target;
            float act = wrap180f(cur - yaw_angle_zero);

            if (vision_active && yaw_angle_mode)
            {
                /* 视觉接管：必须闭环跟随 */
                yaw_released = 0U;
                target = vision_yaw_rad * GIMBAL_RAD_TO_DEG * GIMBAL_VISION_YAW_SIGN;
                yaw_motor->motor_settings.feedforward_flag = SPEED_FEEDFORWARD;
                LIMIT_MIN_MAX(target, yaw_limit_neg, yaw_limit_pos);
                DJIMotorSetRef(yaw_motor, yaw_angle_zero + target);
            }
            else if (yaw_angle_mode && !yaw_hold_mode)
            {
                /* 虚拟墙：范围内松开电机，靠近限位才顶住 */
                if (act > yaw_limit_pos - YAW_WALL_ENGAGE_DEG ||
                    act < yaw_limit_neg + YAW_WALL_ENGAGE_DEG)
                {
                    if (!yaw_wall_hold)
                    {
                        /* 刚贴上墙，清掉积分和上一拍测量值，避免顶一下冲击 */
                        yaw_motor->motor_controller.angle_PID.Iout = 0.0f;
                        yaw_motor->motor_controller.speed_PID.Iout = 0.0f;
                        yaw_motor->motor_controller.angle_PID.Last_Measure = cur;
                        yaw_motor->motor_controller.speed_PID.Last_Measure =
                            yaw_motor->measure.speed_aps;
                        yaw_wall_hold = 1U;
                    }
                }
                else if (act < yaw_limit_pos - YAW_WALL_RELEASE_DEG &&
                         act > yaw_limit_neg + YAW_WALL_RELEASE_DEG)
                {
                    yaw_wall_hold = 0U;
                }

                if (yaw_wall_hold)
                {
                    yaw_released = 0U;
                    target = act;
                    LIMIT_MIN_MAX(target, yaw_limit_neg, yaw_limit_pos);
                    yaw_motor->motor_settings.feedforward_flag = FEEDFORWARD_NONE;
                    DJIMotorSetRef(yaw_motor, yaw_angle_zero + target);
                }
                else
                {
                    /* 墙内：电机不输出，手可以自由转，编码器照常读数 */
                    yaw_released = 1U;
                    DJIMotorStop(yaw_motor);
                    yaw_running = 0U;
                }
            }
            else
            {
                yaw_released = 0U;
                yaw_wall_hold = 0U;
                target = yaw_angle_mode ? yaw_target : 0.0f;
                yaw_motor->motor_settings.feedforward_flag = FEEDFORWARD_NONE;
                if (yaw_angle_mode)
                {
                    LIMIT_MIN_MAX(target, yaw_limit_neg, yaw_limit_pos);
                    DJIMotorSetRef(yaw_motor, yaw_angle_zero + target);
                }
                else
                {
                    DJIMotorSetRef(yaw_motor, target);
                }
            }

            /* 越界保护：目标已经夹在限位上，电机继续把云台顶回来。
             * 只有被外力硬扳到"限位+20°"才停机，防止长时间堵转；
             * 回到"限位+5°"以内自动恢复。 */
            {
                if (act > yaw_limit_pos + YAW_LIMIT_TRIP_DEG ||
                    act < yaw_limit_neg - YAW_LIMIT_TRIP_DEG)
                {
                    if (!yaw_fault)
                    {
                        LOGWARNING("[gimbal] yaw forced far beyond limit, motor stopped");
                        yaw_fault = 1;
                        DJIMotorStop(yaw_motor);
                        yaw_running = 0;
                    }
                }
                else if (yaw_fault &&
                         act < yaw_limit_pos + YAW_LIMIT_RECOVER_DEG &&
                         act > yaw_limit_neg - YAW_LIMIT_RECOVER_DEG)
                {
                    yaw_fault = 0;
                    LOGINFO("[gimbal] yaw back in range");
                }
            }

            /* 编码器锁 IMU yaw：视觉的世界 0° 恒等于机械零点，且无累积漂移 */
            if (INS_IsReady())
            {
                float enc_rel = wrap180f(cur - yaw_angle_zero) * GIMBAL_DEG_TO_RAD * GIMBAL_VISION_YAW_SIGN;
                float desired_offset = wrap_pi(enc_rel - INS_GetYawRaw());
                float lock_err = wrap_pi(desired_offset - yaw_lock_offset);

                yaw_lock_offset = wrap_pi(yaw_lock_offset + 0.1f * lock_err);
                INS_SetYawOffset(yaw_lock_offset);
            }
        }
    }

    // 反馈超时先停机，恢复后自动重新使能，不会一直停在停机状态。
    if (yaw_running && (now - last_feedback_tick >= 20U))
    {
        DJIMotorStop(yaw_motor);
        yaw_running = 0;
    }

    // 首次拿到反馈时结合 IMU 重力倾角标定水平 pitch 零点，使 0 rad 恒对应水平面
    if (!pitch_zero_ready && pitch_motor->feedback_received)
    {
        float init_world_pitch = 0.0f;
        if (INS_IsReady())
        {
            float q[4];
            INS_GetQuaternion(q);
            float sinp = 2.0f * (q[0] * q[2] - q[3] * q[1]);
            LIMIT_MIN_MAX(sinp, -1.0f, 1.0f);
            /* 本车 C 板相对云台绕 Z 旋转 180°，低头时 IMU q_pitch 变负；
             * 视觉系低头为正，故 world_pitch (+down) = -q_pitch。 */
            init_world_pitch = -asinf(sinp);
        }
        pitch_angle_zero = pitch_motor->measure.position - init_world_pitch * GIMBAL_VISION_PITCH_SIGN;
        pitch_hold_ref = pitch_motor->measure.position;
        pitch_zero_ready = 1;
    }

    if (pitch_zero_ready)
    {
        if (pitch_motor->feedback_state != 1U)
        {
            /* 电机未处于使能态（例如瞬时跌压保护后恢复中）时同步当前位置，防止复能瞬间猛甩 */
            pitch_hold_ref = pitch_motor->measure.position;
        }
        else
        {
            float target_pos = pitch_hold_ref;
            if (vision_active)
            {
                float pitch_rel = vision_pitch_rad * GIMBAL_VISION_PITCH_SIGN;
                LIMIT_MIN_MAX(pitch_rel, GIMBAL_VISION_PITCH_MIN_RAD, GIMBAL_VISION_PITCH_MAX_RAD);
                target_pos = pitch_angle_zero + pitch_rel;
            }
            /* 丢目标时保持当前 Pitch 位置不猛甩回 0 点；追踪时做斜坡限速防抖动。 */
            float delta = target_pos - pitch_hold_ref;
            LIMIT_MIN_MAX(delta, -GIMBAL_VISION_PITCH_STEP_RAD, GIMBAL_VISION_PITCH_STEP_RAD);
            pitch_hold_ref += delta;
        }
        DMMotorSetRef(pitch_motor, pitch_hold_ref);
    }
    else
        DMMotorSetRef(pitch_motor, pitch_target);
}

void GimbalSetYawPlotParam(const char *name, float value)
{
    Motor_Controller_s *controller = &yaw_motor->motor_controller;
    const volatile DJI_Motor_Measure_s *measure = &yaw_motor->measure;

    if (strcmp(name, "target") == 0)
    {
        if (yaw_angle_mode)
        {
            /* 角度模式走标定限位，速度模式走速度上限 */
            LIMIT_MIN_MAX(value, yaw_limit_neg, yaw_limit_pos);
        }
        else
        {
            LIMIT_MIN_MAX(value, -GIMBAL_YAW_SPEED_LIMIT, GIMBAL_YAW_SPEED_LIMIT);
        }
        yaw_target = value;
        return;
    }

    if (strcmp(name, "mode") == 0)
    {
        if ((value != 0.0f && value != 1.0f) || yaw_angle_mode == (uint8_t)value)
            return;

        yaw_angle_mode = (uint8_t)value;
        yaw_target = 0.0f;
        /* 标定过的零点不能被动过，否则限位会跟着漂 */
        if (yaw_angle_mode && !yaw_calib_valid)
            yaw_angle_zero = measure->total_angle;
        controller->angle_PID.Iout = 0.0f;
        controller->speed_PID.Iout = 0.0f;
        controller->angle_PID.Last_Measure = measure->total_angle;
        controller->speed_PID.Last_Measure = measure->speed_aps;
        DJIMotorOuterLoop(yaw_motor, yaw_angle_mode ? ANGLE_LOOP : SPEED_LOOP);
        return;
    }

    if (strlen(name) != 2U || value < 0.0f || value > 1000.0f)
        return;
    if (name[1] != 'o' && name[1] != 'a')
        return;

    PIDInstance *pid = name[1] == 'o' ? &controller->speed_PID : &controller->angle_PID;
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

void GimbalGetYawPlotData(float data[GIMBAL_YAW_PLOT_CHANNELS])
{
    const volatile DJI_Motor_Measure_s *measure = &yaw_motor->measure;
    const PIDInstance *speed = &yaw_motor->motor_controller.speed_PID;
    const PIDInstance *angle = &yaw_motor->motor_controller.angle_PID;

    data[0] = measure->speed_aps;
    data[1] = yaw_angle_mode ? angle->Output : yaw_target;
    data[2] = yaw_feedback_started ? measure->total_angle - yaw_angle_zero : 0.0f;
    data[3] = yaw_angle_mode ? yaw_target : 0.0f;
    data[4] = yaw_motor->stop_flag == MOTOR_STOP ? 0.0f : speed->Output;
    data[5] = yaw_angle_mode;
    data[6] = speed->Kp;
    data[7] = speed->Ki;
    data[8] = speed->Kd;
    data[9] = angle->Kp;
    data[10] = angle->Ki;
    data[11] = angle->Kd;
}

/* ---------------- 视觉接管接口 ---------------- */

void GimbalSetVisionTarget(float yaw_rad, float yaw_vel_rad, float pitch_rad, float pitch_vel_rad)
{
    vision_yaw_rad = yaw_rad;
    vision_yaw_vel_rad = yaw_vel_rad;
    /* 速度环用 deg/s，视觉给的是 rad/s，符号和角度保持一致 */
    vision_yaw_vel_aps = yaw_vel_rad * GIMBAL_RAD_TO_DEG * GIMBAL_VISION_YAW_SIGN;
    LIMIT_MIN_MAX(vision_yaw_vel_aps, -GIMBAL_YAW_SPEED_LIMIT, GIMBAL_YAW_SPEED_LIMIT);
    vision_pitch_rad = pitch_rad;
    vision_pitch_vel_rad = pitch_vel_rad;
}

void GimbalSetVisionActive(uint8_t active)
{
    /* 标定/自由模式下不接受视觉接管 */
    if (yaw_free)
        active = 0U;
    vision_active = active ? 1U : 0U;
}

uint8_t GimbalGetVisionActive(void)
{
    return vision_active;
}

/* 回中完成且不在标定模式，才允许视觉接管、才开始上发 43 字节帧 */
uint8_t GimbalYawReady(void)
{
    return (yaw_homed && !yaw_free) ? 1U : 0U;
}

/* 是否处于标定自由模式 */
uint8_t GimbalIsFree(void)
{
    return yaw_free;
}

/* ==========================================================================
 * 串口标定指令（name=value#，由 GM6020Serialplot 的 ASCII 通道分发过来）
 *   yfree=1 / 0      进入 / 退出自由标定模式（电机不输出，可手转）
 *   yzero=1          当前位置记为 0°
 *   ypos=1           当前位置记为正向限位
 *   yneg=1           当前位置记为负向限位
 *   ysave=1          校验并写入 Flash
 *   yhome=1          重新回中
 *   yclear=1         清除标定（恢复成上电位置做零点）
 * 返回 1 表示已消费，调用方不用再往下分发。
 * ========================================================================== */
uint8_t GimbalHandleAsciiParam(const char *name, float value)
{
    if (name[0] != 'y')
        return 0U;

    if (strcmp(name, "yfree") == 0)
    {
        yaw_free = (value != 0.0f) ? 1U : 0U;
        yaw_homed = 0;
        home_settle = 0;
        home_ref_valid = 0U;
        yaw_boot_tick = HAL_GetTick();
        if (yaw_free)
        {
            vision_active = 0U;
            LOGINFO("[gimbal] yaw free mode ON, motor released");
        }
        else
        {
            LOGINFO("[gimbal] yaw free mode OFF, homing");
        }
        return 1U;
    }

    /* yhold=0 虚拟墙：±限位内电机松开，手可以自由转，只有到边界才顶住
     * yhold=1 一直保持位置（传统位置环） */
    if (strcmp(name, "yhold") == 0)
    {
        yaw_hold_mode = (value != 0.0f) ? 1U : 0U;
        yaw_wall_hold = 0U;
        yaw_released = 0U;
        LOGINFO("[gimbal] yaw hold mode = %d", (int)yaw_hold_mode);
        return 1U;
    }

    if (strcmp(name, "yzero") == 0 || strcmp(name, "ypos") == 0 ||
        strcmp(name, "yneg") == 0)
    {
        float abs_deg;

        if (!yaw_feedback_started)
        {
            LOGWARNING("[gimbal] no yaw feedback, capture ignored");
            return 1U;
        }

        abs_deg = yaw_motor->measure.angle_single_round;

        if (strcmp(name, "yzero") == 0)
        {
            yaw_calib.zero_abs = abs_deg;
            yaw_cap_mask |= 0x01U;
            /* 立刻把当前位置当成 0°，上位机读到的 yaw 就是"相对新零点转了多少度"，
             * 可以直接照着读数转到 ±30° 再抓点。 */
            yaw_angle_zero = yaw_motor->measure.total_angle;
            LOGINFO("[gimbal] capture ZERO  = %d mdeg", (int)(abs_deg * 1000.0f));
        }
        else if (strcmp(name, "ypos") == 0)
        {
            yaw_calib.plus_abs = abs_deg;
            yaw_cap_mask |= 0x02U;
            LOGINFO("[gimbal] capture PLUS  = %d mdeg", (int)(abs_deg * 1000.0f));
        }
        else
        {
            yaw_calib.minus_abs = abs_deg;
            yaw_cap_mask |= 0x04U;
            LOGINFO("[gimbal] capture MINUS = %d mdeg", (int)(abs_deg * 1000.0f));
        }
        return 1U;
    }

    if (strcmp(name, "ysave") == 0)
    {
        float rel_plus, rel_minus, span;

        if (yaw_cap_mask != 0x07U)
        {
            LOGERROR("[gimbal] save rejected: need zero(=), ypos, yneg first");
            return 1U;
        }

        rel_plus = wrap180f(yaw_calib.plus_abs - yaw_calib.zero_abs);
        rel_minus = wrap180f(yaw_calib.minus_abs - yaw_calib.zero_abs);
        span = rel_plus - rel_minus;

        /* 两个限位点必须落在零点两侧，且张开一个合理角度；同侧说明方向标错了。
         * 允许用户把 ±30 两侧记反（这里会按实际符号排序），但必须一正一负。 */
        if ((rel_plus > 0.0f) == (rel_minus > 0.0f) || span < 10.0f || span > 355.0f)
        {
            LOGERROR("[gimbal] save rejected: plus=%d minus=%d mdeg", (int)(rel_plus * 1000.0f),
                     (int)(rel_minus * 1000.0f));
            return 1U;
        }

        if (YawCalibSave())
        {
            yaw_cap_mask = 0U;
            yaw_feedback_started = 0; /* 下一帧反馈用新零点重算 */
            yaw_homed = 0;
            home_settle = 0;
            home_ref_valid = 0U;
            yaw_boot_tick = HAL_GetTick();
        }
        return 1U;
    }

    if (strcmp(name, "yhome") == 0)
    {
        yaw_free = 0U;
        yaw_homed = 0U;
        yaw_fault = 0U;
        home_settle = 0U;
        home_ref_valid = 0U;
        yaw_boot_tick = HAL_GetTick();
        LOGINFO("[gimbal] yaw re-home requested");
        return 1U;
    }

    if (strcmp(name, "yclear") == 0)
    {
        uint32_t i;
        for (i = 0U; i < sizeof(yaw_calib) / 4U; ++i)
            ((uint32_t *)&yaw_calib)[i] = 0U;
        yaw_calib_valid = 0U;
        yaw_cap_mask = 0U;
        yaw_limit_pos = 30.0f;
        yaw_limit_neg = -30.0f;
        flash_erase_address(YAW_CAL_FLASH_ADDR, 1U);
        yaw_feedback_started = 0;
        yaw_homed = 0;
        home_settle = 0;
        home_ref_valid = 0U;
        yaw_boot_tick = HAL_GetTick();
        LOGWARNING("[gimbal] yaw calib cleared");
        return 1U;
    }

    return 0U;
}

void GimbalGetFeedback(float *yaw_rad, float *yaw_vel_rad, float *pitch_rad, float *pitch_vel_rad)
{
    const volatile DJI_Motor_Measure_s *yaw_measure = &yaw_motor->measure;
    const volatile DM_Motor_Measure_s *pitch_measure = &pitch_motor->measure;

    if (yaw_rad != NULL)
        *yaw_rad = yaw_feedback_started
                       ? (yaw_measure->total_angle - yaw_angle_zero) * GIMBAL_DEG_TO_RAD *
                           GIMBAL_VISION_YAW_SIGN
                       : 0.0f;

    if (yaw_vel_rad != NULL)
        *yaw_vel_rad = yaw_measure->speed_aps * GIMBAL_DEG_TO_RAD * GIMBAL_VISION_YAW_SIGN;

    if (pitch_rad != NULL)
        *pitch_rad = pitch_zero_ready
                         ? (pitch_measure->position - pitch_angle_zero) * GIMBAL_VISION_PITCH_SIGN
                         : 0.0f;

    if (pitch_vel_rad != NULL)
        *pitch_vel_rad = pitch_measure->velocity * GIMBAL_VISION_PITCH_SIGN;
}
