#include "dmmotor.h"
#include <string.h>
#include "general_def.h"
#include "user_lib.h"
#include "string.h"
#include "daemon.h"
#include "stdlib.h"
#include "bsp_log.h"
#include "main.h"

#define DM_ENABLE_RETRY_MS 100U
#define DM_FEEDBACK_TIMEOUT_MS 20U
#define DM_J4310P_TORQUE_LIMIT 12.5f // N·m，区别于协议映射量程
#define DM_MIT_KP_MAX 500.0f
#define DM_MIT_KD_MAX 5.0f

static uint8_t idx;
static DMMotorInstance *dm_motor_instance[DM_MOTOR_CNT];
/* 两个用于将uint值和float值进行映射的函数,在设定发送值和解析反馈值时使用 */
/* 中文说明：将指定物理范围线性映射为固定位数的整数，供电机协议打包。调用端应先保证输入范围。 */
static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (uint16_t)((x - offset) * ((float)((1 << bits) - 1)) / span);
}
/* 中文说明：将协议整数映射回物理量，缩放上下限须与设备协议一致。 */
static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/* 中文说明：把模式码放入电机专用控制帧并交给 CAN 发送。调用者通过后续反馈确认设备状态。 */
static void DMMotorSetMode(DMMotor_Mode_e cmd, DMMotorInstance *motor)
{
    memset(motor->motor_can_instace->tx_buff, 0xff, 7);  // 发送电机指令的时候前面7bytes都是0xff
    motor->motor_can_instace->tx_buff[7] = (uint8_t)cmd; // 最后一位是命令id
    CANTransmit(motor->motor_can_instace, 1);
}

/* 中文说明：解开驱动器反馈中的位置、速度、力矩等字段，换算物理量并刷新在线计时。 */
static void DMMotorDecode(CANInstance *motor_can)
{
    uint16_t tmp; // 用于暂存解析值,稍后转换成float数据,避免多次创建临时变量
    uint8_t *rxbuff = motor_can->rx_buff;
    if (motor_can->rx_len != 8U || (rxbuff[0] & 0x0fU) != (motor_can->tx_id & 0x0fU))
        return;

    DMMotorInstance *motor = (DMMotorInstance *)motor_can->id;
    DM_Motor_Measure_s *measure = &(motor->measure); // 将can实例中保存的id转换成电机实例的指针

    DaemonReload(motor->motor_daemon);

    measure->id = rxbuff[0] & 0x0fU;
    measure->state = rxbuff[0] >> 4;
    measure->last_position = measure->position;
    tmp = (uint16_t)((rxbuff[1] << 8) | rxbuff[2]);
    measure->position = uint_to_float(tmp, DM_P_MIN, DM_P_MAX, 16);

    tmp = (uint16_t)((rxbuff[3] << 4) | rxbuff[4] >> 4);
    measure->velocity = uint_to_float(tmp, DM_V_MIN, DM_V_MAX, 12);

    tmp = (uint16_t)(((rxbuff[4] & 0x0f) << 8) | rxbuff[5]);
    measure->torque = uint_to_float(tmp, DM_T_MIN, DM_T_MAX, 12);

    measure->T_Mos = (float)rxbuff[6];
    measure->T_Rotor = (float)rxbuff[7];
    motor->feedback_state = measure->state;
    motor->last_feedback_tick = HAL_GetTick();
    motor->feedback_received = 1U;
}

/* 中文说明：处理守护模块报告的达妙电机掉线事件。当前函数体留作设备掉线扩展点。 */
static void DMMotorLostCallback(void *motor_ptr)
{
}
/* 中文说明：通过设备模式命令设置编码器参考并等待设备处理，供台架确定机械零位。 */
void DMMotorCaliEncoder(DMMotorInstance *motor)
{
    DMMotorSetMode(DM_CMD_ZERO_POSITION, motor);
    DWT_Delay(0.1);
}
/* 中文说明：创建达妙电机实例，配置控制参数，注册 CAN 及在线检测并调用使能接口。 */
DMMotorInstance *DMMotorInit(Motor_Init_Config_s *config)
{
    if (idx >= DM_MOTOR_CNT)
        Error_Handler();
    DMMotorInstance *motor = (DMMotorInstance *)malloc(sizeof(DMMotorInstance));
    if (motor == NULL)
        Error_Handler();
    memset(motor, 0, sizeof(DMMotorInstance));
    
    motor->motor_settings = config->controller_setting_init_config;
    PIDInit(&motor->current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&motor->speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&motor->angle_PID, &config->controller_param_init_config.angle_PID);
    motor->other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    motor->other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;

    config->can_init_config.can_module_callback = DMMotorDecode;
    config->can_init_config.id = motor;
    motor->motor_can_instace = CANRegister(&config->can_init_config);

    Daemon_Init_Config_s conf = {
        .callback = DMMotorLostCallback,
        .owner_id = motor,
        .reload_count = 10,
    };
    motor->motor_daemon = DaemonRegister(&conf);

    DMMotorEnable(motor);
    motor->last_enable_tick = HAL_GetTick() - DM_ENABLE_RETRY_MS;
    dm_motor_instance[idx++] = motor;
    return motor;
}

/* 中文说明：写入实例控制参考值，由电机任务在下一轮编码处理。 */
void DMMotorSetRef(DMMotorInstance *motor, float ref)
{
    motor->pid_ref = ref;
}

/* 中文说明：更新电机实例的启用状态，后续控制流程按该状态选择输出。 */
void DMMotorEnable(DMMotorInstance *motor)
{
    motor->stop_flag = MOTOR_ENALBED;
}

/* 中文说明：更新电机实例的停止状态，由后续电机控制循环处理命令。 */
void DMMotorStop(DMMotorInstance *motor)//不使用使能模式是因为需要收到反馈
{
    motor->stop_flag = MOTOR_STOP;
}

/* 中文说明：设置电机外环类型，关联参考值与控制循环选用的目标量。 */
void DMMotorOuterLoop(DMMotorInstance *motor, Closeloop_Type_e type)
{
    motor->motor_settings.outer_loop_type = type;
}


/* 中文说明：周期读取电机实例目标与状态，进行限幅和定宽编码后发给驱动器。 */
static void DMMotorSendMIT(DMMotorInstance *motor, uint8_t control_active)
{
    float ref = motor->pid_ref;
    if (motor->motor_settings.motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
        ref = -ref;

    float position = 0.0f;
    float torque = 0.0f;
    float kp = 0.0f;
    float kd = 0.0f;
    if (control_active && motor->motor_settings.outer_loop_type == ANGLE_LOOP)
    {
        position = ref;
        kp = motor->angle_PID.Kp;
        kd = motor->angle_PID.Kd;
        LIMIT_MIN_MAX(position, DM_P_MIN, DM_P_MAX);
        LIMIT_MIN_MAX(kp, 0.0f, DM_MIT_KP_MAX);
        LIMIT_MIN_MAX(kd, 0.0f, DM_MIT_KD_MAX);
    }
    else if (control_active)
    {
        torque = ref;
        LIMIT_MIN_MAX(torque, -DM_J4310P_TORQUE_LIMIT, DM_J4310P_TORQUE_LIMIT);
        LIMIT_MIN_MAX(torque, DM_T_MIN, DM_T_MAX);
    }

    DMMotor_Send_s motor_send_mailbox = {
        .position_des = float_to_uint(position, DM_P_MIN, DM_P_MAX, 16),
        .velocity_des = float_to_uint(0, DM_V_MIN, DM_V_MAX, 12),
        .torque_des = float_to_uint(torque, DM_T_MIN, DM_T_MAX, 12),
        .Kp = float_to_uint(kp, 0.0f, DM_MIT_KP_MAX, 12),
        .Kd = float_to_uint(kd, 0.0f, DM_MIT_KD_MAX, 12),
    };
    uint8_t *tx_buff = motor->motor_can_instace->tx_buff;
    tx_buff[0] = (uint8_t)(motor_send_mailbox.position_des >> 8);
    tx_buff[1] = (uint8_t)motor_send_mailbox.position_des;
    tx_buff[2] = (uint8_t)(motor_send_mailbox.velocity_des >> 4);
    tx_buff[3] = (uint8_t)(((motor_send_mailbox.velocity_des & 0xF) << 4) | (motor_send_mailbox.Kp >> 8));
    tx_buff[4] = (uint8_t)motor_send_mailbox.Kp;
    tx_buff[5] = (uint8_t)(motor_send_mailbox.Kd >> 4);
    tx_buff[6] = (uint8_t)(((motor_send_mailbox.Kd & 0xF) << 4) | (motor_send_mailbox.torque_des >> 8));
    tx_buff[7] = (uint8_t)motor_send_mailbox.torque_des;
    CANTransmit(motor->motor_can_instace, 1);
}

/* 中文说明：由公共电机任务周期调用。驱动器确认使能后才下发有效控制指令。 */
void DMMotorControl(void)
{
    for (size_t i = 0; i < idx; i++)
    {
        DMMotorInstance *motor = dm_motor_instance[i];
        uint8_t received = motor->feedback_received;
        uint8_t state = motor->feedback_state;
        uint32_t feedback_tick = motor->last_feedback_tick;
        uint32_t now = HAL_GetTick();
        uint8_t online = received && now - feedback_tick < DM_FEEDBACK_TIMEOUT_MS;

        if (motor->stop_flag == MOTOR_STOP)
            DMMotorSendMIT(motor, 0U);
        else if (online && state == 1U)
            DMMotorSendMIT(motor, 1U);
        else if (online && state > 1U)
        {
            /* 达妙进入保护故障态（如发射瞬间 24V 跌压 0x09 / 过流 0x0A 等）时自动清错恢复；
             * 仅在未真实过温（MOS/转子 < 75°C）时清错，清错后状态归 0 并在下一拍重新使能。 */
            if (motor->measure.T_Mos < 75.0f && motor->measure.T_Rotor < 75.0f &&
                now - motor->last_enable_tick >= 200U)
            {
                motor->last_enable_tick = now;
                LOGWARNING("[dm_motor] fault state 0x%x, clearing error", state);
                DMMotorSetMode(DM_CMD_CLEAR_ERROR, motor);
            }
            else
            {
                DMMotorSendMIT(motor, 0U);
            }
        }
        else if ((!online || state == 0U) && now - motor->last_enable_tick >= DM_ENABLE_RETRY_MS)
        {
            motor->last_enable_tick = now;
            DMMotorSetMode(DM_CMD_MOTOR_MODE, motor);
        }
        else if (received)
            DMMotorSendMIT(motor, 0U);
    }
}
