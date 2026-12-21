#include "bsp_init.h"
#include "main.h"
#include "robot.h"
#include "gimbal/gimbal.h"
#include "gimbal/gimbal_b.h"
#include "gm6020_serialplot.h"
#include "robot_task.h"
#include "unicomm.h"
#include "ins_task.h"

void RobotInit(void)
{
    // 等电机和守护实例注册完成后再处理 CAN 反馈。
    HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_RX1_IRQn);

    BSPInit();
    /* BMI088 在 SPI1、加热 PWM 在 TIM10，CubeMX 已经初始化。
     * 自检失败不会卡死（最多重试 3 次），此时 q 退化成单位四元数。 */
    INS_Init();
    GimbalInit();
    GimbalBInit();
    UnicommInit(); // 必须先于 USB 回调挂载，避免首帧落到未初始化的 CRC 表上
    GM6020SerialplotInit();
    OSTaskInit(); // 创建基础任务

    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_EnableIRQ(CAN1_RX1_IRQn);
}

void RobotTask(void)
{
    UnicommTask(); // 先处理视觉下发的指令，本周期的 GimbalTask 就能用上
    GM6020SerialplotTask();
    GimbalTask();
    GimbalBTask();
}
