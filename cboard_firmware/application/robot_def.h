#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

/* 云台 yaw 轴 GM6020 接线配置 */
#define GIMBAL_YAW_CAN_HANDLE (&hcan1)
#define GIMBAL_YAW_CAN_ID 5U

/* 云台 pitch 轴 DM-J4310P MIT 模式接线配置。Master ID 对应电机反馈帧 ID。 */
#define GIMBAL_PITCH_CAN_HANDLE (&hcan1)
#define GIMBAL_PITCH_CAN_ID 0x04U
#define GIMBAL_PITCH_MASTER_ID 0x00U

/* Gimbal B 三台 M3508 的 C620 接线配置 */
#define GIMBAL_B_GEARED_CAN_HANDLE (&hcan1)
#define GIMBAL_B_GEARED_MOTOR_ID 1U
#define GIMBAL_B_DIRECT_CAN_HANDLE (&hcan1)
#define GIMBAL_B_LEFT_MOTOR_ID 2U
#define GIMBAL_B_RIGHT_MOTOR_ID 3U
#define GIMBAL_B_GEARED_REDUCTION_RATIO 19.0f // 电机轴转速 / 输出轴转速

/* 机器人重要参数。以下为 basic_framework-master 的参考值。 */
// 云台参数
#define YAW_CHASSIS_ALIGN_ECD 2711  // 云台和底盘正方向对齐时的编码器值
#define YAW_ECD_GREATER_THAN_4096 0
#define PITCH_HORIZON_ECD 3412      // 云台水平时的编码器值
#define PITCH_MAX_ANGLE 0           // 俯仰角上限
#define PITCH_MIN_ANGLE 0           // 俯仰角下限

// 发射机构参数
#define ONE_BULLET_DELTA_ANGLE 36   // 拨盘单步角度
#define REDUCTION_RATIO_LOADER 36.0f
#define NUM_PER_CIRCLE 10

// 底盘参数，尺寸单位为 mm
#define WHEEL_BASE 350
#define TRACK_WIDTH 300
#define CENTER_GIMBAL_OFFSET_X 0
#define CENTER_GIMBAL_OFFSET_Y 0
#define RADIUS_WHEEL 60
#define REDUCTION_RATIO_WHEEL 19.0f

// 陀螺仪与云台各轴的方向关系，1 为同向，-1 为反向
#define GYRO2GIMBAL_DIR_YAW 1
#define GYRO2GIMBAL_DIR_PITCH 1
#define GYRO2GIMBAL_DIR_ROLL 1

#endif // !ROBOT_DEF_H
