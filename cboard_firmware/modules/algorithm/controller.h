/**
 ******************************************************************************
 * @file	 controller.h
 * @author  Wang Hongxi
 * @version V1.1.3
 * @date    2021/7/3
 * @brief
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */
#ifndef _CONTROLLER_H
#define _CONTROLLER_H

#include "main.h"
#include "stdint.h"
#include <string.h>
#include "stdlib.h"
#include "bsp_dwt.h"
#include "arm_math.h"
#include <math.h>

#ifndef abs
/* 取绝对值宏；结果与输入类型相关，表达式只适合基础数值类型。 */
#define abs(x) ((x > 0) ? x : -x)
#endif

/*
 * PID优化环节使能标志位。
 * 可通过位与操作“Improve & 标志位”判断某个优化是否启用。
 * 多个优化环节可使用按位或组合，例如 PID_Integral_Limit | PID_OutputFilter。
 */
typedef enum
{
    PID_IMPROVE_NONE = 0b00000000,                /**< 不启用任何优化环节。 */
    PID_Integral_Limit = 0b00000001,              /**< 限制积分项累积范围并缓解积分饱和。 */
    PID_Derivative_On_Measurement = 0b00000010,   /**< 微分作用于测量值变化，不直接作用于目标值变化。 */
    PID_Trapezoid_Intergral = 0b00000100,         /**< 使用梯形积分代替矩形积分估计误差累积量。 */
    PID_Proportional_On_Measurement = 0b00001000, /**< 比例作用于测量值变化，保留位用于算法扩展。 */
    PID_OutputFilter = 0b00010000,                /**< 对PID最终输出进行一阶低通滤波。 */
    PID_ChangingIntegrationRate = 0b00100000,     /**< 根据误差幅度动态减小或关闭积分增量。 */
    PID_DerivativeFilter = 0b01000000,            /**< 对微分项进行一阶低通滤波以抑制高频噪声。 */
    PID_ErrorHandle = 0b10000000,                 /**< 启用异常与堵转检测状态维护。 */
} PID_Improvement_e;

/** PID运行异常类型。 */
typedef enum errorType_e
{
    PID_ERROR_NONE = 0x00U,             /**< 无异常。 */
    PID_MOTOR_BLOCKED_ERROR = 0x01U     /**< 堵转或目标与反馈持续偏离且疑似堵转。 */
} ErrorType_e;

/** PID异常检测状态记录。 */
typedef struct
{
    uint64_t ERRORCount;  /**< 异常连续计数，用于判定是否进入故障状态。 */
    ErrorType_e ERRORType; /**< 当前异常类型。 */
} PID_ErrorHandler_t;

/** PID运行实例及其内部状态。 */
typedef struct
{
    /* 初始化参数配置区。 */
    float Kp;                /**< 比例系数。 */
    float Ki;                /**< 积分系数。 */
    float Kd;                /**< 微分系数。 */
    float MaxOut;            /**< PID输出绝对值上限。 */
    float DeadBand;          /**< 误差死区；绝对误差不超过此值时输出清零。 */

    /* 优化环节配置区。 */
    PID_Improvement_e Improve; /**< 需要启用的PID优化环节组合。 */
    float IntegralLimit;       /**< 积分项绝对值上限。 */
    float CoefA;               /**< 变速积分区间系数。 */
    float CoefB;               /**< 变速积分起始误差系数；误差区间为 B 到 A+B。 */
    float Output_LPF_RC;       /**< 输出低通滤波时间常数 RC，RC越大滤波越平滑。 */
    float Derivative_LPF_RC;   /**< 微分低通滤波时间常数 RC。 */

    /* 本周期及历史计算数据区。 */
    float Measure;          /**< 本次反馈测量值。 */
    float Last_Measure;     /**< 上次反馈测量值。 */
    float Err;              /**< 本次误差，等于 Ref - Measure。 */
    float Last_Err;         /**< 上次误差。 */
    float Last_ITerm;       /**< 上次积分增量项。 */

    float Pout;             /**< 本次比例项输出。 */
    float Iout;             /**< 累积积分项输出。 */
    float Dout;             /**< 本次微分项输出。 */
    float ITerm;            /**< 本次积分增量项。 */

    float Output;           /**< 本次PID最终输出。 */
    float Last_Output;      /**< 上次PID最终输出。 */
    float Last_Dout;        /**< 上次微分项输出。 */

    float Ref;              /**< 本次目标设定值。 */

    uint32_t DWT_CNT;       /**< DWT计时计数快照，用于计算采样间隔。 */
    float dt;               /**< 本次两次PID计算之间的时间间隔，单位由DWT配置决定。 */

    PID_ErrorHandler_t ERRORHandler; /**< 堵转及异常检测状态。 */
} PIDInstance;

/** PID初始化配置结构体。 */
typedef struct
{
    /* 基础控制参数。 */
    float Kp;                /**< 比例系数。 */
    float Ki;                /**< 积分系数。 */
    float Kd;                /**< 微分系数。 */
    float MaxOut;            /**< 输出绝对值限幅。 */
    float DeadBand;          /**< 误差死区；绝对误差小于等于此值时清零输出。 */

    /* 优化环节参数。 */
    PID_Improvement_e Improve; /**< 需要启用的PID优化环节组合。 */
    float IntegralLimit;       /**< 输出积分项的绝对值上限。 */
    float CoefA;               /**< 变速积分系数A，控制积分衰减区间宽度。 */
    float CoefB;               /**< 变速积分系数B，控制从何处开始衰减积分。 */
    float Output_LPF_RC;       /**< 输出低通滤波时间常数 RC。 */
    float Derivative_LPF_RC;   /**< 微分低通滤波时间常数 RC。 */
} PID_Init_Config_s;

/**
 * @brief 初始化PID实例
 * @todo 待修改为统一的PIDRegister风格
 * @param pid    PID实例指针
 * @param config PID初始化配置
 */
void PIDInit(PIDInstance *pid, PID_Init_Config_s *config);

/**
 * @brief 计算PID输出
 *
 * @param pid     PID实例指针
 * @param measure 反馈值
 * @param ref     设定值
 * @return float  PID计算输出
 */
float PIDCalculate(PIDInstance *pid, float measure, float ref);

#endif