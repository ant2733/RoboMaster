#ifndef GIMBAL_H
#define GIMBAL_H

#include <stdint.h>

#define GIMBAL_YAW_PLOT_CHANNELS 12U

void GimbalInit(void);
void GimbalTask(void);
void GimbalSetYawPlotParam(const char *name, float value);
void GimbalGetYawPlotData(float data[GIMBAL_YAW_PLOT_CHANNELS]);

/* ---------------- 视觉接管接口 ---------------- */
/* 视觉给的是世界系绝对角（rad）。接管后 GimbalTask 用这一组目标替代手动目标。
 * 调用方：modules/unicomm/unicomm.c */
void GimbalSetVisionTarget(float yaw_rad, float yaw_vel_rad, float pitch_rad, float pitch_vel_rad);
void GimbalSetVisionActive(uint8_t active);
uint8_t GimbalGetVisionActive(void);

/* 回读云台状态，单位 rad / rad/s，符号已按视觉约定处理。
 * 指针传 NULL 表示不需要该量。 */
void GimbalGetFeedback(float *yaw_rad, float *yaw_vel_rad, float *pitch_rad, float *pitch_vel_rad);

/* 串口标定指令分发：返回 1 表示已消费。
 * yfree / yzero / ypos / yneg / ysave / yhome / yclear */
uint8_t GimbalHandleAsciiParam(const char *name, float value);

/* yaw 是否已回中完成（标定模式下恒为 0）。
 * 只有返回 1 才允许视觉接管、才上发 43 字节帧。 */
uint8_t GimbalYawReady(void);

/* 标定自由模式：电机不输出，可手转 */
uint8_t GimbalIsFree(void);

#endif // !GIMBAL_H
