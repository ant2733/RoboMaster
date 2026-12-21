/* 注意该文件应只用于任务初始化，只能被 robot.c 包含 */
#pragma once

#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

#include "robot.h"
#include "motor_task.h"
#include "ins_task.h"

osThreadId robotTaskHandle;
osThreadId motorTaskHandle;
osThreadId insTaskHandle;
static osMutexId motorMutexHandle;

void StartMOTORTASK(void const *argument);
void StartROBOTTASK(void const *argument);
void StartINSTASK(void const *argument);

/**
 * @brief 初始化机器人任务，所有持续运行的应用任务都在这里创建
 */
void OSTaskInit(void)
{
    // 在线调参会更新电机 PID 的多个字段，与闭环计算互斥。
    osMutexDef(motorMutex);
    motorMutexHandle = osMutexCreate(osMutex(motorMutex));
    if (motorMutexHandle == NULL)
        Error_Handler();

    osThreadDef(motortask, StartMOTORTASK, osPriorityNormal, 0, 256);
    motorTaskHandle = osThreadCreate(osThread(motortask), NULL);

    osThreadDef(robottask, StartROBOTTASK, osPriorityNormal, 0, 1024);
    robotTaskHandle = osThreadCreate(osThread(robottask), NULL);

    /* 姿态解算独立成 1kHz 任务：优先级高于电机任务，不参与电机互斥量，
     * 避免 SPI 阻塞把 1kHz 闭环和 200Hz 应用任务一起拖住。 */
    osThreadDef(instask, StartINSTASK, osPriorityAboveNormal, 0, 512);
    insTaskHandle = osThreadCreate(osThread(instask), NULL);

    if (motorTaskHandle == NULL || robotTaskHandle == NULL || insTaskHandle == NULL)
        Error_Handler();
}

__attribute__((noreturn)) void StartMOTORTASK(void const *argument)
{
    (void)argument;
    for (;;)
    {
        osMutexWait(motorMutexHandle, osWaitForever);
        MotorControlTask();
        osMutexRelease(motorMutexHandle);
        osDelay(1);
    }
}

__attribute__((noreturn)) void StartROBOTTASK(void const *argument)
{
    (void)argument;
    for (;;)
    {
        osMutexWait(motorMutexHandle, osWaitForever);
        RobotTask();
        osMutexRelease(motorMutexHandle);
        osDelay(5);
    }
}

__attribute__((noreturn)) void StartINSTASK(void const *argument)
{
    (void)argument;
    for (;;)
    {
        INS_Task(); // 内部用 DWT 测 dt，调度抖动不会让解算失真
        osDelay(1);
    }
}
