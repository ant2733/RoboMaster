#include "gm6020_serialplot.h"
#include "gimbal/gimbal.h"
#include "gimbal/gimbal_b.h"
#include "bsp_usb.h"
#include "unicomm.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define SERIALPLOT_COMMAND_SIZE 32U
#define SERIALPLOT_PERIOD pdMS_TO_TICKS(10U)
#define GM6020_FRAME_START 0xABU
#define GIMBAL_B_FRAME_START 0xACU

_Static_assert(GIMBAL_YAW_PLOT_CHANNELS >= GIMBAL_B_PLOT_CHANNELS, "SerialPlot frame buffer too small");

extern USBD_HandleTypeDef hUsbDeviceFS;

static QueueHandle_t command_queue;
static uint8_t *usb_rx_buffer;
static uint8_t plot_frame[1U + GIMBAL_YAW_PLOT_CHANNELS * sizeof(float)];

static void GM6020SerialplotRxCallback(uint16_t length)
{
    static char command[SERIALPLOT_COMMAND_SIZE];
    static uint8_t used;

    for (uint16_t i = 0; i < length; ++i)
    {
        uint8_t byte = usb_rx_buffer[i];

        /* 二进制视觉帧优先。命中 'S','P' 后整个帧都会被吞掉，
         * 剩下的字节才交给下面的 ASCII 调参解析。 */
        if (UnicommFeedByte(byte))
            continue;

        if (byte == '#')
        {
            if (used > 0U && used < sizeof(command))
            {
                command[used] = '\0';
                xQueueSendFromISR(command_queue, command, NULL);
            }
            used = 0;
        }
        else if (used == 0U && (byte == '\r' || byte == '\n'))
        {
            continue;
        }
        else if (used < sizeof(command) - 1U && byte >= ' ' && byte <= '~')
        {
            command[used++] = (char)byte;
        }
        else
        {
            used = sizeof(command); // 丢弃异常指令，等待下一个结束符
        }
    }
}

void GM6020SerialplotInit(void)
{
    command_queue = xQueueCreate(8U, SERIALPLOT_COMMAND_SIZE);
    if (command_queue == NULL)
        Error_Handler();

    USB_Init_Config_s usb_config = {.rx_cbk = GM6020SerialplotRxCallback};
    usb_rx_buffer = USBInit(usb_config);
}

/* 摩擦轮调试指令允许省略 gb_ 前缀，方便手动输入。 */
static uint8_t IsGimbalBFrictionCommand(const char *name)
{
    return strcmp(name, "en") == 0 || strcmp(name, "rpm") == 0 || strcmp(name, "rpml") == 0 ||
           strcmp(name, "rpmr") == 0 || strcmp(name, "kp") == 0 || strcmp(name, "ki") == 0 ||
           strcmp(name, "rst") == 0;
}

void GM6020SerialplotTask(void)
{
    static TickType_t last_plot_tick;
    static uint8_t plot_gimbal_b = 1U;
    TickType_t now = xTaskGetTickCount();

    /* 视觉接管时 USB 口上只允许跑 43 字节的 'S','P' 帧。
     * 示波帧和它共用同一个 CDC IN 端点，插在中间会让视觉侧 CRC 频繁失败。 */
    if (now - last_plot_tick >= SERIALPLOT_PERIOD && !UnicommVisionAlive())
    {
        float data[GIMBAL_YAW_PLOT_CHANNELS];
        uint16_t data_size = sizeof(data);
        uint8_t frame_start = GM6020_FRAME_START;
        last_plot_tick = now;
        if (plot_gimbal_b)
        {
            GimbalBGetPlotData(data);
            data_size = GIMBAL_B_PLOT_CHANNELS * sizeof(float);
            frame_start = GIMBAL_B_FRAME_START;
        }
        else
            GimbalGetYawPlotData(data);

        // USB 中断可以修改 CDC 状态。端点空闲后才能复用上一帧的缓冲区。
        taskENTER_CRITICAL();
        USBD_CDC_HandleTypeDef *cdc = hUsbDeviceFS.pClassData;
        if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && cdc && cdc->TxState == 0U)
        {
            plot_frame[0] = frame_start;
            memcpy(&plot_frame[1], data, data_size);
            CDC_Transmit_FS(plot_frame, 1U + data_size);
        }
        taskEXIT_CRITICAL();
    }

    char command[SERIALPLOT_COMMAND_SIZE];
    if (xQueueReceive(command_queue, command, 0) == pdPASS)
    {
        char *separator = strchr(command, '=');
        if (separator == NULL || separator == command)
            return;

        *separator = '\0';
        char *number = separator + 1;
        char *end;
        float value = strtof(number, &end);
        if (end == number || *end != '\0' || !isfinite(value))
            return;

        if (strcmp(command, "plot") == 0 && (value == 0.0f || value == 1.0f))
            plot_gimbal_b = (uint8_t)value;
        else if (strncmp(command, "gb_", 3U) == 0)
        {
            plot_gimbal_b = 1U;
            GimbalBSetPlotParam(command + 3, value);
        }
        else if (IsGimbalBFrictionCommand(command))
        {
            plot_gimbal_b = 1U;
            GimbalBSetPlotParam(command, value);
        }
        else if (UnicommHandleAsciiParam(command, value))
        {
            /* vm= / bs= 由视觉通信模块消费，不影响当前绘图通道 */
        }
        else
        {
            plot_gimbal_b = 0U;
            GimbalSetYawPlotParam(command, value);
        }
    }
}
