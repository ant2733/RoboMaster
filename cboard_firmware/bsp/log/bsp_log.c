#include "bsp_log.h"

#include "SEGGER_RTT.h"
#include "SEGGER_RTT_Conf.h"
#include <stdio.h>


/* 中文说明：初始化 SEGGER RTT 控制块与缓冲区。日志由调试器读取，与 USB CDC 端口是独立路径。 */
void BSPLogInit()
{
    SEGGER_RTT_Init();
}

/* 中文说明：将可变参数转交给 SEGGER RTT 格式化输出，供调用者拼接调试文本。 */
int PrintLog(const char *fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    int n = SEGGER_RTT_vprintf(BUFFER_INDEX, fmt, &args); // 一次可以开启多个buffer(多个终端),我们只用一个
    va_end(args);
    return n;
}

/* 中文说明：把浮点拆成适合整数格式化的文本，供不支持浮点格式符的 RTT 日志使用。调用者提供输出缓冲区。 */
void Float2Str(char *str, float va)
{
    int flag = va < 0;
    int head = (int)va;
    int point = (int)((va - head) * 1000);
    head = abs(head);
    point = abs(point);
    if (flag)
        sprintf(str, "-%d.%d", head, point);
    else
        sprintf(str, "%d.%d", head, point);
}

