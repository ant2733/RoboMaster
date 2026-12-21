#include "tfminiplus.h"
#include "stdlib.h"
#include "bsp_dwt.h"

static TFMiniInstance *tfmini;

/* 中文说明：登记测距模块的 I²C 接口并建立设备实例，供后续阻塞采样使用。 */
TFMiniInstance *TFMiniRegister(I2C_HandleTypeDef *hi2c)
{
	tfmini = (TFMiniInstance *)malloc(sizeof(TFMiniInstance));
	IIC_Init_Config_s conf = {
		.handle = hi2c,
		.dev_address = 0x10,
		.id = tfmini,
		.work_mode = IIC_BLOCK_MODE,
	};
	tfmini->iic = IICRegister(&conf);
	DWT_Delay(0.5);
	return tfmini;
}

/* 中文说明：发起 I²C 读取并按传感器协议拼接距离值，返回给测距调用方。 */
float GetDistance(TFMiniInstance *tfmini)
{
	uint8_t cmd_buf[5] = {0x5A, 0x05, 0x00, 0x06, 0x65}; 
	IICTransmit(tfmini->iic, cmd_buf, 5, IIC_SEQ_RELEASE);
	IICReceive(tfmini->iic, tfmini->buf, 11, IIC_SEQ_RELEASE);
	tfmini->Mode = tfmini->buf[6];
	tfmini->Dist = (uint16_t)tfmini->buf[2] + (((uint16_t)tfmini->buf[3]) << 8);
	tfmini->Strength = tfmini->buf[4] | (tfmini->buf[5] << 8);
	return tfmini->Dist;
}
