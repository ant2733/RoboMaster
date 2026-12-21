#ifndef GIMBAL_B_H
#define GIMBAL_B_H

#define GIMBAL_B_PLOT_CHANNELS 11U

void GimbalBInit(void);
void GimbalBTask(void);
void GimbalBSetPlotParam(const char *name, float value);
void GimbalBGetPlotData(float data[GIMBAL_B_PLOT_CHANNELS]);

#endif // !GIMBAL_B_H
