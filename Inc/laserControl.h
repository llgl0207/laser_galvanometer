#ifndef LASER_CONTROL_H
#define LASER_CONTROL_H

#define ATTACH_PITCH_TO 0

#define INVERT_PITCH 0
#define INVERT_YAW 1


#include "main.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"
#include "dac8563.h"
#include "remote_control.h"

extern DAC8563_HandleTypeDef hdac;   
extern RC_ctrl_t rc_ctrl;
extern float vPitch;
extern float vYaw;
extern float Pitch_cmd;
extern float Yaw_cmd;
extern uint8_t fireAdvise;

void laserInit(void);
void laserUpdate(void);
void DACoutput(void);
void laserSetAngle(float pitch, float yaw);
#endif