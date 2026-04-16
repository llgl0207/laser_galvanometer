#ifndef LASER_CONTROL_H
#define LASER_CONTROL_H

#define ATTACH_YAW_TO 0
#define ATTACH_PITCH_TO 1

#define INVERT_YAW 0
#define INVERT_PITCH 0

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
extern float v1;
extern float v2;

void laserInit(void);
void laserUpdate(void);

#endif