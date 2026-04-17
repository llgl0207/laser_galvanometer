#include "laserControl.h"
DAC8563_HandleTypeDef hdac; 
float vPitch = 0.0f;
float vYaw = 0.0f;
float Pitch_cmd = 0,Yaw_cmd = 0;
float v0k=1,v0b=0;
float v1k=1,v1b=0;
uint8_t fireAdvise = 0;

void laserInit(void)
{
    if (DAC8563_Init(&hdac,
                     &hspi2,
                     CS_GPIO_Port,
                     CS_Pin,
                     LDAC_GPIO_Port,
                     LDAC_Pin,
                     CLR_GPIO_Port,
                     CLR_Pin) != HAL_OK) {
        HAL_GPIO_WritePin(LED_R_GPIO_Port, LED_R_Pin, GPIO_PIN_SET);
    } else {
        (void)DAC8563_SetVoltageBoth(&hdac, 0.0f, 0.0f);
    }
}
void laserUpdate(void)
{
    if(rc_ctrl.rc.s[0]==1){
        vPitch+=0.1f;
    }else if(rc_ctrl.rc.s[0]==2){
        vPitch-=0.1f;
    }else if(rc_ctrl.rc.s[0]==3){
        laserSetAngle(Pitch_cmd, Yaw_cmd);
    }
    DACoutput();
}

void DACoutput(void)
{
#if ATTACH_PITCH_TO == 0
    #if INVERT_PITCH == 0 && INVERT_YAW == 0
        (void)DAC8563_SetVoltageBothDMA(&hdac, vPitch, vYaw);
    #elif INVERT_PITCH == 1 && INVERT_YAW == 0
    (void)DAC8563_SetVoltageBothDMA(&hdac, -vPitch, vYaw);
    #elif INVERT_PITCH == 0 && INVERT_YAW == 1
    (void)DAC8563_SetVoltageBothDMA(&hdac, vPitch, -vYaw);
    #elif INVERT_PITCH == 1 && INVERT_YAW == 1
    (void)DAC8563_SetVoltageBothDMA(&hdac, -vPitch, -vYaw);
    #endif
#elif ATTACH_PITCH_TO == 1
    #if INVERT_PITCH == 0 && INVERT_YAW == 0
        (void)DAC8563_SetVoltageBothDMA(&hdac, vYaw, vPitch);
    #elif INVERT_PITCH == 1 && INVERT_YAW == 0
    (void)DAC8563_SetVoltageBothDMA(&hdac, vYaw, -vPitch);
    #elif INVERT_PITCH == 0 && INVERT_YAW == 1
    (void)DAC8563_SetVoltageBothDMA(&hdac, -vYaw, vPitch);
    #elif INVERT_PITCH == 1 && INVERT_YAW == 1
    (void)DAC8563_SetVoltageBothDMA(&hdac, -vYaw, -vPitch);
    #endif
#endif
}

void laserSetAngle(float pitch, float yaw){
    vPitch=v0k*pitch+v0b;
    vYaw=v1k*yaw+v1b;
}