#include "laserControl.h"
DAC8563_HandleTypeDef hdac; 
float vPitch = 0.0f;
float vYaw = 0.0f;
float Pitch_cmd = 0,Yaw_cmd = 0;
float v0k=1,v0b=0;
float v1k=1,v1b=0;
struct calibPoint{
    float pitch,yaw;
    float vPitch,vYaw;
}pointA,pointB;
uint8_t fireAdvise = 0;

void calibKB(void)
{//根据AB两点记录的参数做线性插值
    v0k = (pointB.vPitch - pointA.vPitch) / (pointB.pitch - pointA.pitch);
    v0b = pointA.vPitch - v0k * pointA.pitch;
    v1k = (pointB.vYaw - pointA.vYaw) / (pointB.yaw - pointA.yaw);
    v1b = pointA.vYaw - v1k * pointA.yaw;
}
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
    static uint8_t lastMode = 0;
    if(rc_ctrl.rc.s[1]==1&&(rc_ctrl.rc.s[0]==1||rc_ctrl.rc.s[0]==2)){
        if(lastMode == 3){
            vYaw = 0.0f;
            vPitch = 0.0f;
        }
        vPitch += rc_ctrl.rc.ch[3] * 0.0001f;
        vYaw += rc_ctrl.rc.ch[2] * 0.0001f;
        vPitch += rc_ctrl.rc.ch[1] * 0.00001f;
        vYaw += rc_ctrl.rc.ch[0] * 0.00001f;
        if(vPitch > 10.0f)vPitch = 10.0f;
        if(vYaw > 10.0f)vYaw = 10.0f;
        if(vPitch < -10.0f)vPitch = -10.0f;
        if(vYaw < -10.0f)vYaw = -10.0f;

    }else if(rc_ctrl.rc.s[0]==3||rc_ctrl.rc.s[1]!=1){
        if(lastMode == 1){
            pointA.pitch = Pitch_cmd;
            pointA.yaw = Yaw_cmd;
            pointA.vPitch = vPitch;
            pointA.vYaw = vYaw;
        }else if(lastMode == 2){
            pointB.pitch = Pitch_cmd;
            pointB.yaw = Yaw_cmd;
            pointB.vPitch = vPitch;
            pointB.vYaw = vYaw;
            calibKB();
        }
        laserSetAngle(Pitch_cmd, Yaw_cmd);
    }
    lastMode = rc_ctrl.rc.s[0];
    if(rc_ctrl.rc.s[1]!=1)lastMode = 3;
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