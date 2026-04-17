#include "laserControl.h"
DAC8563_HandleTypeDef hdac; 
float v1 = 0.0f;
float v2 = 0.0f;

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
    (void)DAC8563_SetVoltageBothDMA(&hdac, 3, -1.0);
  /* v1-=rc_ctrl.rc.ch[2]/6600.0f;
  v2+=rc_ctrl.rc.ch[3]/6600.0f;
  if(v1>6.9f)v1=6.9f;
  if(v1<-5.1f)v1=-5.1f;
  if(v2>3.8f)v2=3.8f;
  if(v2<-8.3f)v2=-8.3f; */
}