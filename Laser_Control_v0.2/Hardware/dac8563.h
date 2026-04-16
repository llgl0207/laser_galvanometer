#ifndef __DAC8563_H
#define __DAC8563_H

#include "stm32f4xx_hal.h"

/* 命令定义 */
#define DAC_CMD_WRITE_INPUT_REG        0x00
#define DAC_CMD_UPDATE_DAC_REG         0x01
#define DAC_CMD_WRITE_INPUT_UPDATE_ALL 0x02
#define DAC_CMD_WRITE_INPUT_UPDATE     0x03
#define DAC_CMD_POWER_DOWN             0x04
#define DAC_CMD_SOFT_RESET             0x05
#define DAC_CMD_LDAC_REGISTER          0x06
#define DAC_CMD_INTERNAL_REF           0x07

/* 通道地址 */
#define DAC_ADDR_CHANNEL_A             0x00
#define DAC_ADDR_CHANNEL_B             0x01
#define DAC_ADDR_BOTH_CHANNELS         0x07

/* 内部参考 */
#define DAC_INT_REF_DISABLE            0x00
#define DAC_INT_REF_ENABLE             0x01

/* 增益 */
#define DAC_GAIN_1                     0x01
#define DAC_GAIN_2                     0x00

/* 电源模式 */
#define DAC_POWER_NORMAL               0x00
#define DAC_POWER_DOWN_1K              0x01
#define DAC_POWER_DOWN_100K            0x02
#define DAC_POWER_DOWN_HIZ             0x03

/* 数据结构 */
typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    uint8_t initialized;
	volatile uint8_t spi_busy;  // 新增：SPI忙标志
} DAC8563_HandleTypeDef;

/* 电压范围 */
#define DAC_OUTPUT_MIN_VOLTAGE         -10.0f
#define DAC_OUTPUT_MAX_VOLTAGE         10.0f

/* 函数声明 */
HAL_StatusTypeDef DAC8563_Init(DAC8563_HandleTypeDef *hdac, 
                               SPI_HandleTypeDef *hspi, 
                               GPIO_TypeDef *cs_port, 
                               uint16_t cs_pin);

HAL_StatusTypeDef DAC8563_SetVoltage(DAC8563_HandleTypeDef *hdac, 
                                     uint8_t channel, 
                                     float voltage);

HAL_StatusTypeDef DAC8563_SetVoltageBoth(DAC8563_HandleTypeDef *hdac, 
                                         float voltage_a, 
                                         float voltage_b);

HAL_StatusTypeDef DAC8563_SetVoltageBothDMA(DAC8563_HandleTypeDef *hdac, 
                                           float voltage_a, 
                                           float voltage_b);
void DAC8563_Recovery_Procedure(DAC8563_HandleTypeDef *hdac);

/* 辅助函数 */
static inline void DAC8563_CS_Low(DAC8563_HandleTypeDef *hdac) {
    HAL_GPIO_WritePin(hdac->cs_port, hdac->cs_pin, GPIO_PIN_RESET);
}

static inline void DAC8563_CS_High(DAC8563_HandleTypeDef *hdac) {
    HAL_GPIO_WritePin(hdac->cs_port, hdac->cs_pin, GPIO_PIN_SET);
}

#endif /* __DAC8563_H */
