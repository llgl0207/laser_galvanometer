#ifndef __DAC8563_H
#define __DAC8563_H

#include "stm32f4xx_hal.h"

/* TI DAC8563 command field C2:C1:C0 (DB21:DB19) */
#define DAC8563_CMD_WRITE_INPUT_N              0x0u
#define DAC8563_CMD_SOFT_LDAC_UPDATE_N         0x1u
#define DAC8563_CMD_WRITE_INPUT_N_UPDATE_ALL   0x2u
#define DAC8563_CMD_WRITE_INPUT_N_UPDATE_N     0x3u
#define DAC8563_CMD_POWER_CONTROL              0x4u
#define DAC8563_CMD_SOFT_RESET                 0x5u
#define DAC8563_CMD_SET_LDAC_MASK              0x6u
#define DAC8563_CMD_INTERNAL_REF_CTRL          0x7u

/* Address field A2:A1:A0 (DB18:DB16) */
#define DAC8563_ADDR_DAC_A                     0x0u
#define DAC8563_ADDR_DAC_B                     0x1u
#define DAC8563_ADDR_GAIN                      0x2u
#define DAC8563_ADDR_DAC_ALL                   0x7u

/* Internal reference control bit (DB0, command 111) */
#define DAC8563_INT_REF_DISABLE                0x0000u
#define DAC8563_INT_REF_ENABLE                 0x0001u

/* Gain register data (command 000, address 010, DB1:DB0 = gain(B),gain(A)) */
#define DAC8563_GAIN_B2_A2                     0x0000u
#define DAC8563_GAIN_B2_A1                     0x0001u
#define DAC8563_GAIN_B1_A2                     0x0002u
#define DAC8563_GAIN_B1_A1                     0x0003u

/* Power-down mode bits DB5:DB4 under command 100 */
#define DAC8563_POWER_MODE_NORMAL               0x0u
#define DAC8563_POWER_MODE_1K_TO_GND            0x1u
#define DAC8563_POWER_MODE_100K_TO_GND          0x2u
#define DAC8563_POWER_MODE_HIGH_Z               0x3u

/* 数据结构 */
typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    GPIO_TypeDef *ldac_port;
    uint16_t ldac_pin;
    GPIO_TypeDef *clr_port;
    uint16_t clr_pin;
    uint8_t initialized;
    volatile uint8_t spi_busy;
} DAC8563_HandleTypeDef;

/* 电压范围 */
#define DAC_OUTPUT_MIN_VOLTAGE         -10.0f
#define DAC_OUTPUT_MAX_VOLTAGE         10.0f

/* 函数声明 */
HAL_StatusTypeDef DAC8563_Init(DAC8563_HandleTypeDef *hdac, 
                               SPI_HandleTypeDef *hspi, 
                               GPIO_TypeDef *cs_port, 
                               uint16_t cs_pin,
                               GPIO_TypeDef *ldac_port,
                               uint16_t ldac_pin,
                               GPIO_TypeDef *clr_port,
                               uint16_t clr_pin);

HAL_StatusTypeDef DAC8563_SetVoltage(DAC8563_HandleTypeDef *hdac, 
                                     uint8_t channel, 
                                     float voltage);

HAL_StatusTypeDef DAC8563_SetVoltageBoth(DAC8563_HandleTypeDef *hdac, 
                                         float voltage_a, 
                                         float voltage_b);

HAL_StatusTypeDef DAC8563_SetCode(DAC8563_HandleTypeDef *hdac,
                                  uint8_t channel,
                                  uint16_t code);

HAL_StatusTypeDef DAC8563_SetCodeBoth(DAC8563_HandleTypeDef *hdac,
                                      uint16_t code_a,
                                      uint16_t code_b);

HAL_StatusTypeDef DAC8563_SetVoltageBothDMA(DAC8563_HandleTypeDef *hdac, 
                                           float voltage_a, 
                                           float voltage_b);

HAL_StatusTypeDef DAC8563_EnableInternalReference(DAC8563_HandleTypeDef *hdac, uint8_t enable);
HAL_StatusTypeDef DAC8563_SetGain(DAC8563_HandleTypeDef *hdac, uint16_t gain_cfg);
void DAC8563_Recovery_Procedure(DAC8563_HandleTypeDef *hdac);

/* 辅助函数 */
static inline void DAC8563_CS_Low(DAC8563_HandleTypeDef *hdac) {
    HAL_GPIO_WritePin(hdac->cs_port, hdac->cs_pin, GPIO_PIN_RESET);
}

static inline void DAC8563_CS_High(DAC8563_HandleTypeDef *hdac) {
    HAL_GPIO_WritePin(hdac->cs_port, hdac->cs_pin, GPIO_PIN_SET);
}

static inline void DAC8563_LDAC_High(DAC8563_HandleTypeDef *hdac) {
    HAL_GPIO_WritePin(hdac->ldac_port, hdac->ldac_pin, GPIO_PIN_SET);
}

static inline void DAC8563_LDAC_Low(DAC8563_HandleTypeDef *hdac) {
    HAL_GPIO_WritePin(hdac->ldac_port, hdac->ldac_pin, GPIO_PIN_RESET);
}

static inline void DAC8563_CLR_High(DAC8563_HandleTypeDef *hdac) {
    HAL_GPIO_WritePin(hdac->clr_port, hdac->clr_pin, GPIO_PIN_SET);
}

static inline void DAC8563_CLR_Low(DAC8563_HandleTypeDef *hdac) {
    HAL_GPIO_WritePin(hdac->clr_port, hdac->clr_pin, GPIO_PIN_RESET);
}

#endif /* __DAC8563_H */
