#include "dac8563.h"
#include <math.h>

/* 私有函数声明 */
static uint32_t DAC8563_BuildCommand(uint8_t command, uint8_t address, uint16_t data);
static uint16_t DAC8563_VoltageToCode(float voltage);
static HAL_StatusTypeDef DAC8563_Transmit(DAC8563_HandleTypeDef *hdac, const uint8_t *data, uint16_t size);
static DAC8563_HandleTypeDef *s_dma_owner = NULL;
static uint8_t s_dma_stage = 0;
static uint8_t s_dma_frames[2][3];

/* 初始化DAC8563 */
HAL_StatusTypeDef DAC8563_Init(DAC8563_HandleTypeDef *hdac, 
                               SPI_HandleTypeDef *hspi, 
                               GPIO_TypeDef *cs_port, 
                               uint16_t cs_pin,
                               GPIO_TypeDef *ldac_port,
                               uint16_t ldac_pin,
                               GPIO_TypeDef *clr_port,
                               uint16_t clr_pin) {

    if (!hdac || !hspi || !cs_port || !ldac_port || !clr_port) return HAL_ERROR;

    hdac->hspi = hspi;
    hdac->cs_port = cs_port;
    hdac->cs_pin = cs_pin;
    hdac->ldac_port = ldac_port;
    hdac->ldac_pin = ldac_pin;
    hdac->clr_port = clr_port;
    hdac->clr_pin = clr_pin;
    hdac->initialized = 0;
    hdac->spi_busy = 0;

    /* 空闲电平：SYNC=高，CLR=高（释放清零），LDAC=高 */
    DAC8563_CS_High(hdac);
    DAC8563_LDAC_High(hdac);
    DAC8563_CLR_High(hdac);

    /* 硬件CLR脉冲，确保输出进入已知状态 */
    DAC8563_CLR_Low(hdac);
    HAL_Delay(1);
    DAC8563_CLR_High(hdac);
    HAL_Delay(1);

    /* 软件复位：C2:C1:C0=101，DB0=1（复位所有寄存器） */
    uint32_t reset_cmd = DAC8563_BuildCommand(DAC8563_CMD_SOFT_RESET, 0x0u, 0x0001u);
    uint8_t reset_data[3] = {
        (uint8_t)((reset_cmd >> 16) & 0xFFu),
        (uint8_t)((reset_cmd >> 8) & 0xFFu),
        (uint8_t)(reset_cmd & 0xFFu)
    };

    HAL_StatusTypeDef status = DAC8563_Transmit(hdac, reset_data, 3);
    if (status != HAL_OK) return status;

    HAL_Delay(1);

    /* 使能内部基准：C2:C1:C0=111，DB0=1 */
    status = DAC8563_EnableInternalReference(hdac, 1);
    if (status != HAL_OK) return status;

    HAL_Delay(2);

    /* LDAC掩码=11：忽略外部LDAC脚，更新发生在24th SCLK falling edge */
    uint32_t ldac_cmd = DAC8563_BuildCommand(DAC8563_CMD_SET_LDAC_MASK, 0x0u, 0x0003u);
    uint8_t ldac_data[3] = {
        (uint8_t)((ldac_cmd >> 16) & 0xFFu),
        (uint8_t)((ldac_cmd >> 8) & 0xFFu),
        (uint8_t)(ldac_cmd & 0xFFu)
    };
    status = DAC8563_Transmit(hdac, ldac_data, 3);
    if (status != HAL_OK) return status;

    /* 与内部基准匹配：默认增益设为2（0~5V满量程） */
    status = DAC8563_SetGain(hdac, DAC8563_GAIN_B2_A2);
    if (status != HAL_OK) return status;

    hdac->initialized = 1;
    return HAL_OK;
}

/* 设置单个通道电压（同步更新模式） */
HAL_StatusTypeDef DAC8563_SetVoltage(DAC8563_HandleTypeDef *hdac, 
                                     uint8_t channel, 
                                     float voltage) {

    if (!hdac->initialized) return HAL_ERROR;

    /* 电压范围检查 */
    if (voltage < DAC_OUTPUT_MIN_VOLTAGE) voltage = DAC_OUTPUT_MIN_VOLTAGE;
    if (voltage > DAC_OUTPUT_MAX_VOLTAGE) voltage = DAC_OUTPUT_MAX_VOLTAGE;

    return DAC8563_SetCode(hdac, channel, DAC8563_VoltageToCode(voltage));
}

/* 同时设置两个通道电压（阻塞方式） */
HAL_StatusTypeDef DAC8563_SetVoltageBoth(DAC8563_HandleTypeDef *hdac, 
                                         float voltage_a, 
                                         float voltage_b) {

    if (!hdac->initialized) return HAL_ERROR;

    if (voltage_a < DAC_OUTPUT_MIN_VOLTAGE) voltage_a = DAC_OUTPUT_MIN_VOLTAGE;
    if (voltage_a > DAC_OUTPUT_MAX_VOLTAGE) voltage_a = DAC_OUTPUT_MAX_VOLTAGE;
    if (voltage_b < DAC_OUTPUT_MIN_VOLTAGE) voltage_b = DAC_OUTPUT_MIN_VOLTAGE;
    if (voltage_b > DAC_OUTPUT_MAX_VOLTAGE) voltage_b = DAC_OUTPUT_MAX_VOLTAGE;

    return DAC8563_SetCodeBoth(hdac, DAC8563_VoltageToCode(voltage_a), DAC8563_VoltageToCode(voltage_b));
}

HAL_StatusTypeDef DAC8563_SetCode(DAC8563_HandleTypeDef *hdac,
                                  uint8_t channel,
                                  uint16_t code) {
    if (!hdac || !hdac->initialized) return HAL_ERROR;
    if (channel != DAC8563_ADDR_DAC_A && channel != DAC8563_ADDR_DAC_B) return HAL_ERROR;

    uint32_t frame = DAC8563_BuildCommand(DAC8563_CMD_WRITE_INPUT_N_UPDATE_N, channel, code);
    uint8_t tx_data[3] = {
        (uint8_t)((frame >> 16) & 0xFFu),
        (uint8_t)((frame >> 8) & 0xFFu),
        (uint8_t)(frame & 0xFFu)
    };
    return DAC8563_Transmit(hdac, tx_data, 3);
}

HAL_StatusTypeDef DAC8563_SetCodeBoth(DAC8563_HandleTypeDef *hdac,
                                      uint16_t code_a,
                                      uint16_t code_b) {
    if (!hdac || !hdac->initialized) return HAL_ERROR;

    uint32_t frame_a = DAC8563_BuildCommand(DAC8563_CMD_WRITE_INPUT_N, DAC8563_ADDR_DAC_A, code_a);
    uint32_t frame_b = DAC8563_BuildCommand(DAC8563_CMD_WRITE_INPUT_N, DAC8563_ADDR_DAC_B, code_b);
    uint32_t frame_upd = DAC8563_BuildCommand(DAC8563_CMD_SOFT_LDAC_UPDATE_N, DAC8563_ADDR_DAC_ALL, 0x0000u);

    uint8_t tx_a[3] = {
        (uint8_t)((frame_a >> 16) & 0xFFu),
        (uint8_t)((frame_a >> 8) & 0xFFu),
        (uint8_t)(frame_a & 0xFFu)
    };
    uint8_t tx_b[3] = {
        (uint8_t)((frame_b >> 16) & 0xFFu),
        (uint8_t)((frame_b >> 8) & 0xFFu),
        (uint8_t)(frame_b & 0xFFu)
    };
    uint8_t tx_upd[3] = {
        (uint8_t)((frame_upd >> 16) & 0xFFu),
        (uint8_t)((frame_upd >> 8) & 0xFFu),
        (uint8_t)(frame_upd & 0xFFu)
    };

    HAL_StatusTypeDef status = DAC8563_Transmit(hdac, tx_a, 3);
    if (status != HAL_OK) return status;
    status = DAC8563_Transmit(hdac, tx_b, 3);
    if (status != HAL_OK) return status;
    return DAC8563_Transmit(hdac, tx_upd, 3);
}

/* 同时设置两个通道电压（DMA方式） */
HAL_StatusTypeDef DAC8563_SetVoltageBothDMA(DAC8563_HandleTypeDef *hdac, 
                                           float voltage_a, 
                                           float voltage_b) {
    
    if (!hdac || !hdac->initialized) return HAL_ERROR;
    
    /* 电压范围检查 */
    if (voltage_a < DAC_OUTPUT_MIN_VOLTAGE) voltage_a = DAC_OUTPUT_MIN_VOLTAGE;
    if (voltage_a > DAC_OUTPUT_MAX_VOLTAGE) voltage_a = DAC_OUTPUT_MAX_VOLTAGE;
    if (voltage_b < DAC_OUTPUT_MIN_VOLTAGE) voltage_b = DAC_OUTPUT_MIN_VOLTAGE;
    if (voltage_b > DAC_OUTPUT_MAX_VOLTAGE) voltage_b = DAC_OUTPUT_MAX_VOLTAGE;
    
    if (hdac->spi_busy) return HAL_BUSY;

    /* 连续两帧各自更新A/B，并在帧间拉高CS，保证每个24bit命令被可靠锁存 */
    uint16_t code_a = DAC8563_VoltageToCode(voltage_a);
    uint16_t code_b = DAC8563_VoltageToCode(voltage_b);
    uint32_t cmd_a = DAC8563_BuildCommand(DAC8563_CMD_WRITE_INPUT_N_UPDATE_N, DAC8563_ADDR_DAC_A, code_a);
    uint32_t cmd_b = DAC8563_BuildCommand(DAC8563_CMD_WRITE_INPUT_N_UPDATE_N, DAC8563_ADDR_DAC_B, code_b);

    s_dma_frames[0][0] = (uint8_t)((cmd_a >> 16) & 0xFFu);
    s_dma_frames[0][1] = (uint8_t)((cmd_a >> 8) & 0xFFu);
    s_dma_frames[0][2] = (uint8_t)(cmd_a & 0xFFu);
    s_dma_frames[1][0] = (uint8_t)((cmd_b >> 16) & 0xFFu);
    s_dma_frames[1][1] = (uint8_t)((cmd_b >> 8) & 0xFFu);
    s_dma_frames[1][2] = (uint8_t)(cmd_b & 0xFFu);

    hdac->spi_busy = 1;
    s_dma_owner = hdac;
    s_dma_stage = 0;
    DAC8563_CS_Low(hdac);

    HAL_StatusTypeDef status = HAL_SPI_Transmit_DMA(hdac->hspi, s_dma_frames[0], 3);
    if (status != HAL_OK) {
        DAC8563_CS_High(hdac);
        hdac->spi_busy = 0;
        s_dma_stage = 0;
        s_dma_owner = NULL;
    }

    return status;
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi) {
    if (s_dma_owner != NULL && s_dma_owner->hspi == hspi) {
        DAC8563_CS_High(s_dma_owner);

        if (s_dma_stage == 0) {
            s_dma_stage = 1;
            DAC8563_CS_Low(s_dma_owner);
            if (HAL_SPI_Transmit_DMA(s_dma_owner->hspi, s_dma_frames[1], 3) != HAL_OK) {
                DAC8563_CS_High(s_dma_owner);
                s_dma_owner->spi_busy = 0;
                s_dma_stage = 0;
                s_dma_owner = NULL;
            }
            return;
        }

        s_dma_owner->spi_busy = 0;
        s_dma_stage = 0;
        s_dma_owner = NULL;
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi) {
    if (s_dma_owner != NULL && s_dma_owner->hspi == hspi) {
        DAC8563_CS_High(s_dma_owner);
        s_dma_owner->spi_busy = 0;
        s_dma_stage = 0;
        s_dma_owner = NULL;
    }
}

HAL_StatusTypeDef DAC8563_EnableInternalReference(DAC8563_HandleTypeDef *hdac, uint8_t enable) {
    if (!hdac) return HAL_ERROR;

    uint16_t data = enable ? DAC8563_INT_REF_ENABLE : DAC8563_INT_REF_DISABLE;
    uint32_t frame = DAC8563_BuildCommand(DAC8563_CMD_INTERNAL_REF_CTRL, 0x0u, data);
    uint8_t tx_data[3] = {
        (uint8_t)((frame >> 16) & 0xFFu),
        (uint8_t)((frame >> 8) & 0xFFu),
        (uint8_t)(frame & 0xFFu)
    };
    return DAC8563_Transmit(hdac, tx_data, 3);
}

HAL_StatusTypeDef DAC8563_SetGain(DAC8563_HandleTypeDef *hdac, uint16_t gain_cfg) {
    if (!hdac) return HAL_ERROR;
    if (gain_cfg > DAC8563_GAIN_B1_A1) return HAL_ERROR;

    uint32_t frame = DAC8563_BuildCommand(DAC8563_CMD_WRITE_INPUT_N, DAC8563_ADDR_GAIN, gain_cfg);
    uint8_t tx_data[3] = {
        (uint8_t)((frame >> 16) & 0xFFu),
        (uint8_t)((frame >> 8) & 0xFFu),
        (uint8_t)(frame & 0xFFu)
    };
    return DAC8563_Transmit(hdac, tx_data, 3);
}

/* 私有函数：构建24位命令字 */
static uint32_t DAC8563_BuildCommand(uint8_t command, uint8_t address, uint16_t data) {
    /* 24-bit: DB23..DB22 don't care, DB21..DB19 command, DB18..DB16 address, DB15..DB0 data */
    return (((uint32_t)command & 0x07u) << 19) |
           (((uint32_t)address & 0x07u) << 16) |
           ((uint32_t)data & 0xFFFFu);
}

/* 私有函数：电压值转换为DAC代码 */
static uint16_t DAC8563_VoltageToCode(float voltage) {
    /*
     * 转换公式：
     * 1. DAC内部：输出 = (代码/65535) * 2.5V * 2 = (代码/65535) * 5V
     * 2. 外部运放：将0-5V转换为-10V到+10V
     * 3. 所以：目标电压 = (代码/65535) * 20 - 10
     * 4. 反解：代码 = (电压 + 10) / 20 * 65535
     */
    
    float normalized = (voltage + 10.0f) / 20.0f;
    
    /* 确保在0-1范围内 */
    if (normalized < 0.0f) normalized = 0.0f;
    if (normalized > 1.0f) normalized = 1.0f;
    
    uint32_t code = (uint32_t)lroundf(normalized * 65535.0f);
    
    /* 限制代码范围 */
    if (code > 65535) code = 65535;
    
    return (uint16_t)code;
}

/* 私有函数：SPI传输 */
static HAL_StatusTypeDef DAC8563_Transmit(DAC8563_HandleTypeDef *hdac, const uint8_t *data, uint16_t size) {
    if (!hdac || !hdac->hspi || !data || size == 0u) return HAL_ERROR;

    uint32_t timeout = 1000;  // 等待SPI空闲
    
    // 等待SPI总线空闲（简单互斥）
    while (hdac->spi_busy && timeout--) {
        HAL_Delay(1);
    }
    if (timeout == 0) return HAL_TIMEOUT;
    
    hdac->spi_busy = 1;
    DAC8563_CS_Low(hdac);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(hdac->hspi, data, size, 100);
    DAC8563_CS_High(hdac);
    hdac->spi_busy = 0;
    
    return status;
}

void DAC8563_Recovery_Procedure(DAC8563_HandleTypeDef *hdac) {
    if (!hdac || !hdac->hspi) return;

    // 1. 停止所有SPI传输
    HAL_SPI_Abort(hdac->hspi);
    
    // 2. 重置SPI外设
    __HAL_SPI_DISABLE(hdac->hspi);
    HAL_Delay(1);
    __HAL_SPI_ENABLE(hdac->hspi);
    
    // 3. 发送DAC软件复位（完全复位）
    uint32_t reset_cmd = DAC8563_BuildCommand(DAC8563_CMD_SOFT_RESET, 0x0u, 0x0001u);
    uint8_t reset_data[3] = {
        (reset_cmd >> 16) & 0xFF,
        (reset_cmd >> 8) & 0xFF,
        reset_cmd & 0xFF
    };
    
    for (int i = 0; i < 3; i++) {  // 重试3次
        DAC8563_CS_Low(hdac);
        HAL_SPI_Transmit(hdac->hspi, reset_data, 3, 100);
        DAC8563_CS_High(hdac);
        HAL_Delay(2);
    }
    
    // 4. 重新启用内部参考
    uint32_t ref_cmd = DAC8563_BuildCommand(DAC8563_CMD_INTERNAL_REF_CTRL, 0x0u, DAC8563_INT_REF_ENABLE);
    uint8_t ref_data[3] = {
        (ref_cmd >> 16) & 0xFF,
        (ref_cmd >> 8) & 0xFF,
        ref_cmd & 0xFF
    };
    
    DAC8563_CS_Low(hdac);
    HAL_SPI_Transmit(hdac->hspi, ref_data, 3, 100);
    DAC8563_CS_High(hdac);
    HAL_Delay(10);  // 等待参考电压稳定
    
    hdac->spi_busy = 0;
}

float dragon_points[50][2] = {
    {0.150, 0.120}, {0.165, 0.090}, {0.170, 0.055}, {0.165, 0.020}, {0.150, -0.015},
    {0.125, -0.045}, {0.090, -0.070}, {0.050, -0.090}, {0.000, -0.100}, {-0.050, -0.095},
    {-0.100, -0.080}, {-0.135, -0.055}, {-0.155, -0.020}, {-0.160, 0.015}, {-0.150, 0.055},
    {-0.125, 0.090}, {-0.090, 0.110}, {-0.050, 0.120}, {0.000, 0.120}, {0.050, 0.110},
    {0.090, 0.090}, {0.115, 0.060}, {0.125, 0.020}, {0.120, -0.020}, {0.100, -0.060},
    {0.070, -0.090}, {0.030, -0.110}, {-0.020, -0.115}, {-0.070, -0.105}, {-0.105, -0.080},
    {-0.125, -0.045}, {-0.130, 0.000}, {-0.115, 0.045}, {-0.090, 0.075}, {-0.055, 0.090},
    {-0.015, 0.090}, {0.025, 0.080}, {0.060, 0.060}, {0.085, 0.030}, {0.095, -0.005},
    {0.085, -0.040}, {0.060, -0.065}, {0.030, -0.080}, {-0.005, -0.080}, {-0.040, -0.070},
    {-0.070, -0.050}, {-0.090, -0.020}, {-0.095, 0.015}, {-0.085, 0.050}
};

// COMBAT带厚度外轮廓50个点，左→右：C→O→M→B→A→T，坐标±0.17，外轮廓有厚度
float combat_outline_points[50][2] = {
    // 【C字母】带厚度外轮廓（1-8点，左数第1个字母）
    {-0.170, 0.080}, {-0.160, 0.110}, {-0.130, 0.120}, {-0.100, 0.110}, {-0.090, 0.080},
    {-0.100, 0.050}, {-0.130, 0.040}, {-0.160, 0.050},
    // 【O字母】带厚度外轮廓（9-17点，左数第2个字母）
    {-0.060, 0.040}, {-0.040, 0.060}, {-0.035, 0.080}, {-0.040, 0.100}, {-0.060, 0.120},
    {-0.090, 0.120}, {-0.110, 0.100}, {-0.110, 0.060}, {-0.090, 0.040},
    // 【M字母】带厚度外轮廓（18-26点，左数第3个字母）
    {0.000, 0.040}, {0.010, 0.120}, {-0.010, 0.080}, {0.010, 0.040}, {0.030, 0.080},
    {0.010, 0.120}, {0.030, 0.120}, {0.050, 0.040}, {0.030, 0.040},
    // 【B字母】带厚度外轮廓（27-35点，左数第4个字母）
    {0.070, 0.040}, {0.085, 0.060}, {0.090, 0.080}, {0.085, 0.100}, {0.070, 0.115},
    {0.050, 0.120}, {0.035, 0.110}, {0.030, 0.090}, {0.035, 0.070},
    // 【A字母】带厚度外轮廓（36-43点，左数第5个字母）
    {0.090, 0.040}, {0.105, 0.120}, {0.090, 0.080}, {0.075, 0.120}, {0.060, 0.040},
    {0.075, 0.070}, {0.090, 0.040}, {0.100, 0.050},
    // 【T字母】带厚度外轮廓（44-50点，左数第6个字母）
    {0.120, 0.120}, {0.100, 0.120}, {0.080, 0.120}, {0.090, 0.120}, {0.090, 0.060},
    {0.090, 0.040}, {0.100, 0.050}
};
