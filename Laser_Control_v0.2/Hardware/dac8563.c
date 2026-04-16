#include "dac8563.h"
#include <math.h>

/* 私有函数声明 */
static uint32_t DAC8563_BuildCommand(uint8_t command, uint8_t address, uint16_t data);
static uint16_t DAC8563_VoltageToCode(float voltage);
static HAL_StatusTypeDef DAC8563_Transmit(DAC8563_HandleTypeDef *hdac, uint8_t *data, uint16_t size);

/* 初始化DAC8563 */
HAL_StatusTypeDef DAC8563_Init(DAC8563_HandleTypeDef *hdac, 
                               SPI_HandleTypeDef *hspi, 
                               GPIO_TypeDef *cs_port, 
                               uint16_t cs_pin) {
    
    if (!hdac || !hspi) return HAL_ERROR;
    
    hdac->hspi = hspi;
    hdac->cs_port = cs_port;
    hdac->cs_pin = cs_pin;
    
    /* CS引脚初始化为高电平 */
    DAC8563_CS_High(hdac);
    
    /* 软件复位（完全复位） */
    uint32_t reset_cmd = DAC8563_BuildCommand(DAC_CMD_SOFT_RESET, 0x00, 0x0001);
    uint8_t reset_data[3] = {
        (reset_cmd >> 16) & 0xFF,
        (reset_cmd >> 8) & 0xFF,
        reset_cmd & 0xFF
    };
    
    HAL_StatusTypeDef status = DAC8563_Transmit(hdac, reset_data, 3);
    if (status != HAL_OK) return status;
    
    HAL_Delay(10);
    
    /* 启用内部参考电压（必须，因为硬件使用内部参考） */
    uint32_t ref_cmd = DAC8563_BuildCommand(DAC_CMD_INTERNAL_REF, 0x00, DAC_INT_REF_ENABLE);
    uint8_t ref_data[3] = {
        (ref_cmd >> 16) & 0xFF,
        (ref_cmd >> 8) & 0xFF,
        ref_cmd & 0xFF
    };
    
    status = DAC8563_Transmit(hdac, ref_data, 3);
    if (status != HAL_OK) return status;
    
    HAL_Delay(10);
    
    /* 设置两个通道为同步更新模式（LDAC引脚接地） */
    uint32_t ldac_cmd = DAC8563_BuildCommand(DAC_CMD_LDAC_REGISTER, 0x00, 0x0003);
    uint8_t ldac_data[3] = {
        (ldac_cmd >> 16) & 0xFF,
        (ldac_cmd >> 8) & 0xFF,
        ldac_cmd & 0xFF
    };
    
    status = DAC8563_Transmit(hdac, ldac_data, 3);
    if (status == HAL_OK) {
        hdac->initialized = 1;
    }
    
    return status;
}

/* 设置单个通道电压（同步更新模式） */
HAL_StatusTypeDef DAC8563_SetVoltage(DAC8563_HandleTypeDef *hdac, 
                                     uint8_t channel, 
                                     float voltage) {
    
    if (!hdac->initialized) return HAL_ERROR;
    
    /* 电压范围检查 */
    if (voltage < DAC_OUTPUT_MIN_VOLTAGE) voltage = DAC_OUTPUT_MIN_VOLTAGE;
    if (voltage > DAC_OUTPUT_MAX_VOLTAGE) voltage = DAC_OUTPUT_MAX_VOLTAGE;
    
    /* 转换为DAC代码 */
    uint16_t dac_code = DAC8563_VoltageToCode(voltage);
    
    /* 构建命令：写入输入寄存器并立即更新DAC */
    uint32_t command = DAC8563_BuildCommand(DAC_CMD_WRITE_INPUT_UPDATE, channel, dac_code);
    
    uint8_t tx_data[3] = {
        (command >> 16) & 0xFF,
        (command >> 8) & 0xFF,
        command & 0xFF
    };
    
    return DAC8563_Transmit(hdac, tx_data, 3);
}

/* 同时设置两个通道电压（阻塞方式） */
HAL_StatusTypeDef DAC8563_SetVoltageBoth(DAC8563_HandleTypeDef *hdac, 
                                         float voltage_a, 
                                         float voltage_b) {
    
    if (!hdac->initialized) return HAL_ERROR;
    
    HAL_StatusTypeDef status_a = DAC8563_SetVoltage(hdac, DAC_ADDR_CHANNEL_A, voltage_a);
    HAL_StatusTypeDef status_b = DAC8563_SetVoltage(hdac, DAC_ADDR_CHANNEL_B, voltage_b);
    
    return (status_a == HAL_OK && status_b == HAL_OK) ? HAL_OK : HAL_ERROR;
}

/* 同时设置两个通道电压（DMA方式） */
HAL_StatusTypeDef DAC8563_SetVoltageBothDMA(DAC8563_HandleTypeDef *hdac, 
                                           float voltage_a, 
                                           float voltage_b) {
    
    if (!hdac->initialized) return HAL_ERROR;
    
    /* 电压范围检查 */
    if (voltage_a < DAC_OUTPUT_MIN_VOLTAGE) voltage_a = DAC_OUTPUT_MIN_VOLTAGE;
    if (voltage_a > DAC_OUTPUT_MAX_VOLTAGE) voltage_a = DAC_OUTPUT_MAX_VOLTAGE;
    if (voltage_b < DAC_OUTPUT_MIN_VOLTAGE) voltage_b = DAC_OUTPUT_MIN_VOLTAGE;
    if (voltage_b > DAC_OUTPUT_MAX_VOLTAGE) voltage_b = DAC_OUTPUT_MAX_VOLTAGE;
    
    /* 转换为DAC代码 */
    uint16_t code_a = DAC8563_VoltageToCode(voltage_a);
    uint16_t code_b = DAC8563_VoltageToCode(voltage_b);
    
    /* 构建两个命令：分别写入A和B通道并更新 */
    uint32_t cmd_a = DAC8563_BuildCommand(DAC_CMD_WRITE_INPUT_UPDATE, DAC_ADDR_CHANNEL_A, code_a);
    uint32_t cmd_b = DAC8563_BuildCommand(DAC_CMD_WRITE_INPUT_UPDATE, DAC_ADDR_CHANNEL_B, code_b);
    
    static uint8_t tx_data[6];  // 使用static避免局部变量被释放
    
    tx_data[0] = (cmd_a >> 16) & 0xFF;
    tx_data[1] = (cmd_a >> 8) & 0xFF;
    tx_data[2] = cmd_a & 0xFF;
    tx_data[3] = (cmd_b >> 16) & 0xFF;
    tx_data[4] = (cmd_b >> 8) & 0xFF;
    tx_data[5] = cmd_b & 0xFF;
    
    DAC8563_CS_Low(hdac);
    HAL_StatusTypeDef status = HAL_SPI_Transmit_DMA(hdac->hspi, tx_data, 6);
    
    /* 等待DMA传输完成 */
    if (status == HAL_OK) {
        while (HAL_SPI_GetState(hdac->hspi) != HAL_SPI_STATE_READY) {
            // 等待传输完成
        }
    }
    
    DAC8563_CS_High(hdac);
    
    return status;
}

/* 私有函数：构建24位命令字 */
static uint32_t DAC8563_BuildCommand(uint8_t command, uint8_t address, uint16_t data) {
    /* 
     * 格式：| 无关位(2) | 命令(3) | 地址(3) | 数据(16) |
     */
    return ((uint32_t)(command & 0x07) << 19) |
           ((uint32_t)(address & 0x07) << 16) |
           (data & 0xFFFF);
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
    
    uint32_t code = (uint32_t)(normalized * 65535.0f);
    
    /* 限制代码范围 */
    if (code > 65535) code = 65535;
    
    return (uint16_t)code;
}

/* 私有函数：SPI传输 */
static HAL_StatusTypeDef DAC8563_Transmit(DAC8563_HandleTypeDef *hdac, uint8_t *data, uint16_t size) {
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
//    printf("开始DAC恢复过程...\n");
    
    // 1. 停止所有SPI传输
    HAL_SPI_Abort(hdac->hspi);
    
    // 2. 重置SPI外设
    __HAL_SPI_DISABLE(hdac->hspi);
    HAL_Delay(1);
    __HAL_SPI_ENABLE(hdac->hspi);
    
    // 3. 发送DAC软件复位（完全复位）
    uint32_t reset_cmd = ((uint32_t)DAC_CMD_SOFT_RESET << 19) | 0x0001;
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
    uint32_t ref_cmd = ((uint32_t)DAC_CMD_INTERNAL_REF << 19) | DAC_INT_REF_ENABLE;
    uint8_t ref_data[3] = {
        (ref_cmd >> 16) & 0xFF,
        (ref_cmd >> 8) & 0xFF,
        ref_cmd & 0xFF
    };
    
    DAC8563_CS_Low(hdac);
    HAL_SPI_Transmit(hdac->hspi, ref_data, 3, 100);
    DAC8563_CS_High(hdac);
    HAL_Delay(10);  // 等待参考电压稳定
    
//    printf("DAC恢复完成\n");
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
