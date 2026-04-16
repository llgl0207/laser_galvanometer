/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "dac8563.h"
#include "math.h"
#include "string.h"
#include "stdio.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RECIEVE_BUFF_SIZE 11
#define SEND_BUFF_SIZE 256
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern SPI_HandleTypeDef hspi1;
DAC8563_HandleTypeDef hdac;
float V1=-8,V2=-8;
extern TIM_HandleTypeDef htim1;
volatile uint32_t timer1_ticks = 0;
volatile uint8_t dac_update_flag = 0;
uint8_t scan_state = 0;
float scan_percent = -8;
float angle = 0;
float Pitch_cmd = 0,Yaw_cmd = 0;
float targetPitch = 0, targetYaw = 0;
uint8_t fireAdvise = 0;
uint8_t rxBuffer[RECIEVE_BUFF_SIZE] = {0};
uint8_t txBuffer[SEND_BUFF_SIZE] = {0};
extern float dragon_points[50][2];
extern float combat_outline_points[50][2];
uint16_t count = 0;
typedef struct
{
	uint8_t head;
	uint8_t reserve1;
	float pitch;
	float yaw;
	float x_voltage;
	float y_voltage;
	uint8_t end;
}Send_Packet;
Send_Packet send_packet;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void Galvo_Scanning_Demo(void);
void Draw_Circle(void);
void Draw_Raster_Scan(void);
void High_Speed_Output_Demo(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
//  HAL_TIM_Base_Start(&htim1);
  HAL_TIM_Base_Start_IT(&htim1);
  
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_SET);
  
	if (DAC8563_Init(&hdac, &hspi1, GPIOA, GPIO_PIN_4) != HAL_OK) {
        Error_Handler();
    }
	HAL_UART_Receive_IT(&huart1, rxBuffer, RECIEVE_BUFF_SIZE);
//	DAC8563_SetVoltage(&hdac, DAC_ADDR_CHANNEL_A, 0.0f);     // 输出0V
//    DAC8563_SetVoltage(&hdac, DAC_ADDR_CHANNEL_B, 5.0f);     // 输出+5V
//    HAL_Delay(100);
//    
//    /* 示例2：同时输出两个电压（阻塞方式） */
//    DAC8563_SetVoltageBoth(&hdac, -5.0f, 5.0f);  // A: -5V, B: +5V
//    HAL_Delay(100);
//    
//    /* 示例3：生成激光振镜扫描波形 */
//    Galvo_Scanning_Demo();
	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//	DAC8563_SetVoltage(&hdac, DAC_ADDR_CHANNEL_A, V1);     // 输出0V
//	DAC8563_SetVoltage(&hdac, DAC_ADDR_CHANNEL_B, V2);     // 输出+5V
//	  if(V1 >= 8) V1 = -8;
//	  else V1 += 0.03;
//	  if(V2 <= -8) V2 = 8;
//	  else V2 -= 0.03;
//	  DAC8563_SetVoltageBoth(&hdac, V1, V2);
	
//	if (dac_update_flag) 
	if(timer1_ticks%100== 0)
	{
		dac_update_flag = 0;
		
//		if(V1 >= 8) V1 = -8;
//		else V1 += 0.03;
//		if(V2 <= -8) V2 = 8;
//		else V2 -= 0.03;
		//±0.17弧度映射到±10V
//		targetPitch = Pitch_cmd * 10.0 / 0.17;
//		targetYaw = Yaw_cmd * 10.0 / 0.17;
//		count++;
//		if(count == 50) count = 0;
//		Yaw_cmd = combat_outline_points[count][0];
//		Pitch_cmd = combat_outline_points[count][1];
//		targetPitch 	= 52.73 * Pitch_cmd - 0.8292;
//		targetYaw 	= 47.73 * Yaw_cmd - 1.960;
		DAC8563_SetVoltageBoth(&hdac, targetYaw, targetPitch);
		

//		
//		DAC8563_SetVoltageBoth(&hdac, V1, V2);
	}
		if(timer1_ticks % 1000000 == 0)
			DAC8563_Recovery_Procedure(&hdac);
//		HAL_Delay(1);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
	  if(rxBuffer[0] == 0xFF && rxBuffer[10] == 0xFE)
	  {
		  fireAdvise = rxBuffer[1];
		  if(fireAdvise) HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_SET);
		  else HAL_GPIO_WritePin(GPIOD, GPIO_PIN_12, GPIO_PIN_RESET);
		  memcpy(&Pitch_cmd, &rxBuffer[2],4);
		  memcpy(&Yaw_cmd, &rxBuffer[6],4);
//		  memcpy(&targetPitch, &rxBuffer[2],4);
//		  memcpy(&targetYaw, &rxBuffer[6],4);
		  targetPitch 	= 52.73 * Pitch_cmd - 0.8292;
		  targetYaw 	= 47.73 * Yaw_cmd - 1.960;
//		  snprintf((char*)txBuffer,sizeof(txBuffer),"当前出光状态：%d\n当前Pitch指令：%f\n当前Yaw指令：%f\n当前Pitch电压：%f\n当前Yaw电压：%f",fireAdvise,Pitch_cmd,Yaw_cmd,targetPitch,targetYaw);
		  send_packet.head = 0xFF;
		  send_packet.pitch = Pitch_cmd;
		  send_packet.yaw = Yaw_cmd;
		  send_packet.x_voltage = targetYaw;
		  send_packet.y_voltage = targetPitch;
		  send_packet.end = 0xFE;
		  memcpy(&send_packet, txBuffer, sizeof(Send_Packet));
		  HAL_UART_Transmit_IT(&huart1, txBuffer, sizeof(Send_Packet));
	  }
    HAL_UART_Receive_IT(&huart1, rxBuffer, RECIEVE_BUFF_SIZE);
  }
}

void Galvo_Scanning_Demo(void) {
    float freq_x = 100.0f;    // X轴频率：100Hz
    float freq_y = 50.0f;     // Y轴频率：50Hz
    float amp_x = 8.0f;       // X轴幅值：8V
    float amp_y = 8.0f;       // Y轴幅值：8V
    float offset_x = 0.0f;    // X轴偏置
    float offset_y = 0.0f;    // Y轴偏置
    
    uint32_t start_time = HAL_GetTick();
    
    while (1) {
        /* 计算经过的时间（秒） */
        float t = (HAL_GetTick() - start_time) / 1000.0f;
        
        /* 生成X/Y轴的正弦波形 */
        float voltage_x = offset_x + amp_x * sin(2 * 3.14159f * freq_x * t);
        float voltage_y = offset_y + amp_y * cos(2 * 3.14159f * freq_y * t);
        
        /* 输出到DAC */
        DAC8563_SetVoltageBoth(&hdac, voltage_x, voltage_y);
        
        /* 控制更新速率（约10kHz） */
        // 使用更精确的延迟或定时器
        HAL_Delay(1);
        
        /* 添加停止条件（例如按按钮停止） */
        // if (HAL_GPIO_ReadPin(BUTTON_GPIO_Port, BUTTON_Pin) == GPIO_PIN_SET) break;
    }
}

/* 绘制图形的函数 */
void Draw_Circle(void) {
    uint16_t points = 360;  // 360个点
    float radius = 5.0f;    // 半径5V
    
    for (uint16_t i = 0; i < points; i++) {
        float angle = 2 * 3.14159f * i / points;
        
        float voltage_x = radius * cos(angle);
        float voltage_y = radius * sin(angle);
        
        DAC8563_SetVoltageBoth(&hdac, voltage_x, voltage_y);
        
        /* 控制绘图速度 */
        HAL_Delay(1);  // 2ms延迟，约500Hz更新率
    }
}

/* 绘制方波扫描 */
void Draw_Raster_Scan(void) {
    uint16_t lines = 100;     // 100行
    uint16_t points_per_line = 100;  // 每行100点
    
    for (uint16_t line = 0; line < lines; line++) {
        for (uint16_t point = 0; point < points_per_line; point++) {
            /* 计算X位置：-8V到+8V */
            float voltage_x = -8.0f + 16.0f * point / points_per_line;
            
            /* 计算Y位置：-8V到+8V */
            float voltage_y = -8.0f + 16.0f * line / lines;
            
            DAC8563_SetVoltageBoth(&hdac, voltage_x, voltage_y);
            
            /* 短延迟 */
            // HAL_Delay(0.01);
        }
    }
}

/* 使用DMA的高性能输出 */
void High_Speed_Output_Demo(void) {
    /* 预计算波形数据 */
    #define WAVE_POINTS 1000
    static float wave_x[WAVE_POINTS];
    static float wave_y[WAVE_POINTS];
    
    /* 生成正弦波数据 */
    for (int i = 0; i < WAVE_POINTS; i++) {
        wave_x[i] = 8.0f * sin(2 * 3.14159f * i / WAVE_POINTS);
        wave_y[i] = 8.0f * cos(2 * 3.14159f * i / WAVE_POINTS);
    }
    
    /* 使用DMA连续输出 */
    for (int i = 0; i < WAVE_POINTS; i++) {
        /* 使用DMA方式传输 */
        DAC8563_SetVoltageBothDMA(&hdac, wave_x[i], wave_y[i]);
        
        /* 固定频率输出（例如10kHz） */
        // 这里可以使用定时器来精确控制时间间隔
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
