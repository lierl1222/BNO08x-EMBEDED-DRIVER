/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "vofa.h"
#include "bno08x.h"
/* USER CODE BEGIN PV */
#include <stdbool.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define BNO080_RVC_PACKET_LEN 19
// 用于接收 UART 数据的缓冲区
uint8_t g_uart_rx_buffer[BNO080_RVC_PACKET_LEN];

// 新数据标志位，volatile 关键字确保编译器不会优化掉对该变量的访问
volatile bool g_new_rvc_data_flag = false;

// 定义一个结构体来存储解析后的 BNO080 数据
typedef struct {
    uint8_t index;
    float yaw_deg;
    float pitch_deg;
    float roll_deg;
    float acc_x_mg;
    float acc_y_mg;
    float acc_z_mg;
} BNO080_RVC_Data;

// 实例化数据结构体
BNO080_RVC_Data g_bno080_data;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
float dataloader[6];
// BNO085_Data_t bno085_data;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// uint8_t bno085_dmaBuffer[19]; 
// volatile uint8_t bno085_rx_complete = 0;   // 接收完成标志位
// volatile uint8_t bno085_rx_index = 0;      // 接收数据索引
// void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
// {
//     if(huart->Instance == UART5)
//     {
//         if(bno085_rx_index < 19 && bno085_dmaBuffer[0]==0xAA)  // BNO085数据包固定19字节
//         {
//             // 继续接收下一个字节
//             HAL_UART_Receive_IT(&huart5, (uint8_t*)&bno085_dmaBuffer[bno085_rx_index], 1);
//             bno085_rx_index++;
            
//             if(bno085_rx_index == 19)  // 接收完整数据包
//             {
//                 bno085_rx_complete = 1;   // 置位完成标志
//                 bno085_rx_index = 0;      // 重置索引，准备下次接收
//             }
//         }
//     }
// }
typedef enum {
  IDLE,
  first_AA,
  second_AA,
  Batch
}bno08x_state_t;
bno08x_state_t bno08x_state=IDLE;
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    // 判断是否是目标 UART 外设触发的中断 (例如 USART1)
    if (huart->Instance == UART5)
    {
        // 检查数据包头是否为 0xAAAA
        // 手册 Figure 1-25 指出 Header 为 0xAAAA 
        // if (g_uart_rx_buffer[0] == 0xAA && g_uart_rx_buffer[1] == 0xAA)
        // {
        //     // 包头正确，置起标志位，通知主循环处理数据
        //     g_new_rvc_data_flag = true;
        // }
        // if (g_uart_rx_buffer[0] == 0xAA){

        //   HAL_UART_Receive_IT(&huart5, g_uart_rx_buffer, 1);
        // }
        switch (bno08x_state)
        {
        case IDLE: 
          if (g_uart_rx_buffer[0] == 0xAA){
            bno08x_state=first_AA;
            HAL_UART_Receive_IT(&huart5, &g_uart_rx_buffer[1], 1);
          }else{
            HAL_UART_Receive_IT(&huart5, g_uart_rx_buffer, 1);
          }
        break;
        case first_AA:
        if (g_uart_rx_buffer[1] == 0xAA){
          bno08x_state=second_AA;
          HAL_UART_Receive_IT(&huart5, &g_uart_rx_buffer[2], BNO080_RVC_PACKET_LEN-2);
        }else {
                // 如果第二个字节不是0xAA，返回IDLE状态重新开始
                bno08x_state = IDLE;
                HAL_UART_Receive_IT(&huart5, g_uart_rx_buffer, 1);
            }
        break;
        case second_AA:
        g_new_rvc_data_flag = true;
        bno08x_state=Batch;
        HAL_UART_Receive_IT(&huart5, g_uart_rx_buffer, BNO080_RVC_PACKET_LEN);
        break;
        case Batch:
              HAL_UART_Receive_IT(&huart5, g_uart_rx_buffer, BNO080_RVC_PACKET_LEN);
              g_new_rvc_data_flag = true;
        break;
        }
        

        // 无论本次数据是否有效，都必须重新启动下一次中断接收
        // 否则程序将只会接收一次数据
        // HAL_UART_Receive_IT(&huart5, g_uart_rx_buffer, BNO080_RVC_PACKET_LEN);
    }
}
// 初始化接收函数
// void UART5_StartReceive(void)
// {
//     bno085_rx_index = 0;
//     bno085_rx_complete = 0;
//     HAL_UART_Receive_IT(&huart5, (uint8_t*)&bno085_dmaBuffer[0], 1);
// }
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
  MX_USART1_UART_Init();
  MX_UART5_Init();
  // UART5_StartReceive();
  HAL_UART_Receive_IT(&huart5, g_uart_rx_buffer, 1);
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
  //   if(bno085_rx_complete){
  //     parseBNO085Data(bno085_dmaBuffer,&bno085_data);           // 解析数据
  //     HAL_GPIO_TogglePin(DS_0_GPIO_Port,DS_0_Pin);
  //     bno085_rx_complete = 0;      // 清除标志位
  //         dataloader[0]=bno085_data.roll;

  //   dataloader[1]=bno085_data.pitch;
  //   dataloader[2]=bno085_data.yaw;
  //   dataloader[3]=bno085_data.ax;
  //   dataloader[4]=bno085_data.ay;
  //   dataloader[5]=bno085_data.az;
  // //   dataloader[6]=getMagX();
  // //   dataloader[7]=getMagY();
  // //   dataloader[8]=getMagZ();
  //   justFloat_sender(&huart1,dataloader,6);
  //     UART5_StartReceive();        // 重新启动接收
  //   }
   if (g_new_rvc_data_flag)
    {
        // 1. 清除标志位，防止重复处理
        g_new_rvc_data_flag = false;

        // 2. 数据处理和校验和计算
        // 根据手册，校验和是对 Index 到 Reserved 的所有字节求和 [cite: 497]
        uint8_t checksum = 0;
        for (int i = 2; i < BNO080_RVC_PACKET_LEN - 1; ++i)
        {
            checksum += g_uart_rx_buffer[i];
        }

        // 检查计算出的校验和是否与数据包中的最后一个字节匹配
        if (checksum == g_uart_rx_buffer[18])
        {
            // 校验成功，解析数据
            g_bno080_data.index = g_uart_rx_buffer[2];

            // 提取数据，注意是小端格式 (LSB first) 
            // 并转换为带符号的 16 位整数
            int16_t raw_yaw   = (int16_t)(g_uart_rx_buffer[4] << 8 | g_uart_rx_buffer[3]);
            int16_t raw_pitch = (int16_t)(g_uart_rx_buffer[6] << 8 | g_uart_rx_buffer[5]);
            int16_t raw_roll  = (int16_t)(g_uart_rx_buffer[8] << 8 | g_uart_rx_buffer[7]);

            g_bno080_data.acc_x_mg = (float)(g_uart_rx_buffer[10] << 8 | g_uart_rx_buffer[9]);
            g_bno080_data.acc_y_mg = (float)(g_uart_rx_buffer[12] << 8 | g_uart_rx_buffer[11]);
            g_bno080_data.acc_z_mg = (float)(g_uart_rx_buffer[14] << 8 | g_uart_rx_buffer[13]);

            // 根据手册，角度单位是 0.01°，需要除以 100.0 得到实际度数 [cite: 492, 494, 496]
            g_bno080_data.yaw_deg   = (float)raw_yaw / 100.0f;
            g_bno080_data.pitch_deg = (float)raw_pitch / 100.0f;
            g_bno080_data.roll_deg  = (float)raw_roll / 100.0f;

    dataloader[0]=-g_bno080_data.yaw_deg;
    dataloader[1]=g_bno080_data.pitch_deg;
    dataloader[2]=g_bno080_data.roll_deg;
    dataloader[3]=g_bno080_data.acc_x_mg;
    dataloader[4]=g_bno080_data.acc_y_mg;
    dataloader[5]=g_bno080_data.acc_z_mg;
  //   dataloader[6]=getMagX();
  //   dataloader[7]=getMagY();
  //   dataloader[8]=getMagZ();
    justFloat_sender(&huart1,dataloader,6);
        }
    }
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

