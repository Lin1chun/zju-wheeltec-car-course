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
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
float ranger_dis=0;
float temperature=0;
uint8_t k210_buffer[30];
uint8_t k210_active_cnt = 0;
uint8_t k210_active_flag=0;

C10B_Sendmsg c10b_send = { 0 };

#define RX_BUFFER_SIZE 256
uint8_t rx_buffer[RX_BUFFER_SIZE];
uint8_t rx_byte_len = 0;
uint8_t rx_byte;
uint8_t rx_index = 0;
uint8_t k210_buffer_len = 0;
uint8_t c10b_send_len = 0;
uint8_t vx_byte_1 = 0;
uint8_t vx_byte_2 = 0;
uint8_t distance_byte_1 = 0;
uint8_t distance_byte_2 = 0;
uint8_t flag_uart1 = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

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
  //HAL库基础初始化
	HAL_Init();	
  /* Configure the system clock */
	//CPU时钟配置
  SystemClock_Config();
  /* Initialize all configured peripherals */
  //GPIO接口配置
	MX_GPIO_Init();
	//DMA接口配置
  MX_DMA_Init();
	//连接C50C
  MX_UART5_Init();
	//连接K120
  MX_USART3_UART_Init();
	//定时器配置：TIM2、TIM7
  MX_TIM2_Init();
  MX_TIM7_Init();
	//初始化串口1，下载程序串口
	MX_USART1_UART_Init();
	//启动串口1接收，每次接收 1 个字节
	HAL_UART_Receive_IT(&huart1, &rx_byte_len, 1);
	
	//DWT计数器频率配置
	DWT_Init();
	//OLED配置
	OLED_Init();
	//启动超声波通道，TIM2 配置为输入捕获模式
	HAL_TIM_IC_Start_IT(&htim2,TIM_CHANNEL_2);
	//MPU6050初始化
	MPU6050_initialize();
	//MPU6050内置DMP的初始化
	DMP_Init();
	//启动DMA接收K210数据
	HAL_UARTEx_ReceiveToIdle_DMA(&huart3,k210_buffer,30);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  
		if(rx_index >= 4)
    {
			vx_byte_1 = rx_buffer[0];
			vx_byte_2 = rx_buffer[1];
			distance_byte_1 = rx_buffer[2];
			distance_byte_2 = rx_buffer[3];
			
			// 清空接收缓冲区和计数
			rx_index = 0;
			memset(rx_buffer, 0, RX_BUFFER_SIZE);
			flag_uart1 = 1;
		}
		
		//串口3、串口5数据发送到串口1
		if(k210_buffer_len > 0)
		{
			HAL_UART_Transmit(&huart1, k210_buffer, k210_buffer_len, 500);
			k210_buffer_len = 0;
			delay_ms(80);
		}
		if(c10b_send_len > 0)
		{
			HAL_UART_Transmit(&huart1,(uint8_t*)&c10b_send,sizeof(c10b_send),500);
			c10b_send_len = 0;
		}
		
		//姿态显示，打印字符串以及浮点数值
	  OLED_ShowString(0,0,"Pitch");
	  OLED_ShowString(0,10,"Roll");
	  OLED_ShowString(0,20,"Yaw");
	  OLED_ShowFloat(50,0,Pitch,3,2);	//俯仰角
	  OLED_ShowFloat(50,10,Roll,3,2);	//横滚角
	  OLED_ShowFloat(50,20,Yaw,3,2);	//偏航角
	  
	  //温度显示
	  OLED_ShowString(0,30,"temp");
	  OLED_ShowFloat(50,30,temperature,3,2);
	  
	  //距离显示
	  OLED_ShowString(0,40,"dis");
	  OLED_ShowFloat(50,40,ranger_dis,3,2);
	  
	  //巡线中心与识别面积显示
	  OLED_ShowNumber(30,50,k210.cx,3,12);
	  OLED_ShowNumber(60,50,k210.size,4,12);
		//刷新OLED屏幕
	  OLED_Refresh_Gram();
	  delay_ms(10);
    /* USER CODE END WHILE */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
//串口重定向
UART_HandleTypeDef *DebugSerial = &huart1;

//printf函数实现
int fputc(int ch,FILE* stream)
{
	while( HAL_OK != HAL_UART_Transmit(DebugSerial,(const uint8_t *)&ch,1,100));
	return ch;
}

//MPU6050外部中断
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	static uint8_t ranger_cnt = 0;
	static uint32_t temperature_cnt = 0;
	static uint8_t c50c_send_cnt = 0;
	uint8_t tempbuffer[2];
	
	//MPU6050 外部中断引脚触发 频率为 DEFAULT_MPU_HZ
	if( GPIO_Pin == MPU6050_INT_Pin )
	{
		//获取温度值
		temperature_cnt++;
		if( temperature_cnt>=100*5 )
		{
			temperature_cnt=0;
			pIICInterface_t iic = &User_sIICDev;
			iic->read_reg(0x68<<1,0x41,tempbuffer,2,200);
			temperature = (float)((short)(tempbuffer[0]<<8|tempbuffer[1]))/340.0f+36.53f;//温度数据
		}	
		//陀螺仪数据读取
		 Read_DMP();	
		//触发超声波工作 20Hz
		ranger_cnt++;
		if( ranger_cnt>=5 )
		{
			ranger_cnt=0;
			HAL_GPIO_WritePin(ranger_tri_GPIO_Port,ranger_tri_Pin,GPIO_PIN_RESET);
			delay_us(15);
			HAL_GPIO_WritePin(ranger_tri_GPIO_Port,ranger_tri_Pin,GPIO_PIN_SET);
		}		
		//k210活跃检测
		k210_active_cnt++;
		if( k210_active_cnt>=100*1 )
		{
			k210_active_flag = 0;
		}	
		//20Hz频率传输数据到C50C
		c50c_send_cnt++;
		if( c50c_send_cnt>=5 )
		{
			c50c_send_cnt = 0;
			c10b_send.Head1 = C10B_HEAD1;
			c10b_send.Head2 = C10B_HEAD2;
			c10b_send.k210_alive = k210_active_flag;
			c10b_send.k210_cx = k210.cx;
			c10b_send.k210_size = k210.size;
			c10b_send.distance = ranger_dis*1000;
			c10b_send.temperature = temperature*100;
			//交通灯：0：巡线，1：左/右转向
			c10b_send.k210_start = k210.start;
			if(flag_uart1 == 1)
			{
				//小车速度
				c10b_send.uart1_vx_1 = vx_byte_1;
				c10b_send.uart1_vx_2 = vx_byte_2;
				//小车停止距离
				c10b_send.uart1_distance_1 = distance_byte_1;
				c10b_send.uart1_distance_2 = distance_byte_2;
				flag_uart1 = 0;
				//
			}
			else
			{
				//小车速度
				c10b_send.uart1_vx_1 = 0;
				c10b_send.uart1_vx_2 = 0;
				//小车停止距离
				c10b_send.uart1_distance_1 = 0;
				c10b_send.uart1_distance_2 = 0;
				flag_uart1 = 0;
				//
			}
			uint8_t* sendptr = (uint8_t*)&c10b_send;
			c10b_send.BCCcheck = calculateBCC(sendptr,sizeof(c10b_send)-1);
			HAL_UART_Transmit(&huart5,sendptr,sizeof(c10b_send),500);
			c10b_send_len = sizeof(c10b_send);
		}
	}
}

//超声波采集辅助变量
uint32_t upvalue=0;
uint32_t downvalue=0;
//超声波采集中断
void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
	#define TIM_COUNT_FREQ 1000000.0f
	enum {
		WaitUp=0,
		WaitDown,
	};
	static uint8_t sm = WaitUp;
	
	//超声波接口触发中断
	if( htim == &htim2 && htim->Channel == HAL_TIM_ACTIVE_CHANNEL_2 )
	{
		switch (sm)
		{
			case WaitUp:
			{
				//读出计数值
				upvalue = HAL_TIM_ReadCapturedValue(&htim2,TIM_CHANNEL_2);
				
				//设置下降沿捕获
				TIM_RESET_CAPTUREPOLARITY(&htim2,TIM_CHANNEL_2);
				TIM_SET_CAPTUREPOLARITY(&htim2,TIM_CHANNEL_2,TIM_ICPOLARITY_FALLING);
				
				//状态机切换
				sm = WaitDown;
				break;
			}
			
			case WaitDown:
			{
				//读取计数值
				downvalue = HAL_TIM_ReadCapturedValue(&htim2,TIM_CHANNEL_2);
				
				//计算距离
				if( upvalue > downvalue )//溢出计算
					ranger_dis = downvalue+0xFFFF - upvalue;
				else
					ranger_dis = downvalue - upvalue;
				
				// S = V*t/2
				ranger_dis = (ranger_dis/TIM_COUNT_FREQ)/2.0f * 340.0f;
				
				//设置上升沿捕获
				TIM_RESET_CAPTUREPOLARITY(&htim2,TIM_CHANNEL_2);
				TIM_SET_CAPTUREPOLARITY(&htim2,TIM_CHANNEL_2,TIM_ICPOLARITY_RISING);
				
				//状态机切换
				sm = WaitUp;
				
				break;
			}
		}	
	}

}

//串口DMA+IDLE中断,处理K210数据
// 【2026-11-23 修复数据冻结】原来用带 static 计数的逐字节状态机解析：只要某次
// DMA 回调收到的字节数不是整帧长度(半帧/两帧粘连/噪声), 状态机就永久错位,
// 之后每帧 BCC 都算错, k210 结构体再也不更新 —— 表现为运行一段时间后
// cx/size 冻结。改为在本次缓冲区内滑动找帧头、按定长校验，不保留跨次状态，
// 任何一次错位都能在下一帧自动恢复。
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if( huart->Instance == USART3 )
	{
		const uint8_t frame_len = sizeof(K210_Recvmsg);   // 14 字节

		if( Size >= frame_len )
		{
			// 一次回调可能含多帧或半帧，取最后一帧有效数据
			for( uint16_t i = 0; i <= (uint16_t)(Size - frame_len); i++ )
			{
				uint8_t *f = &k210_buffer[i];
				if( f[0] != K210_HEAD ) continue;
				if( f[frame_len-1] != K210_END ) continue;
				if( f[frame_len-2] != calculateBCC(f, frame_len-2) ) continue;

				memcpy( &k210, f, frame_len );
				k210_active_cnt = 0;
				k210_active_flag = 1;
			}
		}

		k210_buffer_len = (Size > 255) ? 255 : (uint8_t)Size;

		// 无条件重新使能接收（不再检查 RxState，避免一次状态异常就永久停摆）
		HAL_UARTEx_ReceiveToIdle_DMA(&huart3, k210_buffer, sizeof(k210_buffer));
	}
}

//串口错误(ORE/帧错误/噪声)后 HAL 会停掉 DMA 接收，必须重新 arm，
//否则 C10B 会一直保持最后一帧数据不动。
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if( huart->Instance == USART3 )
	{
		HAL_UARTEx_ReceiveToIdle_DMA(&huart3, k210_buffer, sizeof(k210_buffer));
	}
}

//串口1接收
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        // 准备接收下一个字节
        //rx_index++;
        if (rx_index < RX_BUFFER_SIZE - 1)
        {
          rx_buffer[rx_index++] = rx_byte;
        }
        HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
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
#ifdef USE_FULL_ASSERT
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
