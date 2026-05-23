/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2022 STMicroelectronics.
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
#include "can.h"
#include "dma.h"
#include "lwip.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdlib.h"
#include "string.h"
#include "math.h"
#include "motorZLG.h"
#include "stdio.h"
#include "lwip/udp.h"
#include "m_gy25.h"
#include "udp_server.h"
#include "odrive_can.h"
#include "ZLAC8051_CAN.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define UDP_RX_SIZE 11
#define UDP_TX_SIZE 64
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* UDP Stuff*/

int16_t speedPC[3];

ZL_Motor_TypeDef Roda[4] =
    {
        {.MOTOR_ID = 0x01},
        {.MOTOR_ID = 0x03},
        {.MOTOR_ID = 0x02},
        {.MOTOR_ID = 0x04}};

uint8_t RodaStatus[4];

int16_t speedKine[3];


int idxControl;

uint32_t timerS;

struct udp_pcb *upcb;
char pc_kirim[64];
char pc_terima[64];
uint32_t epochKirim;


int timeoutUDP, statusUDP;

uint8_t uart3_buffer[8];
uint8_t uart3_tx_buffer[2]={0xA5,0x52};
uint8_t kirim_3;


m_gy25_t Gyroscope;
uint8_t GyroReset;
float GyroYaw,GyroOfset;

uint8_t MotorEnable=2;

uint8_t CAN_DataRx_test[8];

uint8_t CAN_Tx_test[8]={0x00,0xDC,0x00,0xE8,0x00,0x00,0x00,0x00};
uint8_t CAN_Tx_SpeedMode[8]={0x00, 0xDA, 0x00, 0x19, 0x00, 0x00, 0x00, 0x2F};

uint16_t EncoderRoda[4];

uint8_t PC2STM_Command;

float STM2PC_VBat = 27.1;

int state_kirim;



// Raisa Variabel PC to STM
uint32_t PC_Epoch;
uint8_t PC_Mode;
int16_t PC_Speed_X,PC_Speed_Y,PC_Speed_Q;

uint32_t PC_TimeConnection;

uint8_t CAN_TX_Data[8]={0x00,0xda,0x00,0x2d,0x00,0x00,0x1f,0x40};
uint8_t CAN_Rx_Data[8];
uint8_t CobaCAN;

uint8_t PrevMode=1;


// Odrive
OD_Axis_HandleTypedef Motor[4];
OD_CAN_HandleTypedef od_hcan;

float vel[4];

uint32_t timer_od;

struct motor_state{
	uint32_t AxisError;
	uint8_t Axis_State;
};


struct motor_state MotorState[4];

uint32_t MotorENC_CPR[4];

float Baterai_V,Baterai_SOC;

uint8_t coba_can;

// ZL8051D
ZLAC8051_typedef mDrv[4];
int32_t ZL8051_ENC[4];
int16_t ZL8051_ENC_Rescale[4];
float ZL8051_VBus;
int32_t ZL8051_VelSP[4];

uint16_t AuxENC[2];



/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void RodaForwardKine(int16_t Vx, int16_t Vy, int16_t Vz);
void Od_setVel(uint8_t ID,float vel);
void od_req_cpr(uint8_t id);
void od_req_bat(uint8_t id);

float map(float x, float in_min, float in_max, float out_min, float out_max) {
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

int16_t ReScale_enc(int32_t rawData);

int32_t SpeedTst=5;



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

  /* Reset of all peripher		 als, Initializes the Flash interface and the Systick. */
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
  MX_CAN1_Init();
  MX_LWIP_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  MX_USART3_UART_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */


  ZL_InitCANBus();
  ZLAC8051_init(&mDrv[0], &hcan1, 1, 0);
  ZLAC8051_init(&mDrv[1], &hcan1, 1, 1);
  ZLAC8051_init(&mDrv[2], &hcan1, 2, 0);
  ZLAC8051_init(&mDrv[3], &hcan1, 2, 1);


  HAL_TIM_Base_Start_IT(&htim6);
  HAL_TIM_Base_Start_IT(&htim7);

  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);


  HAL_Delay(1000);

	udp_server_init((uint8_t*)pc_terima, (uint8_t*)pc_kirim, 9798, UDP_RX_SIZE, UDP_TX_SIZE);
  m_gy25_init(&Gyroscope, &huart3);

  for(int i=0;i<4;i++)
  {
	  ZLAC8051_Enable(&mDrv[i]);
  }


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */


	  PC_TimeConnection = HAL_GetTick() - UDP_Recv_TimeStamp;
	  if(PC_TimeConnection < 600)
	  {
		  statusUDP = 1;
	  }
	  else
	  {
		  statusUDP = 0;
	  }


	  //Routine Motor Velocity & Encoder
	  if (HAL_GetTick() - timer_od > 2)
	  {
			timer_od = HAL_GetTick();
			for(int i=0;i<4;i++)
			{
				ZLAC8051_SetSpeed(&mDrv[i], mDrv[i].Axis, ZL8051_VelSP[i]);
				HAL_Delay(1);
				ZLAC8051_Request_Enc(&mDrv[i], mDrv[i].Axis);
				HAL_Delay(1);

			}
		}


	// Routine 100 ms Req Baterai
    if (HAL_GetTick() - timerS > 100)
    {

      timerS = HAL_GetTick();
     

      // Request Baterai
      ZLAC8051_Request_VBus(&mDrv[2]);

	  Baterai_V = ZL8051_VBus;
	  Baterai_SOC = map(Baterai_V, 24.5, 28.2, 0, 100);

	  if(Baterai_SOC <0)
		 Baterai_SOC =0;
	  else if(Baterai_SOC > 100)
		 Baterai_SOC = 100;



    }



    MX_LWIP_Process();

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

  /** Enables the Clock Security System
  */
  HAL_RCC_EnableCSS();
}

/* USER CODE BEGIN 4 */

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxMsg, CAN_RxData);

	if(RxMsg.StdId == 0x581)
	{
		if(CAN_RxData[0] == 0x43 && CAN_RxData[1] == 0x64 &&
		   CAN_RxData[2] == 0x60 && CAN_RxData[3] == 0x01)
		{
			memcpy(&ZL8051_ENC[0],CAN_RxData+4,4);
			ZL8051_ENC_Rescale[0] = ReScale_enc(ZL8051_ENC[0]);
		}
		else if(CAN_RxData[0] == 0x43 && CAN_RxData[1] == 0x64 &&
				CAN_RxData[2] == 0x60 && CAN_RxData[3] == 0x02)
		{
			memcpy(&ZL8051_ENC[1],CAN_RxData+4,4);
			ZL8051_ENC_Rescale[1] = ReScale_enc(ZL8051_ENC[1]);
		}

	}
	else if(RxMsg.StdId == 0x582)
	{
		if(CAN_RxData[0] == 0x43 && CAN_RxData[1] == 0x64 &&
		   CAN_RxData[2] == 0x60 && CAN_RxData[3] == 0x01)
		{
			memcpy(&ZL8051_ENC[2],CAN_RxData+4,4);
			ZL8051_ENC_Rescale[2] = ReScale_enc(ZL8051_ENC[2]);
		}
		else if(CAN_RxData[0] == 0x43 && CAN_RxData[1] == 0x64 &&
		   CAN_RxData[2] == 0x60 && CAN_RxData[3] == 0x02)
		{
			memcpy(&ZL8051_ENC[3],CAN_RxData+4,4);
			ZL8051_ENC_Rescale[3] = ReScale_enc(ZL8051_ENC[3]);
		}
		else if(CAN_RxData[0] == 0x4b && CAN_RxData[1] == 0x35 &&
				CAN_RxData[2] == 0x20 && CAN_RxData[3] == 0x00)
		{
			uint16_t V_int;
			memcpy(&V_int,CAN_RxData+4,2);
			ZL8051_VBus = ((float)V_int * 0.01)*0.1 + ZL8051_VBus*0.9;
		}

	}



}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{

  if (htim->Instance == TIM6) // Timer Routine 1Khz
  {


		AuxENC[0] = TIM3->CNT;
		AuxENC[1] = TIM4->CNT;


		uint16_t BuffENC[4];
	  	BuffENC[0] = ZL8051_ENC_Rescale[1];
	  	BuffENC[1] = ZL8051_ENC_Rescale[2];
	  	BuffENC[2] = ZL8051_ENC_Rescale[3];
	  	BuffENC[3] = ZL8051_ENC_Rescale[0];

	  	//pc_kirim[0]-[3] is for epoch
		memcpy(pc_kirim+4,&BuffENC[0],2);
		memcpy(pc_kirim+6,&BuffENC[1],2);
		memcpy(pc_kirim+8,&BuffENC[2],2);
		memcpy(pc_kirim+10,&BuffENC[3],2);
		memcpy(pc_kirim+12,&Gyroscope.yaw,4);
		memcpy(pc_kirim+16,&Baterai_V,4);
		memcpy(pc_kirim+20,&Baterai_SOC,4);
		memcpy(pc_kirim+24,&AuxENC[0],2);
		memcpy(pc_kirim+26,&AuxENC[1],2);



  }
  else if (htim->Instance == TIM7) // Timer Routine 50Hz
  {

	  	// Variabel Raisa Dari PC Ke STM
		memcpy(&PC_Epoch, pc_terima, 4);
		memcpy(&PC_Mode, pc_terima + 4, 1);
		memcpy(&PC_Speed_X, pc_terima + 5, 2);
		memcpy(&PC_Speed_Y, pc_terima + 7, 2);
		memcpy(&PC_Speed_Q, pc_terima + 9, 2);

		if(PC_Speed_X > 1000)
			PC_Speed_X = 1000;
		else if(PC_Speed_X <-1000)
			PC_Speed_X = -1000;


		if(PC_Speed_Y > 1000)
			PC_Speed_Y = 1000;
		else if(PC_Speed_Y <-1000)
			PC_Speed_Y = -1000;


		if(PC_Speed_Q > 1000)
			PC_Speed_Q = 1000;
		else if(PC_Speed_Q <-1000)
			PC_Speed_Q = -1000;



		//IF UDP Connected
		if(statusUDP == 1)
		{
			speedKine[0] = PC_Speed_X;
			speedKine[1] = PC_Speed_Y*4;
			speedKine[2] = PC_Speed_Q;
		}
//		else
//		{
//			speedKine[0] = 0;
//			speedKine[1] = 0;
//			speedKine[2] = 0;
//		}




		RodaForwardKine(speedKine[0], speedKine[1], speedKine[2]);


  }
}

void RodaForwardKine(int16_t Vx, int16_t Vy, int16_t Vz)
{
//  Roda[0].MotorSP_Speed = (int32_t)(-sinf((45.0+180) * 0.01745) * Vx + cosf((45.0+180) * 0.01745) * Vy + Vz);
//  Roda[1].MotorSP_Speed = (int32_t)(-sinf((135.0+180) * 0.01745) * Vx + cosf((135.0+180) * 0.01745) * Vy + Vz);
//  Roda[2].MotorSP_Speed = (int32_t)(-sinf((225.0+180) * 0.01745) * Vx + cosf((225.0+180) * 0.01745) * Vy + Vz);
//  Roda[3].MotorSP_Speed = (int32_t)(-sinf((315.0+180) * 0.01745) * Vx + cosf((315.0+180) * 0.01745) * Vy + Vz);

  Roda[0].MotorSP_Speed = (int32_t)((cosf(45*0.01745) * Vx) + sinf(45*0.01745) * Vy + Vz);
  Roda[1].MotorSP_Speed = (int32_t)((cosf(135*0.01745) * Vx) + sinf(135*0.01745) * Vy + Vz);
  Roda[2].MotorSP_Speed = (int32_t)((cosf(225*0.01745) * Vx) + sinf(225*0.01745) * Vy + Vz);
  Roda[3].MotorSP_Speed = (int32_t)((cosf(315*0.01745) * Vx) + sinf(315*0.01745) * Vy + Vz);

//  vel[1] = (float)Roda[1].MotorSP_Speed * -0.008666667;
//  vel[2] = (float)Roda[2].MotorSP_Speed * -0.008666667;
//  vel[3] = (float)Roda[3].MotorSP_Speed * -0.008666667;
//  vel[0] = (float)Roda[0].MotorSP_Speed * -0.008666667;

    vel[1] = (float)Roda[1].MotorSP_Speed * 0.008666667;
    vel[2] = (float)Roda[2].MotorSP_Speed * 0.008666667;
    vel[3] = (float)Roda[3].MotorSP_Speed * 0.008666667;
    vel[0] = (float)Roda[0].MotorSP_Speed * 0.008666667;

//  ZL8051_VelSP[0] = vel[1] * 60.0;
//  ZL8051_VelSP[1] = vel[2] * 60.0;
//  ZL8051_VelSP[2] = vel[3] * 60.0;
//  ZL8051_VelSP[3] = vel[0] * 60.0;
    ZL8051_VelSP[0] = vel[3] * 60.0;
    ZL8051_VelSP[1] = vel[2] * 60.0;
    ZL8051_VelSP[2] = vel[0] * 60.0;
    ZL8051_VelSP[3] = vel[1] * 60.0;


}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{

	if(huart->Instance == USART3)
	{
		m_gy25_rx_handler(&Gyroscope, huart);
	}

}


void Od_setVel(uint8_t ID,float vel)
{
	TxMsg.StdId = ID << 5 | 0x00D;
	TxMsg.DLC = 8;
	TxMsg.ExtId = 0;
	TxMsg.IDE = CAN_ID_STD;
	TxMsg.RTR = CAN_RTR_DATA;

	memset(CAN_TX_Data,0,sizeof(CAN_TxData));

	memcpy(CAN_TX_Data,&vel,4);

	HAL_CAN_AddTxMessage(&hcan1, &TxMsg, CAN_TX_Data, &CAN_TxMailbox);
}

void od_req_cpr(uint8_t id)
{

	TxMsg.StdId = id << 5 | 0x00A;
	TxMsg.DLC = 00;
	TxMsg.ExtId = 0;
	TxMsg.IDE = CAN_ID_STD;
	TxMsg.RTR = CAN_RTR_REMOTE;

	memset(CAN_TX_Data,0,sizeof(CAN_TxData));

	HAL_CAN_AddTxMessage(&hcan1, &TxMsg, CAN_TX_Data, &CAN_TxMailbox);

}

void od_req_bat(uint8_t id)
{
	TxMsg.StdId = id << 5 | 0x017;
	TxMsg.DLC = 00;
	TxMsg.ExtId = 0;
	TxMsg.IDE = CAN_ID_STD;
	TxMsg.RTR = CAN_RTR_REMOTE;

	memset(CAN_TX_Data,0,sizeof(CAN_TxData));

//	memcpy(CAN_TX_Data,&vel,4);

	HAL_CAN_AddTxMessage(&hcan1, &TxMsg, CAN_TX_Data, &CAN_TxMailbox);
}


int16_t ReScale_enc(int32_t rawData)
{
	int div = rawData / 4095;
	int16_t result;

	if(rawData > 4095)
	{
		result = rawData - (div * 4095);
	}
	else if( rawData < 0)
	{
		result = 4096 + (rawData - (div * 4095));
	}
	else
	{
		result = rawData;
	}

	return result;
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
