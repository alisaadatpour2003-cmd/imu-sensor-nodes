/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "ICM_20948.h"
#include "math.h"

#ifndef IMU_CAN_ID
#define IMU_CAN_ID 0x05u
#endif
#include "stm32g4xx_hal.h"  // STM32 HAL for STM32F4 (adjust for your MCU)


/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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
FDCAN_HandleTypeDef hfdcan1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;

/* USER CODE BEGIN PV */
FDCAN_FilterTypeDef sFilterConfig;
FDCAN_TxHeaderTypeDef TxHeader;
FDCAN_RxHeaderTypeDef RxHeader;
/* USER CODE END PV */
uint8_t TxData1[8] = {1,2,3,4,5,6,7,8};
uint8_t TxData2[8] = {1,2,3,4,5,6,7,8};


bool success;
uint8_t IMUdata[8];
double q0, q1, q2, q3;
float roll, pitch, yaw;
float ax, ay, az;
float gx, gy, gz;
float mx, my, mz;

int flag = 0;

int sign_ax=0;
int sign_ay=0;
int sign_az=0;

int sign_gx=0;
int sign_gy=0;
int sign_gz=0;

int sign_g=0;
int sign_a=0;


//ICM20948 data variables


float gyro[3] = {0};
float acc[3] = {0};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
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
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN1_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
     TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
     TxHeader.FDFormat = FDCAN_FD_CAN;
     TxHeader.IdType = FDCAN_STANDARD_ID;
     TxHeader.Identifier = IMU_CAN_ID;
     TxHeader.MessageMarker = 0;
     TxHeader.TxFrameType = FDCAN_DATA_FRAME;
     TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;



     if(HAL_FDCAN_Start(&hfdcan1) != HAL_OK){

     	Error_Handler();

     }

     HAL_Delay(100);
     ///////////////////////////////////////////////////////
    ICM_20948_I2C myICM;

        bool initialized = false;
        while (!initialized)
         {
           myICM.begin();

           if (myICM.status != ICM_20948_Stat_Ok)
           {
             HAL_Delay(50);
           }
           else
           {
             initialized = true;
           }
         }
        // Initialize the digital motion processor
        	    myICM.lowPower( false );

        	    ICM_20948_smplrt_t mySmplrt;
        	    mySmplrt.g = 1; // if 4=225Hz
        	    mySmplrt.a = 1; // if 4=225Hz
        	    myICM.setSampleMode((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), ICM_20948_Sample_Mode_Continuous);
        	    myICM.setSampleRate((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), mySmplrt);

        	    ICM_20948_dlpcfg_t myDLPcfg;
        	    myDLPcfg.a = acc_d473bw_n499bw;
        	    myDLPcfg.g = gyr_d361bw4_n376bw5;
        	    myICM.setDLPFcfg( (ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), myDLPcfg );
        	    myICM.enableDLPF((ICM_20948_Internal_Acc | ICM_20948_Internal_Gyr), true);
        	    FDCAN_ProtocolStatusTypeDef ProtocolStatus;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
	  if (HAL_FDCAN_GetProtocolStatus(&hfdcan1, &ProtocolStatus) == HAL_OK)
	  {
	    // Now check the BusOff field of the populated structure
	    if (ProtocolStatus.BusOff == 1)
	    {
	      // Bus-Off state is detected!
	      // Perform the manual recovery sequence.
	      HAL_FDCAN_Stop(&hfdcan1);
	      HAL_FDCAN_Start(&hfdcan1);

	      // IMPORTANT: You might need to re-activate notifications if you use them
	      // HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_BUS_OFF, 0);
	    }
	  }

		  if(myICM.dataReady())
			  		  {
			  			  ICM_20948_AGMT_t data;
			  		  	  data=myICM.getAGMT();
			  		  //////////////////////////acc
			  		  	  ax=((float)data.acc.axes.x);
			  		  	  if(ax<0){
			  		  		  sign_ax=1;
			  		  		  ax=-1*ax;
			  		  	  }else{
			  		  		  sign_ax=0;
			  		  	  }

			  		  	  ay=((float)data.acc.axes.y);
			  		  	  if(ay<0){
			  		  		  sign_ay=2;
			  		  		  ay=-1*ay;
			  		  	  }else{
			  		  		  sign_ay=0;
			  		  	  }

			  		  	  az=((float)data.acc.axes.z);
			  		  	  if(az<0){
			  		  		  sign_az=4;
			  		  		  az=-1*az;
			  		  	  }else{
			  		  		  sign_az=0;
			  		  	  }
			  		  ////////////////////////////gyro
			  		  	  gx=((float)data.gyr.axes.x);
			  		  	  if(gx<0){
			  		  		  sign_gx=1;
			  		  		  gx=-1*gx;
			  		  	  }else{
			  		  		  sign_gx=0;
			  		  	  }

			  		  	  gy=((float)data.gyr.axes.y);
			  		  	  if(gy<0){
			  		  		  sign_gy=2;
			  		  		  gy=-1*gy;
			  		  	  }else{
			  		  		  sign_gy=0;
			  		  	  }

			  		  	  gz=((float)data.gyr.axes.z);
			  		  	  if(gz<0){
			  		  		  sign_gz=4;
			  		  		  gz=-1*gz;
			  		  	  }else{
			  		  		  sign_gz=0;
			  		  	  }
			  		  	  sign_g=sign_gz+sign_gy+sign_gx;
			  		  	  sign_a=sign_ax+sign_ay + sign_az;
  		  //////////////////////////////////////////////////// send code block
  		  	  IMUdata[0] = ((int)ax >> 8) & 0xFF;
  		  	  IMUdata[1] = (int)ax & 0xFF;
  		  	  IMUdata[2] = ((int)ay >> 8) & 0xFF;
  		  	  IMUdata[3] = (int)ay & 0xFF;
  		  	  IMUdata[4] = ((int)az >> 8) & 0xFF;
  		  	  IMUdata[5] = (int)az & 0xFF;
  		  	  IMUdata[6] = (int)sign_a & 0xFF;
  		  	  IMUdata[7] = 0;
  		     TxHeader.DataLength = FDCAN_DLC_BYTES_8;
  			  if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, IMUdata) != HAL_OK) {
  			       // Error_Handler();
  			      }


  		  	  IMUdata[0] = ((int)gx >> 8) & 0xFF;
  		  	  IMUdata[1] = (int)gx & 0xFF;
  		  	  IMUdata[2] = ((int)gy >> 8) & 0xFF;
  		  	  IMUdata[3] = (int)gy & 0xFF;
  		  	  IMUdata[4] = ((int)gz >> 8) & 0xFF;
  		  	  IMUdata[5] = (int)gz & 0xFF;
  		  	  IMUdata[6] = (int)sign_g & 0xFF;
  		     TxHeader.DataLength = FDCAN_DLC_BYTES_7;
  		     if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, IMUdata) != HAL_OK) {
  		    			      //  Error_Handler();
  		    			      }
			  		  }

		  HAL_Delay(5);
	    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 9;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 2;
  hfdcan1.Init.NominalSyncJumpWidth = 2;
  hfdcan1.Init.NominalTimeSeg1 = 12;
  hfdcan1.Init.NominalTimeSeg2 = 5;
  hfdcan1.Init.DataPrescaler = 8;
  hfdcan1.Init.DataSyncJumpWidth = 2;
  hfdcan1.Init.DataTimeSeg1 = 10;
  hfdcan1.Init.DataTimeSeg2 = 2;
  hfdcan1.Init.StdFiltersNbr = 0;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00301739;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_DISABLE;
  sSlaveConfig.InputTrigger = TIM_TS_ITR0;
  if (HAL_TIM_SlaveConfigSynchro(&htim1, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
HAL_StatusTypeDef I2C_write(uint8_t slave_addr, uint8_t reg_addr,
    uint8_t length, uint8_t *data) {
  return HAL_I2C_Mem_Write(&hi2c1, slave_addr << 1, reg_addr,
  I2C_MEMADD_SIZE_8BIT, data, length, 10);
}

HAL_StatusTypeDef I2C_read(uint8_t slave_addr, uint8_t reg_addr, uint8_t length,
    uint8_t *data) {
  return HAL_I2C_Mem_Read(&hi2c1, slave_addr << 1, reg_addr,
  I2C_MEMADD_SIZE_8BIT, data, length, 10);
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
