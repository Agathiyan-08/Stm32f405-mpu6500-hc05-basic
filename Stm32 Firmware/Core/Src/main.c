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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>    // Required for sprintf
#include <string.h>   // Required for memcpy and string handling
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// Data structure for IMU data
typedef struct {
    int16_t Accel_X;
    int16_t Accel_Y;
    int16_t Accel_Z;
    int16_t Temp;
    int16_t Gyro_X;
    int16_t Gyro_Y;
    int16_t Gyro_Z;
} MPU_Data_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// MPU-6500 Register Definitions
#define MPU6500_WHO_AM_I        0x75
#define MPU6500_PWR_MGMT_1      0x6B
#define MPU6500_ACCEL_XOUT_H    0x3B
#define MPU6500_SAMPLE_RATE_DIV 0x19
#define MPU6500_CONFIG          0x1A
#define MPU6500_GYRO_CONFIG     0x1B
#define MPU6500_ACCEL_CONFIG    0x1C
#define MPU6500_INT_PIN_CFG     0x37
#define MPU6500_INT_ENABLE      0x38

// SPI Command definitions
#define READ_FLAG               0x80

// HC-05 Definitions
#define HC05_RX_BUFFER_SIZE     1

// MPU-6500 expected ID
#define MPU6500_DEVICE_ID       0x70
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
// MPU-6500 Variables
uint8_t mpu_tx_buffer[15]; // Max command (1) + data (14)
uint8_t mpu_rx_buffer[15]; // Buffer for received data

MPU_Data_t mpu_data;

// HC-05 Variables
uint8_t hc05_rx_data[HC05_RX_BUFFER_SIZE];
uint8_t tx_enable_flag = 0; // 0: Stop sending MPU data, 1: Start sending MPU data
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */
void MPU_Write_Register(uint8_t reg, uint8_t data);
void MPU_Read_Registers(uint8_t reg, uint8_t *data_buffer, uint16_t length);
void MPU_Initialize(void);
void MPU_Parse_Data(void);
void MPU_Transmit_Bluetooth(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/**
  * @brief  Writes a single byte to an MPU-6500 register via SPI.
  */
void MPU_Write_Register(uint8_t reg, uint8_t data)
{
    // Write command: MSB (bit 7) must be 0 for writing
    mpu_tx_buffer[0] = reg & (~READ_FLAG);
    mpu_tx_buffer[1] = data;

    // CS LOW to start transmission
    HAL_GPIO_WritePin(MPU_CS_GPIO_Port, MPU_CS_Pin, GPIO_PIN_RESET);
    // Transmit register address (1 byte) + data (1 byte)
    HAL_SPI_Transmit(&hspi1, mpu_tx_buffer, 2, 100);
    // CS HIGH to end transmission
    HAL_GPIO_WritePin(MPU_CS_GPIO_Port, MPU_CS_Pin, GPIO_PIN_SET);
}

/**
  * @brief  Reads multiple bytes from MPU-6500 registers via SPI.
  */
void MPU_Read_Registers(uint8_t reg, uint8_t *data_buffer, uint16_t length)
{
    // Read command: MSB (bit 7) must be 1 for reading
    mpu_tx_buffer[0] = reg | READ_FLAG;

    // The transfer size is the register address (1 byte) + the data length
    uint16_t transfer_size = length + 1;

    // CS LOW to start transmission
    HAL_GPIO_WritePin(MPU_CS_GPIO_Port, MPU_CS_Pin, GPIO_PIN_RESET);
    // Transmit register address (1 byte) and simultaneously receive data
    HAL_SPI_TransmitReceive(&hspi1, mpu_tx_buffer, mpu_rx_buffer, transfer_size, 100);
    // CS HIGH to end transmission
    HAL_GPIO_WritePin(MPU_CS_GPIO_Port, MPU_CS_Pin, GPIO_PIN_SET);

    // Copy received data (excluding the dummy byte/status byte at index 0)
    memcpy(data_buffer, &mpu_rx_buffer[1], length);
}

/**
  * @brief  Initializes the MPU-6500 sensor.
  */
void MPU_Initialize(void)
{
    uint8_t who_am_i[1];

    // 1. Reset device
    MPU_Write_Register(MPU6500_PWR_MGMT_1, 0x80); // Set DEVICE_RESET bit
    HAL_Delay(100);

    // 2. Wake up the MPU-6500 (Write 0x01 to PWR_MGMT_1 register: PLL clock source)
    MPU_Write_Register(MPU6500_PWR_MGMT_1, 0x01);
    HAL_Delay(100);

    // 3. Set Sample Rate Divider for 50Hz (1000 / (1 + 19) = 50Hz)
    MPU_Write_Register(MPU6500_SAMPLE_RATE_DIV, 0x13); // 19 decimal = 0x13 hex

    // 4. Configure Configuration Register (DLPF)
    MPU_Write_Register(MPU6500_CONFIG, 0x03); // DLPF_CFG = 3 (41Hz Accel, 42Hz Gyro)

    // 5. Configure Gyroscope (set FSR to +/- 2000 deg/s)
    MPU_Write_Register(MPU6500_GYRO_CONFIG, 0x18); // Bits 4:3 = 11 (2000dps)

    // 6. Configure Accelerometer (set FSR to +/- 8g)
    MPU_Write_Register(MPU6500_ACCEL_CONFIG, 0x10); // Bits 4:3 = 10 (8g)

    // *** NEW: Explicitly Configure and Enable Interrupts ***
    // Set INT pin to pulse high (Bit 5 = 0, Bit 4 = 0), clears on read of data registers (Bit 2 = 1)
    // Using default Active HIGH (not inverted)
    MPU_Write_Register(MPU6500_INT_PIN_CFG, 0x10); // LATCH_INT_EN=1, INT_RD_CLEAR=1
    // Enable Data Ready Interrupt (Bit 0 of INT_ENABLE register)
    MPU_Write_Register(MPU6500_INT_ENABLE, 0x01);

    // 7. Verify WHO_AM_I register
    MPU_Read_Registers(MPU6500_WHO_AM_I, who_am_i, 1);

    if (who_am_i[0] == MPU6500_DEVICE_ID)
    {
        // Indicate success
        HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_SET);
        HAL_Delay(500);
        HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_RESET);
    }
    else
    {
        // Indicate failure (fast LED blink)
        for (int i = 0; i < 5; i++) {
            HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_SET);
            HAL_Delay(50);
            HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_RESET);
            HAL_Delay(50);
        }
    }

    // Add a delay to let the HC-05 settle before starting the first receive call
    HAL_Delay(500);

    // Start UART Reception in Interrupt Mode for HC-05 (to receive commands)
    HAL_UART_Receive_IT(&huart3, hc05_rx_data, HC05_RX_BUFFER_SIZE);
}

/**
  * @brief  Reads raw data from MPU-6500 and converts it into the MPU_Data_t structure.
  */
void MPU_Parse_Data(void)
{
    uint8_t raw_data[14];
    // Read 14 bytes starting from ACCEL_XOUT_H (0x3B)
    MPU_Read_Registers(MPU6500_ACCEL_XOUT_H, raw_data, 14);

    // Combine High and Low bytes (Big-Endian format)
    mpu_data.Accel_X = (int16_t)((raw_data[0] << 8) | raw_data[1]);
    mpu_data.Accel_Y = (int16_t)((raw_data[2] << 8) | raw_data[3]);
    mpu_data.Accel_Z = (int16_t)((raw_data[4] << 8) | raw_data[5]);
    // Temperature: raw_data[6] and raw_data[7]
    mpu_data.Gyro_X  = (int16_t)((raw_data[8] << 8) | raw_data[9]);
    mpu_data.Gyro_Y  = (int16_t)((raw_data[10] << 8) | raw_data[11]);
    mpu_data.Gyro_Z  = (int16_t)((raw_data[12] << 8) | raw_data[13]);
}

/**
  * @brief  Formats and transmits MPU data via HC-05 (USART3).
  */
void MPU_Transmit_Bluetooth(void)
{
    char tx_buffer[128];
    int len;

    // Format the data into a readable string (e.g., CSV format)
    len = sprintf(tx_buffer, "A:%d,%d,%d | G:%d,%d,%d\r\n",
                  mpu_data.Accel_X, mpu_data.Accel_Y, mpu_data.Accel_Z,
                  mpu_data.Gyro_X, mpu_data.Gyro_Y, mpu_data.Gyro_Z);

    // Transmit data via HC-05 (USART3)
    HAL_UART_Transmit(&huart3, (uint8_t*)tx_buffer, len, 100);
}

// -------------------------------------------------------------
// INTERRUPT CALLBACKS
// -------------------------------------------------------------

/**
  * @brief  EXTI line detection callback (for MPU-6500 Data Ready).
  * This is called when the MPU_INT_Pin (PA0) signals new data.
  */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    // Check if the interrupt came from PA0 (MPU_INT_Pin)
    if (GPIO_Pin == MPU_INT_Pin)
    {
        if (tx_enable_flag == 1) // Only transmit if flag is set by 'S' command
        {
            MPU_Parse_Data();
            MPU_Transmit_Bluetooth();
        }

        // Clearing the interrupt occurs automatically by reading the sensor registers
        // (due to the MPU_Write_Register(MPU6500_INT_PIN_CFG, 0x10) setting)
    }
}

/**
  * @brief  UART reception complete callback (for HC-05 commands).
  */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART3)
    {
        if (hc05_rx_data[0] == 'S') // Send 'S' to START data stream
        {
            tx_enable_flag = 1;
            HAL_UART_Transmit(&huart3, (uint8_t*)"STREAM ON\r\n", 11, 100);
        }
        else if (hc05_rx_data[0] == 'E') // Send 'E' to END data stream
        {
            tx_enable_flag = 0;
            HAL_UART_Transmit(&huart3, (uint8_t*)"STREAM OFF\r\n", 12, 100);
        }
        // LED control logic for '1' and '0'
        else if (hc05_rx_data[0] == '1')
        {
            HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_SET);
        }
        else if (hc05_rx_data[0] == '0')
        {
            HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_RESET);
        }

        // Restart reception to wait for the next command
        HAL_UART_Receive_IT(&huart3, hc05_rx_data, HC05_RX_BUFFER_SIZE);
    }
}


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
  MX_SPI1_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

  // Initialize MPU-6500 and start HC-05 listener
  MPU_Initialize();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

	      HAL_Delay(50);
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
  RCC_OscInitStruct.PLL.PLLM = 10;
  RCC_OscInitStruct.PLL.PLLN = 50;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(MPU_CS_GPIO_Port, MPU_CS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(STATUS_LED_GPIO_Port, STATUS_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : MPU_INT_Pin */
  GPIO_InitStruct.Pin = MPU_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(MPU_INT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : MPU_CS_Pin */
  GPIO_InitStruct.Pin = MPU_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(MPU_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : STATUS_LED_Pin */
  GPIO_InitStruct.Pin = STATUS_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(STATUS_LED_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
