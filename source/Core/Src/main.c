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
#include <math.h>

#define TCS34725_ADDRESS          (0x29 << 1) /* I2C address */

#define TCS34725_COMMAND_BIT      (0x80)      /* Command bit */
#define TCS34725_ENABLE           (0x00)      /* Enable register */
#define TCS34725_ENABLE_AEN       (0x02)      /* RGBC Enable */
#define TCS34725_ENABLE_PON       (0x01)      /* Power on */
#define TCS34725_ATIME            (0x01)      /* Integration time */
#define TCS34725_CONTROL          (0x0F)      /* Set the gain level */
#define TCS34725_ID               (0x12)
/* 0x44 = TCS34721/TCS34725, 0x4D = TCS34723/TCS34727 */
#define TCS34725_CDATAL           (0x14)      /* Clear channel data */
#define TCS34725_CDATAH           (0x15)
#define TCS34725_RDATAL           (0x16)      /* Red channel data */
#define TCS34725_RDATAH           (0x17)
#define TCS34725_GDATAL           (0x18)      /* Green channel data */
#define TCS34725_GDATAH           (0x19)
#define TCS34725_BDATAL           (0x1A)      /* Blue channel data */
#define TCS34725_BDATAH           (0x1B)
/* set the correct delay time in void getRawData() for TCS34725_INTEGRATIONTIME */
#define TCS34725_INTEGRATIONTIME_50MS   0xEB  /* 50ms  - 20 cycles */
#define TCS34725_GAIN_4X                0x01  /* 4x gain  */
#define SAMPLE_COUNT 10 // Số lượng mẫu để trung bình
#define GAMMA 2.2      // Giá trị gamma để hiệu chỉnh ánh sáng

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim2;

uint8_t _tcs34725Initialised = 0;
int red, green, blue;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);

void write8 (uint8_t reg, uint32_t value);
uint8_t read8(uint8_t reg);
uint16_t read16(uint8_t reg);
void enable(void);
void disable(void);
void setIntegrationTime(uint8_t it);
void setGain(uint8_t gain);
void tcs3272_init(void);
void getRawData (uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c);
void getRGB(int *R, int *G, int *B);
void setRGB(int R, int G, int B);
void adjustBrightness(int *R, int *G, int *B, float brightnessFactor);
void getSmoothedRGB(int *R, int *G, int *B);
uint8_t applyGammaCorrection(int value);
void correctGamma(int *R, int *G, int *B);
void applyWhiteBalance(int *R, int *G, int *B, uint16_t clear);

/* Writes a register and an 8 bit value over I2C */
void write8 (uint8_t reg, uint32_t value)
{
    uint8_t txBuffer[2];
    txBuffer[0] = (TCS34725_COMMAND_BIT | reg);
    txBuffer[1] = (value & 0xFF);
    HAL_I2C_Master_Transmit(&hi2c1, TCS34725_ADDRESS, txBuffer, 2, 100);
}

/* Reads an 8 bit value over I2C */
uint8_t read8(uint8_t reg)
{
    uint8_t buffer[1];
    buffer[0] = (TCS34725_COMMAND_BIT | reg);
    HAL_I2C_Master_Transmit(&hi2c1, TCS34725_ADDRESS, buffer, 1, 100);
    HAL_I2C_Master_Receive(&hi2c1, TCS34725_ADDRESS, buffer, 1, 100);
    return buffer[0];
}

/* Reads a 16 bit value over I2C */
uint16_t read16(uint8_t reg)
{
    uint16_t ret;
    uint8_t txBuffer[1], rxBuffer[2];
    txBuffer[0] = (TCS34725_COMMAND_BIT | reg);
    HAL_I2C_Master_Transmit(&hi2c1, TCS34725_ADDRESS, txBuffer, 1, 100);
    HAL_I2C_Master_Receive(&hi2c1, TCS34725_ADDRESS, rxBuffer, 2, 100);
    ret = rxBuffer[1];
    ret <<= 8;
    ret |= rxBuffer[0] & 0xFF;
    return ret;
}

void enable(void)
{
    write8(TCS34725_ENABLE, TCS34725_ENABLE_PON);
    HAL_Delay(3);
    write8(TCS34725_ENABLE, TCS34725_ENABLE_PON | TCS34725_ENABLE_AEN);
    HAL_Delay(50);
}

void disable(void)
{
    uint8_t reg = 0;
    reg = read8(TCS34725_ENABLE);
    write8(TCS34725_ENABLE, reg & ~(TCS34725_ENABLE_PON | TCS34725_ENABLE_AEN));
}

void setIntegrationTime(uint8_t itime)  // Set thời gian tích hợp cho cảm biến
{
    if (_tcs34725Initialised == 0) tcs3272_init();
    write8(TCS34725_ATIME, itime);
}

void setGain(uint8_t gain)  // Set độ khuếch đại tín hiệu ánh sáng 4x
{
    if (_tcs34725Initialised == 0) tcs3272_init();
    write8(TCS34725_CONTROL, gain);
}

void tcs3272_init(void)  // Khởi tạo TCS34725
{
    uint8_t readValue = read8(TCS34725_ID);
    if ((readValue != 0x44) && (readValue != 0x10))
    {
        return;
    }
    _tcs34725Initialised = 1;
    setIntegrationTime(TCS34725_INTEGRATIONTIME_50MS);
    setGain(TCS34725_GAIN_4X);
    enable();
}

void getRawData(uint16_t *r, uint16_t *g, uint16_t *b, uint16_t *c)
{
    if (_tcs34725Initialised == 0) tcs3272_init();
    *c = read16(TCS34725_CDATAL);
    *r = read16(TCS34725_RDATAL);
    *g = read16(TCS34725_GDATAL);
    *b = read16(TCS34725_BDATAL);
    HAL_Delay(50);
}

void getRGB(int *R, int *G, int *B)
{
    uint16_t rawRed, rawGreen, rawBlue, rawClear;
    getRawData(&rawRed, &rawGreen, &rawBlue, &rawClear);
    if(rawClear == 0)
    {
        *R = 0;
        *G = 0;
        *B = 0;
    }
    else
    {
        *R = (int)rawRed * 255 / rawClear;
        *G = (int)rawGreen * 255 / rawClear;
        *B = (int)rawBlue * 255 / rawClear;
    }
}

void setRGB(int R, int G, int B)
{
    if (R > 255) R = 255; if (R < 0) R = 0;
    if (G > 255) G = 255; if (G < 0) G = 0;
    if (B > 255) B = 255; if (B < 0) B = 0;

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, R);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, G);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, B);
}

void adjustBrightness(int *R, int *G, int *B, float brightnessFactor)
{
    *R = (int)(*R * brightnessFactor);
    *G = (int)(*G * brightnessFactor);
    *B = (int)(*B * brightnessFactor);

    // Đảm bảo không vượt quá 255
    *R = (*R > 255) ? 255 : *R;
    *G = (*G > 255) ? 255 : *G;
    *B = (*B > 255) ? 255 : *B;
}


/* Hàm hỗ trợ tính trung bình tín hiệu */
void getSmoothedRGB(int *R, int *G, int *B)
{
    uint32_t sumRed = 0, sumGreen = 0, sumBlue = 0;
    uint16_t rawRed, rawGreen, rawBlue, rawClear;

    for (int i = 0; i < SAMPLE_COUNT; i++)
    {
        getRawData(&rawRed, &rawGreen, &rawBlue, &rawClear);

        if (rawClear == 0) continue; // Tránh chia cho 0 nếu giá trị Clear bằng 0

        sumRed += (int)rawRed * 255 / rawClear;
        sumGreen += (int)rawGreen * 255 / rawClear;
        sumBlue += (int)rawBlue * 255 / rawClear;

        HAL_Delay(5); // Giữa các lần đọc để tránh quá nhanh
    }

    *R = sumRed / SAMPLE_COUNT;
    *G = sumGreen / SAMPLE_COUNT;
    *B = sumBlue / SAMPLE_COUNT;
}

/* Hiệu chỉnh gamma */
uint8_t applyGammaCorrection(int value)
{
	double normalized = value / 255.0; // Đưa giá trị về khoảng [0,1]
	    normalized = pow(normalized, GAMMA - 0.5); // Giảm hiệu ứng gamma
	    return (uint8_t)(normalized * 255.0); // Đưa lại về khoảng [0,255]
}

void correctGamma(int *R, int *G, int *B)
{
    *R = applyGammaCorrection(*R);
    *G = applyGammaCorrection(*G);
    *B = applyGammaCorrection(*B);
}

/* Cân bằng trắng */
void applyWhiteBalance(int *R, int *G, int *B, uint16_t clear)
{
    if (clear == 0) return; // Tránh chia cho 0

    *R = (*R * 255) / clear;
    *G = (*G * 255) / clear;
    *B = (*B * 255) / clear;

    // Đảm bảo các giá trị nằm trong khoảng [0, 255]
    *R = (*R > 255) ? 255 : *R;
    *G = (*G > 255) ? 255 : *G;
    *B = (*B > 255) ? 255 : *B;
}

int main(void)
{


  HAL_Init();


  SystemClock_Config();


  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();

  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);

  while (1)
  {
	  uint16_t rawClear;

	  	      /* Đọc và khử nhiễu tín hiệu */
	  	      getSmoothedRGB(&red, &green, &blue);

	  	      /* Lấy giá trị Clear để cân bằng trắng */
	  	      uint16_t rawRed, rawGreen, rawBlue;
	  	      getRawData(&rawRed, &rawGreen, &rawBlue, &rawClear);
	  	      applyWhiteBalance(&red, &green, &blue, rawClear);

	  	      /* Hiệu chỉnh gamma */
	  	      correctGamma(&red, &green, &blue);

	  	      adjustBrightness(&red, &green, &blue, 3.0f); // Tăng độ sáng lên 3.0 lần
	  	      /* Cập nhật LED RGB */
	  	      setRGB(red, green, blue);

	  	      HAL_Delay(100); // Thời gian cập nhật

  }
  /* USER CODE END 3 */
}


void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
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
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 71;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 255;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 128;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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
