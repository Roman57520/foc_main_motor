#include "stm32f4xx_hal.h"
#include <ssd1306.h>
#include "ssd1306_conf.h"
#include "ssd1306_fonts.h"
#pragma once
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim4;
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;
I2C_HandleTypeDef hi2c1;
void setup(void);
void SysTick_Handler(void);
void MX_I2C1_Init(void);
void MX_ADC1_Init(void);
void MX_DMA_Init(void);
void MX_TIM4_PI_Init(void);
void MX_TIM1_Init(void);
void MX_GPIO_Init(void);
void SystemClock_Config(void);


