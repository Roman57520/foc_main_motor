#include "stm32f4xx_hal.h"
#include <ssd1306.h>
#include <stdio.h>
#include "ssd1306_conf.h"
#include "ssd1306_fonts.h"
void SysTick_Handler(void) {HAL_IncTick();}

/* uint32_t analog_DEG_buffer[1]; 
    void MotorHall_Init (void) {
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();
    GPIO_InitTypeDef GPIO_InitStruct ={0};
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    hdma_adc1.Instance = DMA2_Stream0;
    hdma_adc1.Init.Channel = DMA_CHANNEL_0;
    hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    hdma_adc1.Init.Mode = DMA_CIRCULAR;
    hdma_adc1.Init.Priority = DMA_PRIORITY_MEDIUM;
    hdma_adc1.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&hdma_adc1);
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCKPRESCALER_PCLK_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.ContinuousConvMode = ENABLE;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
    HAL_ADC_Init(&hadc1);
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = ADC_CHANNEL_8;
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_56CYCLES;
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);
}*/

/* void MX_I2C1_Init(void) {
    __HAL_RCC_I2C1_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7; //PB6-SCL PB7-SDA
    GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;       
    GPIO_InitStruct.Pull = GPIO_PULLUP;          
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;   
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = 400000;              
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = 0;
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
    HAL_I2C_Init(&hi2c1);
} */

void SystemClock_Config(void) {
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 8;
    RCC_OscInitStruct.PLL.PLLN = 336;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 7;
    HAL_RCC_OscConfig(&RCC_OscInitStruct);
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
    HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5);
}

#define PWM_PERIOD 2800       // Частота ШИМ мотора ~30 кГц
#define BEMF_THRESHOLD 2048   // 1.65В (середина от 3.3В) для 12-битного АЦП
volatile uint32_t ramp_counter = 0; // Счетчик шагов для линейного разгона

typedef enum {
    MOTOR_STOP = 0,
    MOTOR_ALIGN,
    MOTOR_OPEN_LOOP,
    MOTOR_CLOSED_LOOP
} MotorState_t;

// Глобальные переменные управления
volatile MotorState_t motor_state = MOTOR_STOP;
volatile uint8_t bldc_step = 1;        // Текущий шаг (1...6)
volatile uint16_t motor_gas = 400;     // Скважность ШИМ (газ)
volatile uint32_t startup_delay = 4000; // Стартовая задержка между шагами в Open-Loop

// Хэндлы периферии
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;
ADC_HandleTypeDef hadc1;

// Прототипы функций
void MX_GPIO_Init(void);
void MX_TIM1_Init(void);
void MX_TIM3_Init(void);
void MX_ADC1_Init(void);
void BLDC_Switch_Step(uint8_t step, uint16_t power);
void Start_BLDC(void);
void TIM3_IRQHandler(void) {
    HAL_TIM_IRQHandler(&htim3); // Эта функция HAL сама очистит флаги и вызовет твой коллбэк
}

// ==========================================
// 1. ТАБЛИЦА КОММУТАЦИИ 6 ШАГОВ (МЕАНДР)
// ==========================================
void BLDC_Switch_Step(uint8_t step, uint16_t power) {
    switch(step) {
        case 1: // A = HIGH (ШИМ), B = LOW, C = Hi-Z (Слушаем фазу C на пине PA2)
            TIM1->CCR1 = power; TIM1->CCR2 = 0;
            TIM1->CCER &= ~(TIM_CCER_CC3E | TIM_CCER_CC3NE); // Вырубаем фазу С полностью
            TIM1->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC2E);   // Включаем фазы А и B
            break;
        case 2: // A = HIGH (ШИМ), B = Hi-Z, C = LOW (Слушаем фазу B на пине PA1)
            TIM1->CCR1 = power; TIM1->CCR3 = 0;
            TIM1->CCER &= ~(TIM_CCER_CC2E | TIM_CCER_CC2NE); // Вырубаем фазу B
            TIM1->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC3E);   // Включаем фазы А и C
            break;
        case 3: // A = Hi-Z, B = HIGH (ШИМ), C = LOW (Слушаем фазу A на пине PA0)
            TIM1->CCR2 = power; TIM1->CCR3 = 0;
            TIM1->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC1NE); // Вырубаем фазу A
            TIM1->CCER |= (TIM_CCER_CC2E | TIM_CCER_CC3E);
            break;
        case 4: // A = LOW, B = HIGH (ШИМ), C = Hi-Z (Слушаем фазу C на пине PA2)
            TIM1->CCR1 = 0; TIM1->CCR2 = power;
            TIM1->CCER &= ~(TIM_CCER_CC3E | TIM_CCER_CC3NE);
            TIM1->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC2E);
            break;
        case 5: // A = LOW, B = Hi-Z, C = HIGH (ШИМ) (Слушаем фазу B на пине PA1)
            TIM1->CCR1 = 0; TIM1->CCR3 = power;
            TIM1->CCER &= ~(TIM_CCER_CC2E | TIM_CCER_CC2NE);
            TIM1->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC3E);
            break;
        case 6: // A = Hi-Z, B = LOW, C = HIGH (ШИМ) (Слушаем фазу A на пине PA0)
            TIM1->CCR2 = 0; TIM1->CCR3 = power;
            TIM1->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC1NE);
            TIM1->CCER |= (TIM_CCER_CC2E | TIM_CCER_CC3E);
            break;
    }
}

// ==========================================
// 2. АЛГОРИТМ ЗАПУСКА С НУЛЯ (МЕНЕДЖЕР)
// ==========================================
void Start_BLDC(void) {
  ramp_counter = 0; // Сбрасываем линейный счетчик в ноль перед каждым пуском
  // Шаг А: Выравнивание ротора (Alignment)
    motor_state = MOTOR_ALIGN;
    bldc_step = 1;
    BLDC_Switch_Step(bldc_step, 400); // Даем 15% тока на фиксацию ротора
    HAL_Delay(200);                   // Ждем 100 мс, пока диск HDD успокоится в нуле
    
    // Шаг Б: Запуск разомкнутого разгона (Open-Loop)
    motor_state = MOTOR_OPEN_LOOP;
    startup_delay = 10400;             // Начальный длинный шаг (медленно)
    motor_gas = 570;                  // Газ для уверенного разгона
    
    __HAL_TIM_SET_AUTORELOAD(&htim3, startup_delay);
    HAL_TIM_Base_Start_IT(&htim3);    // Стартуем слепой таймер шагов
}

// ==========================================
// 3. ОБРАБОТЧИК ПРЕРЫВАНИЯ СЛЕПОГО РАЗГОНА И КОММУТАЦИИ (TIM3)
// ==========================================
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM3) {
        
        if (motor_state == MOTOR_OPEN_LOOP) {
            // Вслепую переключаем шаги по кольцу
            bldc_step++;
            if (bldc_step > 6) bldc_step = 1;
            BLDC_Switch_Step(bldc_step, motor_gas);
                ramp_counter++;
                uint32_t decrement = ramp_counter / 0.4; 
    if (decrement == 0) decrement = 1;
            // Увеличиваем частоту вращения: урезаем задержку на 5% каждый шаг
                if (startup_delay > decrement) {
        startup_delay -= decrement; // ЛИНЕЙНО вычитаем задержку
    }
    motor_gas = 540 + (2150000 / startup_delay) - 250; 
 if (startup_delay < 4000) { 
  //          motor_gas = 650;                  // Газ для уверенного разгона
    }
     if (startup_delay < 2660) { 
    
    startup_delay = 2660;
  //      motor_gas = 710;                  // Газ для уверенного разгона
     } 
               __HAL_TIM_SET_AUTORELOAD(&htim3, startup_delay);
            
            // Если диск раскрутился (время шага упало ниже безопасного порога)
      /*      if (startup_delay <= 2650) {
                HAL_TIM_Base_Stop_IT(&htim3); // Выключаем "слепой" таймер
                motor_state = MOTOR_CLOSED_LOOP; // Переходим на зрячий режим по БЭДС
                HAL_ADC_Start_IT(&hadc1);        // Активируем прерывания АЦП
            } */
        }
        else if (motor_state == MOTOR_CLOSED_LOOP) {
            // Этот блок сработает, когда оттикает таймер сдвига фазы (30 градусов)
            HAL_TIM_Base_Stop_IT(&htim3); 
                    motor_gas = 720;                  // Газ для уверенного разгона

            bldc_step++;
            if (bldc_step > 6) bldc_step = 1;
            BLDC_Switch_Step(bldc_step, motor_gas);
            HAL_ADC_Start_IT(&hadc1); 
        }
    }
}

// ==========================================
// 4. СЕРДЦЕ СИСТЕМЫ: ОПРОС БЭДС НА ОТКЛЮЧЕННОЙ ФАЗЕ (ADC1)
// ==========================================
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc) {
    if (motor_state != MOTOR_CLOSED_LOOP) return; 
    motor_gas = 710; 
    // Сбрасываем длину последовательности регулярных каналов в 1 замер (L = 0)
    ADC1->SQR1 &= ~ADC_SQR1_L; 

    // Сначала полностью очищаем биты первого шага регулярной последовательности (SQ1) в SQR3
    ADC1->SQR3 &= ~ADC_SQR3_SQ1; 

    // Выбираем, какой канал читать БЭДС в зависимости от текущего шага
    if (bldc_step == 3 || bldc_step == 6) {
        // На шагах 3 и 6 отключена фаза A (пин PA0 -> Канал АЦП 0)
        // Записываем номер канала 0 в поле SQ1 (очистка уже сделана выше, так что это просто 0)
        ADC1->SQR3 |= (0 << ADC_SQR3_SQ1_Pos); 
    } 
    else if (bldc_step == 2 || bldc_step == 5) {
        // На шагах 2 и 5 отключена фаза B (пин PA1 -> Канал АЦП 1)
        ADC1->SQR3 |= (1 << ADC_SQR3_SQ1_Pos); 
    } 
    else {
        // На шагах 1 и 4 отключена фаза C (пин PA2 -> Канал АЦП 2)
        ADC1->SQR3 |= (2 << ADC_SQR3_SQ1_Pos); 
    }
    
    // Запускаем быстрое одиночное чтение выбранного канала
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, 1);
    uint32_t adc_val = HAL_ADC_GetValue(&hadc1);

    // ... дальше идет твой неизмененный код проверки zero_cross и запуска TIM3 ...


    uint8_t zero_cross = 0;
    // На нечетных шагах БЭДС летит сверху вниз, на четных — снизу вверх
    if (bldc_step == 1 || bldc_step == 3 || bldc_step == 5) {
        if (adc_val < BEMF_THRESHOLD) zero_cross = 1;
    } else {
        if (adc_val > BEMF_THRESHOLD) zero_cross = 1;
    }

    // Если поймали пересечение виртуального нуля (Zero Crossing)
    if (zero_cross) {
        // Простейшая аппаратная задержка коммутации:
        // Стреляем таймером задержки TIM3 на фиксированное короткое время,
        // которое экспериментально гарантирует сдвиг поля вперед (около 200-300 мкс)
        __HAL_TIM_SET_AUTORELOAD(&htim3, 1320); 
        __HAL_TIM_SET_COUNTER(&htim3, 0);
        HAL_TIM_Base_Start_IT(&htim3); // По истечении 250 тиков сработает TIM3 и переключит шаг
    }
}

// ==========================================
// 5. НАСТРОЙКА ЖЕЛЕЗА MCU (РУЧНАЯ ИНИЦИАЛИЗАЦИЯ)
// ==========================================
int main(void) {
    HAL_Init();
    SystemClock_Config(); // Разгон ядра на 168 МГц
    
    MX_GPIO_Init();
    MX_TIM1_Init(); // Силовой ШИМ
    MX_TIM3_Init(); // Таймер шагов
    MX_ADC1_Init(); // Быстрый АЦП БЭДС
    
    // Включаем силовую плату драйвера (nRESET=1, nSLEEP=1, EN=1)
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12 | GPIO_PIN_15, GPIO_PIN_SET);
    
    // Запускаем таймер TIM1 (все 3 канала в режиме ШИМ)
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    
    Start_BLDC(); // Начинаем запуск мотора от HDD!

    while (1) {
        // Основной бесконечный цикл робота свободен! 
        // Сюда можно засунуть ПИД-регулятор линии или другие задачи.
    }
}

// Ручная конфигурация таймера TIM1 (3 фазы ШИМ)
void MX_TIM1_Init(void) {
    __HAL_RCC_TIM1_CLK_ENABLE();
    
    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 0;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = PWM_PERIOD; // 2800 дает ~60кГц при обычном UP-режиме
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    HAL_TIM_Base_Init(&htim1);
    
    TIM_OC_InitTypeDef sConfigOC = {0};
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
    
    HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1);
    HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2);
    HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3);
}

// Настройка таймера задержек TIM3 (тикает с частотой 1 МГц, 1 тик = 1 микросекунда)
void MX_TIM3_Init(void) {
    __HAL_RCC_TIM3_CLK_ENABLE();
    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 84 - 1; // Делим тактовую частоту шины (84 МГц) на 84
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 1000;
    HAL_TIM_Base_Init(&htim3);
    
    HAL_NVIC_SetPriority(TIM3_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM3_IRQn);
}

// Настройка быстрого АЦП
void MX_ADC1_Init(void) {
    __HAL_RCC_ADC1_CLK_ENABLE();
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    HAL_ADC_Init(&hadc1);
}

// Настройка пинов (PA8,9,10 как выходы ШИМ TIM1, PA0,1,2 как входы АЦП)
void MX_GPIO_Init(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    // Пины ШИМ мотора
    GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    
    // Пины управления драйвером (EN, nRESET, nSLEEP на PA3, PA4, PA5)

GPIO_InitStruct.Pin = GPIO_PIN_12 | GPIO_PIN_15;
GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
GPIO_InitStruct.Pull = GPIO_NOPULL;
HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}