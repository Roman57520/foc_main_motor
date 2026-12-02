#include "math.h"
#include "stm32f4xx_hal.h"
#include <ssd1306.h>
#include "ssd1306_conf.h"
#include "ssd1306_fonts.h"
#include "INIT.h"
extern int16_t sin_lut[1024];
extern uint16_t raw_adc[10]; 
// В файле stm32f4xx_it.c связываем железо с HAL обработчиками
extern SPI_HandleTypeDef hspi1;


void SysTick_Handler(void) {HAL_IncTick();}
 void MX_I2C1_Init(void) {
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
} 
void MX_TIM1_Init(void) {
    __HAL_RCC_TIM1_CLK_ENABLE();
    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 0;
    htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1; 
    htim1.Init.Period = 1400;
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    HAL_TIM_Base_Init(&htim1);
    
    TIM_MasterConfigTypeDef sMasterConfig = {0};
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig);
    
    TIM_OC_InitTypeDef sConfigOC = {0};
    sConfigOC.OCMode = TIM_OCMODE_PWM1;
    sConfigOC.Pulse = 0;
    sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
    
    HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1);
    HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2);
    HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3);
    
    HAL_NVIC_SetPriority(TIM1_UP_TIM10_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM1_UP_TIM10_IRQn);
}




void MX_SPI1_DMA_Ultra_Init(void) {
    // 1. АППАРАТНОЕ ВКЛЮЧЕНИЕ ТАКТИРОВАНИЯ (Clock Enable)
    __HAL_RCC_DMA2_CLK_ENABLE();   // DMA2 управляет быстрыми периферийными модулями
    __HAL_RCC_SPI1_CLK_ENABLE();   // SPI1 сидит на быстрой шине APB2 (84 МГц)
    __HAL_RCC_GPIOA_CLK_ENABLE();  // Порт А для линий SPI и Chip Select

    // 2. НАСТРОЙКА ГЕОМЕТРИИ ПИНОВ (GPIO Init)
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    // Пины PA5 (SCK), PA6 (MISO), PA7 (MOSI) переводим в режим альтернативной функции SPI1
    GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;          // Альтернативная функция, Push-Pull output
    GPIO_InitStruct.Pull = GPIO_NOPULL;             // Без внутренней подтяжки (MT6835 держит линии сам)
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;// Максимальная крутизна фронтов для частот > 10 МГц
    GPIO_InitStruct.Alternate = GPIO_AF5_SPI1;       // Жестко привязываем к аппаратному блоку SPI1
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    // Пин PA4 настраиваем как обычный цифровой Выход для ручного управления CSN (Chip Select)
    GPIO_InitStruct.Pin = GPIO_PIN_4;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    
    // Исходное состояние: CSN = 1 (Линия деактивирована, датчик молчит)
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);

    // 3. КОНФИГУРАЦИЯ ПОТОКА ПРИЕМА DMA (SPI1_RX)
    // По даташиту STM32F405, SPI1_RX жестко привязан к DMA2, Stream 2, Channel 3
    hdma_spi1_rx.Instance = DMA2_Stream2;
    hdma_spi1_rx.Init.Channel = DMA_CHANNEL_3;
    hdma_spi1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;      // Из регистра SPI в ОЗУ
    hdma_spi1_rx.Init.PeriphInc = DMA_PINC_DISABLE;          // Адрес SPI не меняется (ножка одна)
    hdma_spi1_rx.Init.MemInc = DMA_MINC_ENABLE;              // Адрес ОЗУ сдвигается на +1 байт на каждый шаг
    hdma_spi1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;// Пересылка строго по 1 байту
    hdma_spi1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_spi1_rx.Init.Mode = DMA_NORMAL;                     // Однократный режим (запуск вручную в такте)
    hdma_spi1_rx.Init.Priority = DMA_PRIORITY_VERY_HIGH;     // Максимальный приоритет шины для FOC
    hdma_spi1_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&hdma_spi1_rx);

    // Связываем аппаратный поток DMA с логической структурой SPI
    __HAL_LINKDMA(&hspi1, hdmarx, hdma_spi1_rx);

    // 4. КОНФИГУРАЦИЯ ПОТОКА ПЕРЕДАЧИ DMA (SPI1_TX)
    // По даташиту STM32F405, SPI1_TX жестко привязан к DMA2, Stream 3, Channel 3
    hdma_spi1_tx.Instance = DMA2_Stream3;
    hdma_spi1_tx.Init.Channel = DMA_CHANNEL_3;
    hdma_spi1_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;      // Из ОЗУ в регистр SPI
    hdma_spi1_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_spi1_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_spi1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_spi1_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_spi1_tx.Init.Mode = DMA_NORMAL;
    hdma_spi1_tx.Init.Priority = DMA_PRIORITY_VERY_HIGH;
    hdma_spi1_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&hdma_spi1_tx);

    __HAL_LINKDMA(&hspi1, hdmatx, hdma_spi1_tx);

    // 5. НАСТРОЙКА ФИЗИЧЕСКОГО УРОВНЯ ШИНЫ SPI1
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;               // STM32 сам генерирует такты для датчика
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;      // Полнодуплексный режим (чтение и запись одновременно)
    hspi1.Init.DataSize = SPI_DATASIZE_8BIT;          // Шлем пакеты байтами
    hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;       // CPOL = 1 (в покое тактовая линия в "1")
    hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;            // CPHA = 1 (выборка данных по второму фронту)
    hspi1.Init.NSS = SPI_NSS_SOFT;                    // Программный контроль CSN (управляем пином PA4 вручную)
    
    // Вычисляем скорость: шина APB2 работает на 84 МГц. 
    // Делитель /8 (SPI_BAUDRATEPRESCALER_8) дает частоту шины SPI ровно 10.5 МГц.
    // На этой частоте 3 байта пролетают по проводам за 2.2 микросекунды — идеальный баланс скорости и стабильности.
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16; 
    
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;           // MT6835 требует передачу начиная со старшего бита
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    HAL_SPI_Init(&hspi1);
    // Допиши это в самый конец функции MX_SPI1_DMA_HAL_Init() перед вызовом HAL_SPI_Init


}





void MX_ADC1_Init(void) {
    __HAL_RCC_ADC1_CLK_ENABLE();
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T1_CC1; 
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.ScanConvMode = DISABLE;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    HAL_ADC_Init(&hadc1);
    
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel = ADC_CHANNEL_8; // Твой вход от AS5600 на PA0
    sConfig.Rank = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_28CYCLES; 
    HAL_ADC_ConfigChannel(&hadc1, &sConfig);

}

void MX_DMA_Init(void) {
    __HAL_RCC_DMA2_CLK_ENABLE();
    hdma_adc1.Instance = DMA2_Stream0;
    hdma_adc1.Init.Channel = DMA_CHANNEL_0;
    hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc = DMA_MINC_ENABLE; 
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode = DMA_CIRCULAR; 
    hdma_adc1.Init.Priority = DMA_PRIORITY_HIGH;
    HAL_DMA_Init(&hdma_adc1);
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);
}

void MX_TIM4_PI_Init(void) {
    __HAL_RCC_TIM4_CLK_ENABLE();
    htim4.Instance = TIM4;
    htim4.Init.Prescaler = 84 - 1;
    htim4.Init.Period = 1000 - 1; 
    htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
    HAL_TIM_Base_Init(&htim4);
    HAL_NVIC_SetPriority(TIM4_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM4_IRQn);
}

void MX_GPIO_Init(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    // Твои 3 фазы управления MS8313 (Только верхние пины)
    GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
// PA0 в аналоговый режим для AS5600
    // Пины включения MS8313 (PA12, PA15)
    GPIO_InitStruct.Pin = GPIO_PIN_12 | GPIO_PIN_15;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}
void MX_MOTOR_INIT(void) {
    __HAL_RCC_GPIOB_CLK_ENABLE();
        GPIO_InitTypeDef GPIO_InitStruct = {0};

        GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}
        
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


void setup(void) {
        HAL_Init();
    SystemClock_Config();
//    MX_DMA_Init(); 
    MX_GPIO_Init();
//    MX_ADC1_Init();
    // Генерируем таблицу синуса
//    MX_MOTOR_INIT();
    for (int i = 0; i < 1024; i++) {
        sin_lut[i] = (int16_t)(sinf((float)i * 2.0f * 3.14159265f / 1024.0f) * 32767.0f);
    }
    
    MX_TIM1_Init();
//    MX_TIM4_PI_Init();
    MX_I2C1_Init();
    ssd1306_Init();
    ssd1306_SetCursor(22,20);
    ssd1306_WriteString("READY", Font_16x26, White);

    ssd1306_UpdateScreen();
MX_SPI1_DMA_Ultra_Init();

       // Включаем драйвер MS8313 (PA12 = nRESET/nSLEEP, PA15 = EN)    


}

 