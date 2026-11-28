#include "stm32f4xx_hal.h"
#include "arm_math.h" // Для быстрой функции arm_sin_f32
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

#define PWM_CENTER 1400.0f // Середина твоего ШИМ (при ARR = 2800)

// Массив, куда DMA складывает замеры АЦП. 
// Пусть под индексом 0 лежит энкодер AS5600, а дальше — датчики линии.
volatile uint32_t adc_buffer[1]; 

volatile float current_gas = 0.0f; // Амплитуда напряжения (Uq), твой "газ" от ПИД линии
volatile int32_t zero_offset = 0;   // Смещение между нулем датчика и нулем магнитов мотора
int main(void) {
    HAL_Init();
    SystemClock_Config(); // Твой разгон на 168 МГц
    
    // Инициализация твоих TIM1, ADC1, DMA, GPIO...
    MX_GPIO_Init();
    MX_TIM1_Init();
    MX_ADC1_Init();
    
    // Включаем драйвер MS8313 (EN = 1, nRESET = 1, nSLEEP = 1)
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12 | GPIO_PIN_15, GPIO_PIN_SET);
    HAL_Delay(10); // Даем проснуться
    
    // Запускаем АЦП + DMA, чтобы буфер adc_buffer начал заполняться в фоне
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buffer, 9);
    HAL_Delay(10);

    // --- ФАЗА ВЫРАВНИВАНИЯ (Калибровка нуля) ---
    // Подаем постоянное напряжение только на фазу А. Фазы B и C прижаты к нулю.
    TIM1->CCR1 = 500; // Около 18% мощности, чтобы сдвинуть диск/колесо
    TIM1->CCR2 = 0;
    TIM1->CCR3 = 0;
    
    // Включаем генерацию ШИМ
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    
    HAL_Delay(300); // Полсекунды ждем, пока ротор зафиксируется напротив фазы А

    // Фиксируем «механический ноль». Считываем текущее значение AS5600 из памяти
    zero_offset = adc_buffer[0]; 

    // Сбрасываем калибровочное напряжение в ноль
    TIM1->CCR1 = 0; 
    
    // Включаем Будильник (Прерывание таймера TIM1) — робот готов ехать!
    HAL_TIM_Base_Start_IT(&htim1);

    while (1) {
        // Здесь будет крутиться твой олимпийский ПИД линии
        // Он будет менять переменную current_gas от 0.0 до 0.4
    }
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM1) {
        
        // 1. Читаем механический угол (0...4095) из DMA-буфера энкодера
        uint32_t raw_angle = adc_buffer[0]; 

        // 2. Вычитаем калибровочное смещение
        int32_t mech_angle = (int32_t)raw_angle - zero_offset;
        if (mech_angle < 0) mech_angle += 4096; // Коррекция перехода через ноль

        // 3. Переводим механический угол (0..4095) в радианы (0..2*PI)
        // Магическое число — это (2 * PI) / 4095
        float mech_angle_rad = (float)mech_angle * 0.001534355f;

        // 4. Находим ЭЛЕКТРИЧЕСКИЙ угол ротора (умножаем на пары полюсов мотора, например, 7)
        float ele_angle_rotor = mech_angle_rad * 7.0f;

        // 5. ПРАВИЛО ВЕКТОРА FOC: поле статора обязано опережать магниты ротора строго на 90° (PI / 2)
        // 1.570796f — это радианное выражение 90 градусов
        float ele_angle_stator = ele_angle_rotor + 1.570796f; 
        
        // Защита от вылета за границы круга 2*PI (опционально, но компилятору CMSIS так легче)
        if (ele_angle_stator > 6.283185f) ele_angle_stator -= 6.283185f;

        // 6. Считаем три синусоиды, сдвинутые геометрически на 120° (2*PI / 3 = 2.094395)
        float sin_A = arm_sin_f32(ele_angle_stator);
        float sin_B = arm_sin_f32(ele_angle_stator + 2.094395f);
        float sin_C = arm_sin_f32(ele_angle_stator - 2.094395f);

        // 7. Центрируем синусы относительно середины ШИМ (1400) и умножаем на текущий "газ"
        TIM1->CCR1 = (uint32_t)(PWM_CENTER + (sin_A * current_gas * PWM_CENTER));
        TIM1->CCR2 = (uint32_t)(PWM_CENTER + (sin_B * current_gas * PWM_CENTER));
        TIM1->CCR3 = (uint32_t)(PWM_CENTER + (sin_C * current_gas * PWM_CENTER));
    }
}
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
void MX_ADC1_Init(void) {
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE()
    
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    HAL_ADC_Init(&hadc1);
}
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

GPIO_InitStruct.Pin = GPIO_PIN_12 | GPIO_PIN_15;
GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
GPIO_InitStruct.Pull = GPIO_NOPULL;
HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
}