#include "math.h"
#include "stm32f4xx_hal.h"
#include <ssd1306.h>
#include "ssd1306_conf.h"
#include "ssd1306_fonts.h"
#include "INIT.h"
#include "tools&protocols.h"
#include "Regulators.h"
char tmpStr[16];
extern uint16_t raw_adc[1];

extern uint32_t mech_angle_ti;
extern uint16_t electrical_angle;
extern int32_t Vq;
extern int32_t bldc_rpm; 
extern int16_t max_rpm;
extern int32_t current_speed;
extern uint16_t last_encoder1_value;
extern uint8_t is_calibrated;
extern uint8_t is_calibrated2;
extern uint16_t encoder_offset;
extern uint16_t encoder_offset2;
extern uint32_t last_encoder1; // Сюда пишем угол из прошлого такта
extern int32_t deg1;       // Абсолютный счетчик шагов (никогда не переполнится)
extern int32_t deg2;       // Абсолютный счетчик шагов (никогда не переполнится)
extern int32_t deg;       // Абсолютный счетчик шагов (никогда не переполнится)
extern int32_t Va;
extern int32_t Vb;
extern int32_t Vc;
extern int32_t VqL;
extern int32_t VqR;

extern uint8_t tx_buffer[5];
extern uint8_t rx_buffer[5];
extern SPI_HandleTypeDef hspi1;

uint32_t MT6835_ReadRaw(void)
{
    uint8_t tx[6] = {
        0xA0, 0x03, 0x00,
        0x00, 0x00, 0x00
    };

    uint8_t rx[6] = {0};

    // Начинаем транзакцию
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);

    HAL_StatusTypeDef result =
        HAL_SPI_TransmitReceive(&hspi1, tx, rx, 6, 10);

    // Завершаем транзакцию
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);

    if (result != HAL_OK)
        return 0xFFFFFFFF;

    // Собираем 21-битный угол
    uint32_t angle =
        ((uint32_t)rx[2] << 13) |
        ((uint32_t)rx[3] << 5)  |
        ((uint32_t)rx[4] >> 3);

    return angle;
}
int main(void) {
setup();
//    ssd1306_UpdateScreen();   // Включаем драйвер MS8313 (PA12 = nRESET/nSLEEP, PA15 = EN)    
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12 | GPIO_PIN_15, GPIO_PIN_SET);
    
    // Запускаем ТОЛЬКО 3 верхних канала ШИМ для MS8313
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3); 
    ssd1306_Fill(Black);
Vq=-100;
ssd1306_SetCursor(10, 26);
    itoa_fast(Vq, tmpStr);
    ssd1306_WriteString(tmpStr, Font_16x26, White);
ssd1306_UpdateScreen();

    // Погнали DMA на автомат
    // HAL_ADC_Start_DMA(&hadc1, (uint32_t*)&raw_adc, 1);
    HAL_Delay(200);
     SPI1->CR1 |= SPI_CR1_SPE;
     SPI1->CR2 |= (SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
   //  HAL_TIM_Base_Start_IT(&htim1); // FOC прерывания
   // foc_run_IRQ();


    //HAL_TIM_Base_Start_IT(&htim4); // Расчет скорости и ПИ (1 кГц) 
while (1) {
/* ssd1306_Fill(Black);
for (int i =0; i<=7; i++){
    ssd1306_SetCursor(0,i*8);
    ftoa_fast(raw_adc[2+i], tmpStr);
    ssd1306_WriteString(tmpStr, Font_6x8, White);
}
ssd1306_UpdateScreen();
HAL_Delay(50); */
//Vq=-300;
     //   foc_update_phase();
  /*
   foc_set_duty(300, 0, 0);
  HAL_Delay(900);
      RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_DMA2EN;
GPIOA->BSRR = GPIO_BSRR_BR4; // CSN = 0
__NOP(); __NOP(); __NOP(); __NOP(); __NOP(); 
    // 2. Насильно выключаем стримы DMA (на случай, если они были активны)
    DMA2_Stream2->CR &= ~DMA_SxCR_EN;
    DMA2_Stream3->CR &= ~DMA_SxCR_EN;

    // 3. СБРОС ФЛАГОВ: Очищаем ВСЕ прошлые события для Stream 2 и Stream 3
    // Для DMA2 на STM32F4 Stream 2 и 3 находятся в регистре LIFCR
    // Бит 21 - TCIF2, Бит 27 - TCIF3 + флаги ошибок
    DMA2->LIFCR = (0x3DU << 16) | (0x3DU << 22); 

    // 4. Задаем адреса памяти, периферии и длину пакета (3 байта)
    DMA2_Stream2->M0AR = (uint32_t)rx_buffer;
    DMA2_Stream2->PAR  = (uint32_t)&(SPI1->DR);
    DMA2_Stream2->NDTR = 5;

    DMA2_Stream3->M0AR = (uint32_t)tx_buffer;
    DMA2_Stream3->PAR  = (uint32_t)&(SPI1->DR);
    DMA2_Stream3->NDTR = 5;

    // 5. Очищаем мусор в регистрах SPI перед стартом
    volatile uint32_t dummy = SPI1->DR;
    dummy = SPI1->SR;
    (void)dummy;

    // 6. Аппаратно пинаем потоки DMA на старт (Сначала RX, затем TX!)
    DMA2_Stream2->CR |= DMA_SxCR_EN;
    DMA2_Stream3->CR |= DMA_SxCR_EN;

    // 7. Безопасное ожидание окончания с таймаутом (Защита от вечной петли)
    while ((DMA2_Stream2->NDTR > 0));
        
    // 8. Физический подъем PA4 в единицу (CSN = 1) — кадр завершен
    GPIOA->BSRR = (1 << 4); 

    // Если вылетели по таймауту — прерываем расчет, чтобы не использовать мусор

    // 9. Выводим чистые 14-16 бит угла напрямую из буфера приема DMA
    // ВНИМАНИЕ: MT6835 возвращает угол в первых двух байтах (зависит от настроек ИС). 
    // Если в tx_buffer[0] = 0x83 (чтение угла), проверьте по даташиту, где именно данные.
    // Обычно: rx_buffer[0] и rx_buffer[1] — это данные угла, rx_buffer[2] — статус/CRC.
    // Если у вас сдвинуто, поменяйте индексы на rx_buffer[0] и rx_buffer[1].
    mech_angle_ti =         ((uint32_t)rx_buffer[2] << 13) |
        ((uint32_t)rx_buffer[3] << 5)  |
        ((uint32_t)rx_buffer[4] >> 3);
                           HAL_Delay(50); // Спокойная пауза между замерами для отладки экрана
   mech_angle_ti = mech_angle_ti>>5;
                           ssd1306_Fill(Black);
    ssd1306_SetCursor(1,20);
    itoa_fast(mech_angle_ti, tmpStr);
    ssd1306_WriteString(tmpStr, Font_11x18, White);
    ssd1306_UpdateScreen();
    foc_release_motor();
 HAL_Delay(15000);

*/

    uint32_t angle = MT6835_ReadRaw();

    ssd1306_Fill(Black);
    ssd1306_SetCursor(0, 20);

    if (angle == 0xFFFFFFFF)
    {
        ssd1306_WriteString("SPI ERROR", Font_11x18, White);
    }
    else
    {
        itoa_fast(angle, tmpStr);
        ssd1306_WriteString(tmpStr, Font_11x18, White);
    }

    ssd1306_UpdateScreen();

    HAL_Delay(50);

};
}

void TIM1_UP_TIM10_IRQHandler(void) {
    if (__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_UPDATE) != RESET) {
        __HAL_TIM_CLEAR_IT(&htim1, TIM_IT_UPDATE);
        foc_update_phase();

    }
}
