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

int main(void) {
setup();
//    ssd1306_UpdateScreen();   // Включаем драйвер MS8313 (PA12 = nRESET/nSLEEP, PA15 = EN)    
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12 | GPIO_PIN_15, GPIO_PIN_SET);
    
    // Запускаем ТОЛЬКО 3 верхних канала ШИМ для MS8313
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3); 
    


    // Погнали DMA на автомат
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)&raw_adc, 1);
    
     HAL_TIM_Base_Start_IT(&htim1); // FOC прерывания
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

FOC_Power_S_Curve_Regulator(240, 80000, 700, 0.007f);
HAL_Delay(2000);

};
}

void TIM1_UP_TIM10_IRQHandler(void) {
    if (__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_UPDATE) != RESET) {
        __HAL_TIM_CLEAR_IT(&htim1, TIM_IT_UPDATE);
        foc_update_phase();

    }
}
