#include "math.h"
#include "stm32f4xx_hal.h"
#include "stdbool.h"
#include "stdlib.h"
#include "stdint.h"
#include "Regulators.h"
#include "INIT.h"
#define PWM_PERIOD          1400  // Для Center-Aligned режима ШИМ (~60кГц)
#define POLE_PAIRS          7     // Твой мотор 2804 имеет 7 пар полюсов
#define ENCODER_MAX_TICKS   65536  // 12-битный АЦП для AS5600
int16_t sin_lut[1024];
bool flag_1ms = 1;
static uint8_t speed_div_cnt = 0;
volatile uint16_t electrical_angle_lut = 0;
volatile int32_t Vq = 0;
volatile int32_t current_speed = 0;
static int32_t speed_accum = 0;
volatile uint8_t is_calibrated = 0;
volatile uint16_t encoder_offset = 47776;
volatile uint16_t encoder_offset2 = 0;
volatile uint16_t raw_adc[1] = {0}; 
volatile uint32_t last_angle_ti = 0; // Сюда пишем угол из прошлого такта
volatile int32_t deg1 = 0;       // Абсолютный счетчик шагов (никогда не переполнится)
volatile int32_t deg2 = 0;       // Абсолютный счетчик шагов (никогда не переполнится)
volatile int32_t deg = 0;       // Абсолютный счетчик шагов (никогда не переполнится)


volatile uint32_t mech_angle_ti =0;
volatile uint8_t tx[6] = {
        0xA0, 0x03, 0x00,
        0x00, 0x00, 0x00
    };

volatile uint8_t rx[6] = {0};

inline int16_t fast_sin(uint16_t angle) { return sin_lut[(angle >> 6) & 0x3FF]; }
inline int16_t fast_cos(uint16_t angle) { return sin_lut[((angle + 16384) >> 6) & 0x3FF]; }

uint16_t sensor_min[8] = {200, 180, 220, 250, 210, 190, 230, 240}; // Примерные нули черного
uint16_t sensor_max[8] = {3800, 3900, 3750, 3850, 3900, 3700, 3800, 3850}; // Примерные максимумы белого

void PID_X(uint16_t sp, float kp, float ki, float kd, float enc, float z_enc, bool r) {
z_enc = (z_enc*360)/16;
foc_run_IRQ();


const float weights[8] = {-40.0f, -30.0f, -20.0f, -10.0f, 10.0f, 20.0f, 30.0f, 40.0f};
    float last_error=0;
    float numerator = 0.0f;   // Числитель формулы
    float denominator = 0.0f; // Знаменатель формулы
    float filtered_D =0;
    deg = 0;

    while (raw_adc[2] < 2600 || raw_adc[3] < 2600 ||raw_adc[4] < 2600 ||raw_adc[5] < 2600 ||raw_adc[6] < 2600 ||raw_adc[7] < 2600 ||
        raw_adc[8] < 2600 ||raw_adc[9] < 2600 ||(deg < (z_enc*256))) {
    // 1. Сбор данных из DMA-массива и расчет центра масс
    for (int i = 0; i < 8; i++) {
        float sensor_val = ((raw_adc[i+2] - (int32_t)sensor_min[i]) << 12) / (sensor_max[i]-sensor_min[i]);
        numerator += sensor_val * weights[i];
        denominator += sensor_val;
    }
    
    float error = 0.0f;
    if (denominator > 100.0f) { 
        error = numerator / denominator; // Получаем точную координату линии (-40.0 ... +40.0)
    } else {
        error = (last_error > 0) ? 40.0f : -40.0f; 
    }

    float P = kp * error;
    float raw_D = (error - last_error) * 41666666.0f;
    filtered_D = (0.8f * filtered_D) + (0.2f * raw_D);
    float D = kd * filtered_D;
    float PD_output = P + D;
    last_error = error;
    float throttle = PD_output;
    
    int32_t VqL  = sp + throttle;
    int32_t VqR = -(sp - throttle);
    if (VqR > 500) VqR = 500;
    if (VqR < 70) VqR = 70;
    if (VqL > 500) VqL = 500;
    if (VqL < 70) VqL = 70;
    foc_update_phase();

}
deg = 0;
/*  VqL = 120;
    VqR = -120; */
    while (deg < (enc*256)) {
        Vq = (int32_t)(((enc-deg) * 250) / 5000);
        foc_update_phase();
    }
    foc_set_brake(-Vq/2);
    foc_stop_IRQ();
               HAL_Delay(abs(Vq)/8);

        foc_release_motor();


}
// Текущее ускорение (скорость нарастания) мощности
// Настройки жесткости мотора
// Шаг наращивания ускорения мощности за 1 мс (Jerk). 
// Чем меньше число, тем более выраженной будет парабола (квадратичный, неощутимый старт)
#define VQ_JERK_STEP          6     
// Предельная скорость изменения мощности за 1 мс, чтобы не сорвать FOC на высоких оборотах
#define MAX_VQ_SLOPE          15    
#define VQ_MAX_STEP_PER_MS 0.05f
void FOC_Power_S_Curve_Regulator(int32_t target_speed_erpm, int64_t enc_ti, int32_t target_Vq, float current_Vq_accel) {
 Vq=0;
 deg1=0;
    int32_t speed_integral = 0;
  float  smooth_Vq = 0.0f;
   // 1. Учитываем длину разгона и торможения на основе оставшегося пути
   foc_run_IRQ();
while (deg1<enc_ti) {
    // Автоматическое гашение мощности (торможение) при приближении к конечной точке
    // Если до цели осталось мало места, принудительно снижаем целевую мощность пропорционально расстоянию
    if (!flag_1ms) {
        continue; 
    }

    if ((enc_ti-deg1) < 4200) { // Переведите расстояние торможения в ваши тики 'deg'
        Vq = (int32_t)(((enc_ti-deg1) * 250) / 4200);
        if (Vq < 140) Vq = 140;
}
else {




    // 2. КВАДРАТИЧНЫЙ РАЗГОН ПО МОЩНОСТИ (S-curve для Vq)
    // Вычисляем, насколько текущая мощность Vq отстает от динамической цели
 volatile   int32_t speed_error = target_speed_erpm - current_speed;
    //if ((fabsf(smooth_Vq) < (target_Vq - 6)))
     speed_integral += speed_error;
    
    // Защита интегратора от насыщения
    if (speed_integral > 14000)  speed_integral = 14000;
    if (speed_integral < -14000) speed_integral = -14000;
    int32_t Kp = 5; 
    int32_t Ki = 3;
   volatile int32_t raw_target_Vq = ((speed_error * Kp) + (speed_integral * Ki)) >> 6;

    // Ограничиваем общую мощность
    if (raw_target_Vq > target_Vq)  raw_target_Vq = target_Vq;
    if (raw_target_Vq < -target_Vq) raw_target_Vq = -target_Vq;

    // 3. ЖЕСТКИЙ ОГРАНИЧИТЕЛЬ ТЕМПА (SLEW RATE) -> Убирает мгновенный прыжок до 320
   volatile int32_t vq_gap = raw_target_Vq - smooth_Vq;

    if (vq_gap > current_Vq_accel) {
        smooth_Vq += current_Vq_accel;
    } else if (vq_gap < -current_Vq_accel) {
        smooth_Vq -= current_Vq_accel;
    } else {
        smooth_Vq = raw_target_Vq;
    }

    // Передаем сглаженную мощность в быстрый цикл TIM1
    Vq = smooth_Vq;
 }





    // Защита инвертора от перегрузки по току
    if (Vq > 700)  Vq = 700;
    if (Vq < -700) Vq = -700;


  //  foc_update_phase();
}
    if (enc_ti-deg1 < 70) {
        foc_stop_IRQ();
        foc_set_brake(-Vq/2);
        HAL_Delay(abs(Vq)/8);
        foc_release_motor();

    }
}


inline void foc_update_phase(void) {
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
    DMA2_Stream2->M0AR = (uint32_t)rx;
    DMA2_Stream2->PAR  = (uint32_t)&(SPI1->DR);
    DMA2_Stream2->NDTR = 5;

    DMA2_Stream3->M0AR = (uint32_t)tx;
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
uint32_t raw_angle =
    ((uint32_t)rx[2] << 13) |
    ((uint32_t)rx[3] << 5)  |
    ((uint32_t)rx[4] >> 3);

mech_angle_ti = raw_angle >> 5;


int32_t angle_with_offset_ti =
    (65536 - (int32_t)mech_angle_ti - encoder_offset) & 0xFFFF;
    //        if (angle_with_offset_ti < 0) angle_with_offset_ti += 65535;
        int32_t delta = (int32_t)((angle_with_offset_ti - last_angle_ti) & 0xFFFF);
        electrical_angle_lut = (uint32_t)(angle_with_offset_ti * POLE_PAIRS);
        if (delta > 32768)  delta -= 65536;
        if (delta < -32768) delta += 65536;
        deg1 -= delta;
        speed_accum -= delta; 
        last_angle_ti = angle_with_offset_ti;
        
        if (++speed_div_cnt >= 60) {
        speed_div_cnt = 0;
        // Умножаем накопленные за 1 мс тики на 16 (<< 4) для высокой точности фильтра
        // Экспоненциальный фильтр с весом 1/8 (>> 3)
        current_speed = ((current_speed * 7) + (speed_accum << 4)) >> 3;
        speed_accum = 0;
        flag_1ms=1;
        }
        
        int16_t sin_t = fast_sin(electrical_angle_lut);
        int16_t cos_t = fast_cos(electrical_angle_lut);
        int32_t Valpha = (-Vq * sin_t) >> 15;
        int32_t Vbeta  = (Vq * cos_t) >> 15;

        int32_t Va = Valpha;
        int32_t Vb = ((-Valpha) >> 1) + ((28377 * Vbeta) >> 15);
        int32_t Vc = ((-Valpha) >> 1) - ((28377 * Vbeta) >> 15);
        
        int32_t Vmax = Va; if (Vb > Vmax) Vmax = Vb; if (Vc > Vmax) Vmax = Vc;
        int32_t Vmin = Va; if (Vb < Vmin) Vmin = Vb; if (Vc < Vmin) Vmin = Vc;
        int32_t Vcom = (Vmax + Vmin) >> 1;
        Va -= Vcom; Vb -= Vcom; Vc -= Vcom;
        foc_set_duty(Va, Vb, Vc);       

}

inline void foc_set_brake(int16_t target_Vq) {
        uint16_t mech_angle_ti = (uint16_t)raw_adc[0];
        int32_t angle_with_offset_ti = (int32_t)mech_angle_ti - encoder_offset;
        if (angle_with_offset_ti < 0) angle_with_offset_ti += ENCODER_MAX_TICKS;
        int32_t delta = (int16_t)((angle_with_offset_ti - last_angle_ti) & 0xFFF);
        uint16_t angle_ti_2_lut = (uint16_t)(angle_with_offset_ti<<4);
        electrical_angle_lut = (uint16_t)(angle_ti_2_lut * POLE_PAIRS) + (int16_t)(current_speed * 6);
        if (delta > 2048)  delta -= 4096;
        if (delta < -2048) delta += 4096;
        deg1 -= delta;
        speed_accum -= delta; 
        last_angle_ti = angle_with_offset_ti;
        
        if (++speed_div_cnt >= 60) {
        speed_div_cnt = 0;
        // Умножаем накопленные за 1 мс тики на 16 (<< 4) для высокой точности фильтра
        // Экспоненциальный фильтр с весом 1/8 (>> 3)
        current_speed = ((current_speed * 7) + (speed_accum << 4)) >> 3;
        speed_accum = 0;
        }

        int16_t sin_t = fast_sin(electrical_angle_lut);
        int16_t cos_t = fast_cos(electrical_angle_lut);
        int32_t Valpha = (-target_Vq * sin_t) >> 15;
        int32_t Vbeta  = (target_Vq * cos_t) >> 15;

        int32_t Va = Valpha;
        int32_t Vb = ((-Valpha) >> 1) + ((28377 * Vbeta) >> 15);
        int32_t Vc = ((-Valpha) >> 1) - ((28377 * Vbeta) >> 15);
        
        int32_t Vmax = Va; if (Vb > Vmax) Vmax = Vb; if (Vc > Vmax) Vmax = Vc;
        int32_t Vmin = Va; if (Vb < Vmin) Vmin = Vb; if (Vc < Vmin) Vmin = Vc;
        int32_t Vcom = (Vmax + Vmin) >> 1;
        Va -= Vcom; Vb -= Vcom; Vc -= Vcom;
        foc_set_duty(Va, Vb, Vc);

}



inline void foc_release_motor(void) {
        TIM1->CCR1 = 0;
        TIM1->CCR2 = 0;
        TIM1->CCR3 = 0;
}

inline void foc_set_duty(int16_t Va, int16_t Vb, int16_t Vc) {
        TIM1->CCR1 = 700 + Va;
        TIM1->CCR2 = 700 + Vb;
        TIM1->CCR3 = 700 + Vc;
}

inline void foc_stop_IRQ(void) {
        __HAL_TIM_DISABLE_IT(&htim1, TIM_IT_UPDATE); 
}

inline void foc_run_IRQ(void) {
        __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_UPDATE);
}

void MoveSync(float mL, float mR, float enc, int r, int s) {
  enc = enc*4096/16;
  float e = 0;
  float eold = 0;
  deg1 = 0;
  deg2 = 0;

  deg=0;
  while (deg < enc) {
    if (mL != 0 && mR != 0) {
      if (abs(mL) > abs(mR)) {
        deg = abs(deg1);
        e = abs(deg1) - abs(deg2) * abs(mL) / abs(mR);
      } else {
        deg = abs(deg2);
        e = abs(deg1) * abs(mR) / abs(mL) - abs(deg2);
      }
      float u = e * 1.5 + (e - eold) * 15;
      float m1 = mL - u * mL / abs(mL);
      float m2 = mR + u * mR / abs(mR);
      go(m1, m2);
      eold = e;
    } else {
      go(mL, mR);
    }
  }


}







