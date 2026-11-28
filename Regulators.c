#include "math.h"
#include "stm32f4xx_hal.h"
#include "stdbool.h"
extern uint16_t adc_buffer [8];
volatile int16_t VqL = 0;
volatile int16_t VqR = 0;
uint16_t sensor_min[8] = {200, 180, 220, 250, 210, 190, 230, 240}; // Примерные нули черного
uint16_t sensor_max[8] = {3800, 3900, 3750, 3850, 3900, 3700, 3800, 3850}; // Примерные максимумы белого

void PID_X(uint16_t sp, float kp, float ki, float kd, float enc, float z_enc, bool r) {

    const float weights[8] = {40.0f, 30.0f, 20.0f, 10.0f, -10.0f, -20.0f, -30.0f, -40.0f};
    float last_error=0;
    float numerator = 0.0f;   // Числитель формулы
    float denominator = 0.0f; // Знаменатель формулы
    float filtered_D =0;
    // 1. Сбор данных из DMA-массива и расчет центра масс
    for (int i = 0; i < 8; i++) {
        // Забираем показания из буфера (индексы от 1 до 8)
        // Если датчики инверсные (черная линия дает 4095, белая 0), оставляем так.
        // Если наоборот — вычитаем из 4095.
        float sensor_val = (float)adc_buffer[i + 1]; 
        
        numerator += sensor_val * weights[i];
        denominator += sensor_val;
    }
    
    // Защита от деления на ноль (если робот полностью вылетел с линии и везде нули)
    float error = 0.0f;
    if (denominator > 100.0f) { 
        error = numerator / denominator; // Получаем точную координату линии (-40.0 ... +40.0)
    } else {
        // Режим вылета: пускай ошибка будет равна прошлой ошибке, чтобы робот довернул обратно
        error = (last_error > 0) ? 40.0f : -40.0f; 
    }
    
    // 2. РАСЧЕТ ПД-РЕГУЛЯТОРА
    float P = kp * error;
    
    // Дифференциал: разность ошибок делим на наше время цикла (1 мс = 0.001с)
    float raw_D = (error - last_error) / 0.001f;
    
    // Наш спасительный программный Low-Pass фильтр на D-составляющую,
    // чтобы моторы не пищали и транзисторы не горели!
    filtered_D = (0.8f * filtered_D) + (0.2f * raw_D);
    float D = kd * filtered_D;
    
    // Финальное управляющее воздействие
    float PD_output = P + D;
    
    // Сохраняем ошибку для следующего такта
    last_error = error;
    
    // 3. СТЫКОВКА С ДВИЖКОМ VOLTAGE FOC (Дифференциальное руление)
    // Если линия ушла вправо (error > 0), PD_output положительный.
    // Нам нужно ускорить ЛЕВОЕ колесо и притормозить ПРАВОЕ.
    // Переводим выход регулятора в масштаб газа (делим, например, на 1000)
    float gas_delta = PD_output / 1000.0f;
    
    VqL  = sp + gas_delta;
    VqR = sp - gas_delta;
}