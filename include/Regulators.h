#include "math.h"
#include "stm32f4xx_hal.h"
#include "stdbool.h"
void PID_X(uint16_t sp, float kp, float ki, float kd, float enc, float z_enc, bool r);
void FOC_Power_S_Curve_Regulator(int32_t target_speed, int64_t enc, int32_t target_Vq, float current_Vq_accel);
int16_t fast_sin(uint16_t angle);
int16_t fast_cos(uint16_t angle);
void foc_update_phase(void);
void foc_set_brake(int16_t target_Vq);
void foc_release_motor(void);
void foc_stop_IRQ(void);
void foc_run_IRQ(void);
void foc_get_speed(void);
void foc_set_duty(int16_t Va, int16_t Vb, int16_t Vc);