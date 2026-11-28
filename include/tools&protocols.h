#pragma once // <--- СТРОГО ОБЯЗАТЕЛЬНО! Защита от повторного включения
#include <stdint.h>

// Прототипы функций (просто строчки-объявления, БЕЗ фигурных скобок фигурного кода!)
static inline void itoa_fast(int32_t num, char* str);
void utils_STR_2_CHAR(float num, char* str);