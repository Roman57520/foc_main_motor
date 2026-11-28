#include "tools&protocols.h" // Подключаем свой заголовочник

// Реальный физический код функций пишется ТОЛЬКО ТУТ
static inline void itoa_fast(int32_t num, char* str) {
    char buf[12]; 
    int i = 0;
    int is_negative = 0;

    if (num == 0) {
        str[0] = '0';
        str[1] = '\0';
        return;
    }

    if (num < 0) {
        is_negative = 1;
        num = -num;
    }

    while (num > 0) {
        buf[i++] = (num % 10) + '0';
        num /= 10;
    }

    int j = 0;
    if (is_negative) str[j++] = '-';

    while (i > 0) {
        str[j++] = buf[--i];
    }
    str[j] = '\0';
}

void utils_STR_2_CHAR(float num, char* str) {
    int j = 0;
    if (num < 0.0f) {
        str[j++] = '-';
        num = -num;
    }

    int32_t total_val = (int32_t)(num * 10.0f + 0.5f); 
    int32_t int_part = total_val / 10; 
    int32_t dec_part = total_val % 10; 

    itoa_fast(int_part, &str[j]);

    int len = 0;
    while (str[len] != '\0') {
        len++;
    }

    str[len]     = '.';
    str[len + 1] = dec_part + '0';
    str[len + 2] = '\0';
}
