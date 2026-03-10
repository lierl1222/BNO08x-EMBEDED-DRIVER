#ifndef __VOFA_H__
#define __VOFA_H__ 
#include "stm32f4xx_hal.h"
void justFloat_sender(UART_HandleTypeDef *huart, float *data ,uint8_t num);
// void justFloat_Eulersender(UART_HandleTypeDef *huart, EulerAngles_t *euler ,uint8_t num);
#endif