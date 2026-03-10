/*
 * @Author: lierlll lierl1222@163.com
 * @Date: 2025-09-09 08:43:13
 * @LastEditors: lierlll lierl1222@163.com
 * @LastEditTime: 2025-10-10 11:35:55
 * @FilePath: \icm20948\User\Src\vofa.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include "vofa.h"
static uint8_t tail[4]={0x00, 0x00, 0x80, 0x7f};
void justFloat_sender(UART_HandleTypeDef *huart, float *data ,uint8_t num){
    HAL_UART_Transmit(huart, (uint8_t*)data, num * 4, HAL_MAX_DELAY);
    HAL_UART_Transmit(huart, tail, 4, HAL_MAX_DELAY);
}
// void justFloat_Eulersender(UART_HandleTypeDef *huart, EulerAngles_t *euler ,uint8_t num){
//     float data[3];
//     data[0] = euler->roll;
//     data[1] = euler->pitch;
//     data[2] = euler->yaw;
//     HAL_UART_Transmit(huart, (uint8_t*)data, num * 4, HAL_MAX_DELAY);
//     HAL_UART_Transmit(huart, tail, 4, HAL_MAX_DELAY);
// }