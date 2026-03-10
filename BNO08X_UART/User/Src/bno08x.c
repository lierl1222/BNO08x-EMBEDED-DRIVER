/*
 * @Author: lierlll lierl1222@163.com
 * @Date: 2025-10-13 17:23:57
 * @LastEditors: lierlll lierl1222@163.com
 * @LastEditTime: 2025-10-13 18:23:12
 * @FilePath: \BNO08X_UART\User\Src\bno08x.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#include "bno08x.h"
#include "usart.h"
extern uint8_t bno085_dmaBuffer[19];
//  void BNO085_Init(void) 
// {
//     // HAL_UART_Receive_DMA函数参数说明：
//     // &huart4: 指定使用的串口外设（此处为UART4）
//     // bno085_dmaBuffer: 接收数据的存储缓冲区（即前面定义的数组）
//     // 19: 指定要接收的数据长度（19字节）
    
//     HAL_UART_Receive_DMA(&huart5, bno085_dmaBuffer, 19); 
// }
//解析函数，本例： parseBNO085Data(bno085_dmaBuffer, &bno085_data);
void parseBNO085Data(uint8_t *buffer, BNO085_Data_t *data) 
{
 
	// 检查数据头
	if ((buffer[0] != 0xAA) || (buffer[1] != 0xAA))
		{
        // 停止当前接收
        HAL_UART_AbortReceive_IT(&huart5);
        // 重新启动中断接收
        HAL_UART_Receive_IT(&huart5, bno085_dmaBuffer, 1);
			return;
		}
 
	// 提取header
	data->header = (buffer[0] << 8) | buffer[1];
	// 提取Index
	data->index = buffer[2];
 
	// 提取Yaw (LSB + MSB)，并转换为浮点数（单位：度）
	// 范围：[ -180°, 180°] 描述物体在水平面内的绝对方向（如指南针角度）。
	int16_t yaw_raw = (int16_t)((buffer[4] << 8) | buffer[3]);
	data->yaw = yaw_raw * 0.01f;
 
	// 提取Pitch (LSB + MSB)，并转换为浮点数（单位：度）
	// 范围：[ -90°, 90°] 描述物体抬头或低头的角度：
	int16_t pitch_raw = (int16_t)((buffer[6] << 8) | buffer[5]);
	data->pitch = pitch_raw * 0.01f;
 
	// 提取Roll (LSB + MSB)，并转换为浮点数（单位：度）
	// 范围：[ -180°, 180°] 描述物体左右倾斜的角度：
	int16_t roll_raw = (int16_t)((buffer[8] << 8) | buffer[7]);
	data->roll = roll_raw * 0.01f;
 
	// 提取X轴加速度 (LSB + MSB)
	data->ax = (float)((buffer[10] << 8) | buffer[9]);
 
	// 提取Y轴加速度 (LSB + MSB)
	data->ay = (float)((buffer[12] << 8) | buffer[11]);
 
	// 提取Z轴加速度 (LSB + MSB)
	data->az = (float)((buffer[14] << 8) | buffer[13]);
 
//	// 校验和验证（可选）
//	uint8_t checksum = 0;
//	for (int i = 2; i <= 16; i++) { // 从Index到Reserved的最后一个字节
//			checksum += buffer[i];
//	}
//	if (checksum != buffer[18]) {
//			// 校验和错误，处理错误
//			return;
//	}
}