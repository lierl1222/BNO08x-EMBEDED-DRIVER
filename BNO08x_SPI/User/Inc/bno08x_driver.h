/*
 * @Author: lierlll lierl1222@163.com
 * @Date: 2025-10-10 17:41:59
 * @LastEditors: lierlll lierl1222@163.com
 * @LastEditTime: 2025-10-14 16:22:37
 * @FilePath: \BNO08x\User\Inc\bno08x_driver.h
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
#ifndef _BNO08X_DRIVER_H
#define _BNO08X_DRIVER_H

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>
// Pin definitions
#define BNO08X_CS_GPIO_Port GPIOC
#define BNO08X_CS_Pin GPIO_PIN_4
#define BNO08X_PS0_GPIO_Port GPIOC
#define BNO08X_PS0_Pin GPIO_PIN_2
#define BNO08X_INT_GPIO_Port GPIOC
#define BNO08X_INT_Pin GPIO_PIN_3
#define BNO08x_RSTN_Pin GPIO_PIN_1
#define BNO08x_RSTN_GPIO_Port GPIOC

// Sensor Report IDs
#define REPORT_ID_ACCEL 0x01
#define REPORT_ID_GYRO 0x02
#define REPORT_ID_MAG 0x03
#define REPORT_ID_ROT_VEC 0x05

#define REPORT_ID_SET_FEATURE 0xFD
#define REPORT_ID_PRODUCT_ID_REQ 0xF9
#define REPORT_ID_PRODUCT_ID_RESP 0xF8
#define REPORT_ID_TIMEBASE_REF 0xFB
#define REPORT_ID_COMMAND_REQ 0xF2  // For calibration and other commands

// Calibration subcommands (ME Calibration command = 0x07)
#define CALIB_SAVE_DCD 0x01        // Save Dynamic Calibration Data
#define CALIB_ENABLE_ALL 0x02      // Enable dynamic calibration for all sensors
#define CALIB_DISABLE_ALL 0x00     // Disable dynamic calibration
#define CALIB_RESTORE_DCD 0x06     // Restore DCD
#define CALIB_CLEAR_DCD 0x07       // Clear DCD

// Max packet size (adjusted to match SparkFun library)
#define REPORT_MAX_LEN 512
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif
// Data structures
typedef struct {
    float x, y, z;
} Vector3f;

typedef struct {
    float w, i, j, k;
} Quaternionf;

typedef struct {
    float roll;   // 绕X轴
    float pitch;  // 绕Y轴
    float yaw;    // 绕Z轴
} Eulerf;

typedef struct {
    Vector3f accel;
    Vector3f gyro;
    Vector3f mag;
    Quaternionf quat;
    uint32_t timestamp_us;  // Example timestamp
    uint8_t accel_accuracy; // 0-3
    uint8_t gyro_accuracy;
    uint8_t mag_accuracy;
    Eulerf  euler;
} BNO08x_Data;

// Global data
extern BNO08x_Data sensor_data;

// Functions
void BNO08x_Wake(void);
void BNO08x_ReadData(void);
bool BNO08x_Init(void);
// void BNO08x_Calibrate(uint8_t subcommand);  // Send calibration command
// uint8_t BNO08x_Is_Calibrated(void);         // Check if all sensors have high accuracy

#endif // BNO08X_H