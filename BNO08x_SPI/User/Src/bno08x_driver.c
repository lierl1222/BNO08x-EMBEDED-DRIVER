#include "bno08x_driver.h"
#include <string.h>
#include "spi.h"
#include "usart.h"
#include "stdio.h"
#include <math.h>
// Buffers
uint8_t shtp_rx_buf[REPORT_MAX_LEN];  // Buffer for SHTP packets
uint8_t shtp_tx_buf[REPORT_MAX_LEN];

// int _write(int fd, char *ptr, int len)
// {
//   HAL_UART_Transmit(&huart1, (uint8_t*)ptr, len, 0xFFFF);
//   return len;
// }
// Global data
BNO08x_Data sensor_data = {0};
extern TIM_HandleTypeDef htim6;
// Helper functions
static inline void BNO08x_CS_Low()   { HAL_GPIO_WritePin(BNO08X_CS_GPIO_Port,  BNO08X_CS_Pin,  GPIO_PIN_RESET); }
static inline void BNO08x_CS_High()  { HAL_GPIO_WritePin(BNO08X_CS_GPIO_Port,  BNO08X_CS_Pin,  GPIO_PIN_SET  ); }
static inline void BNO08x_PS0_Low()  { HAL_GPIO_WritePin(BNO08X_PS0_GPIO_Port, BNO08X_PS0_Pin, GPIO_PIN_RESET); }
static inline void BNO08x_PS0_High() { HAL_GPIO_WritePin(BNO08X_PS0_GPIO_Port, BNO08X_PS0_Pin, GPIO_PIN_SET  ); }
static inline void BNO08x_RST_Low()  { HAL_GPIO_WritePin(BNO08x_RSTN_GPIO_Port, BNO08x_RSTN_Pin, GPIO_PIN_RESET);}
static inline void BNO08x_RST_High() { HAL_GPIO_WritePin(BNO08x_RSTN_GPIO_Port, BNO08x_RSTN_Pin, GPIO_PIN_SET);}
static HAL_StatusTypeDef BNO08x_SPI_Transfer(uint8_t *tx_data, uint8_t *rx_data, uint16_t len) {
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi1, tx_data, rx_data, len, HAL_MAX_DELAY);
    return status;
}

// 四元数 -> 欧拉角 (单位: 弧度)
Eulerf quat2euler(Quaternionf q){
    Eulerf e;
    float norm = sqrtf(q.w*q.w + q.i*q.i + q.j*q.j + q.k*q.k);
    if (norm > 0.00001f) {
        q.w /= norm;
        q.i /= norm;
        q.j /= norm;
        q.k /= norm;
    }

    float siny_cosp = 2.0f * (q.w * q.k + q.i * q.j);
    float cosy_cosp = 1.0f - 2.0f * (q.j * q.j + q.k * q.k);
    e.yaw = atan2f(siny_cosp, cosy_cosp);


    float sinp = 2.0f * (q.w * q.j - q.k * q.i);
    if (fabsf(sinp) >= 1.0f)
        e.pitch = copysignf(M_PI / 2.0f, sinp);
    else
        e.pitch = asinf(sinp);

    float sinr_cosp = 2.0f * (q.w * q.i + q.j * q.k);
    float cosr_cosp = 1.0f - 2.0f * (q.i * q.i + q.j * q.j);
    e.roll = atan2f(sinr_cosp, cosr_cosp);

    return e;
}
/**
 * @brief 微秒级延迟函数，使用 TIM6
 * @param Delay: 延迟时间（us）
 */
void delay_us(uint32_t Delay) {
    __HAL_TIM_SET_COUNTER(&htim6, 0);  
    HAL_TIM_Base_Start(&htim6);        
    while (__HAL_TIM_GET_COUNTER(&htim6) < Delay) {}  
    HAL_TIM_Base_Stop(&htim6);        
}
// Wake function
void BNO08x_Wake() {
    BNO08x_CS_High();
    BNO08x_PS0_Low();
    while (HAL_GPIO_ReadPin(BNO08X_INT_GPIO_Port, BNO08X_INT_Pin) == GPIO_PIN_SET){};
    BNO08x_PS0_High();
}

// Read SHTP packet header (4 bytes)
static uint16_t BNO08x_Read_Header(uint8_t *channel, uint8_t *seq) {
    uint8_t dummy[4] = {0};
    BNO08x_SPI_Transfer(dummy, shtp_rx_buf, 4);
    uint16_t len = (shtp_rx_buf[1] << 8 | shtp_rx_buf[0]) & 0x7FFF;
    *channel = shtp_rx_buf[2];
    *seq = shtp_rx_buf[3];
    return len;
}

// Read full packet after header
static bool BNO08x_Read_Payload(uint16_t len) {
    if (len <= 4) return true;
    uint16_t payload_len = len - 4;
    if (payload_len > (REPORT_MAX_LEN - 4)) return false;
    uint8_t dummy_buf[REPORT_MAX_LEN] = {0};
    return (BNO08x_SPI_Transfer(dummy_buf, &shtp_rx_buf[4], payload_len) == HAL_OK);
}
// Parse sensor reports from channel 3
static void BNO08x_Parse_Reports(uint8_t *payload, uint16_t payload_len) {
    uint32_t base_time_us = 0;  // From timebase ref
    uint16_t idx = 0;
    while (idx < payload_len) {
        uint8_t report_id = payload[idx++];
        if (report_id == REPORT_ID_TIMEBASE_REF) {
            base_time_us = payload[idx] | (payload[idx+1] << 8) | (payload[idx+2] << 16) | (payload[idx+3] << 24);
            base_time_us *= 100;  // 100us ticks
            idx += 4;
            continue;
        }
        uint8_t seq = payload[idx++];
        uint8_t status = payload[idx++];
        uint8_t delay = payload[idx++];  // Lower 8 bits
        uint16_t full_delay = ((status >> 2) << 8) | delay;  // Upper bits from status
        full_delay *= 100;  // 100us
        uint32_t ts = HAL_GetTick() * 1000 - base_time_us - full_delay;  // Approximate us timestamp

        int16_t raw_x = payload[idx] | (payload[idx+1] << 8); idx += 2;
        int16_t raw_y = payload[idx] | (payload[idx+1] << 8); idx += 2;
        int16_t raw_z = payload[idx] | (payload[idx+1] << 8); idx += 2;

        uint8_t accuracy = status & 0x03;  // Bits 0-1: accuracy 0-3

        switch (report_id) {
            case REPORT_ID_ACCEL:  // Q9 for accel (1/512)
                sensor_data.accel.x = raw_x / 512.0f;
                sensor_data.accel.y = raw_y / 512.0f;
                sensor_data.accel.z = raw_z / 512.0f;
                sensor_data.accel_accuracy = accuracy;
                break;
            case REPORT_ID_GYRO:  // Q9 for gyro
                sensor_data.gyro.x = raw_x / 512.0f;
                sensor_data.gyro.y = raw_y / 512.0f;
                sensor_data.gyro.z = raw_z / 512.0f;
                sensor_data.gyro_accuracy = accuracy;
                break;
            case REPORT_ID_MAG:  // Q4 for mag (1/16)
                sensor_data.mag.x = raw_x / 16.0f;
                sensor_data.mag.y = raw_y / 16.0f;
                sensor_data.mag.z = raw_z / 16.0f;
                sensor_data.mag_accuracy = accuracy;
                break;
            case REPORT_ID_ROT_VEC:  // Q14, extra accuracy rad
                sensor_data.quat.i = raw_x / 16384.0f;
                sensor_data.quat.j = raw_y / 16384.0f;
                sensor_data.quat.k = raw_z / 16384.0f;
                int16_t raw_w = payload[idx] | (payload[idx+1] << 8); idx += 2;
                sensor_data.quat.w = raw_w / 16384.0f;
                // Ignore accuracy for simplicity
                idx += 2;
                sensor_data.timestamp_us = ts;
                // sensor_data.euler = quat2euler(sensor_data.quat);
                break;
            default:
                // Skip unknown
                break;
        }
    }
}

// Read data (handles continuation)
// void BNO08x_ReadData() {
//     uint16_t total_len = 0;
//     uint8_t channel, seq;
//     do {
//         uint16_t len = BNO08x_Read_Header(&channel, &seq);
//         if (len == 0 || len > sizeof(shtp_rx_buf) - total_len) break;  // Invalid or overflow
//         BNO08x_Read_Payload(len);
//         if (channel == 3) {  // Parse only input reports
//             BNO08x_Parse_Reports(&shtp_rx_buf[4], len - 4);
//         }
//         total_len += len;
//     } while (shtp_rx_buf[1] & 0x80);  // Continuation bit set
// }
// Read data in interrupt
// 
static void BNO08x_Parse_Control(uint8_t *payload, uint16_t payload_len) {
    if (payload_len == 0) return;
    if (payload[0] == REPORT_ID_PRODUCT_ID_RESP) {
        // 可在此解析版本信息，如有需要可保存
    }
}
void BNO08x_ReadData(void) {
    uint8_t channel, seq;
    uint16_t len;
    uint8_t cont;
    BNO08x_CS_Low();
    do {
        len = BNO08x_Read_Header(&channel, &seq);
        if (len == 0 || len > REPORT_MAX_LEN){ 
            BNO08x_CS_High(); 
            return;
        }
        if (!BNO08x_Read_Payload(len)) {
            BNO08x_CS_High(); 
            return;        
        }        
        uint16_t payload_len = len - 4;
        if (channel == 2){
            BNO08x_Parse_Control(&shtp_rx_buf[4], payload_len);
            BNO08x_CS_High();
        }
        else if (channel == 3){
            BNO08x_Parse_Reports(&shtp_rx_buf[4], payload_len);
                BNO08x_CS_High();
        }
            
        cont = (shtp_rx_buf[1] & 0x80) ? 1 : 0;
    } while (cont);
}
// Send SHTP comand
static void BNO08x_Send_Command(uint8_t *cmd, uint16_t cmd_len) {
    BNO08x_CS_Low();
    uint16_t pkt_len = cmd_len + 4;
    shtp_tx_buf[0] = pkt_len & 0xFF;
    shtp_tx_buf[1] = (pkt_len >> 8) & 0xFF;
    shtp_tx_buf[2] = 2;  // Channel 2 control
    shtp_tx_buf[3] = 0;  // Seq, increment if needed
    memcpy(&shtp_tx_buf[4], cmd, cmd_len);
    uint8_t dummy[REPORT_MAX_LEN];
    BNO08x_SPI_Transfer(shtp_tx_buf, dummy, pkt_len);  // Response in rx_buf if needed
    BNO08x_CS_High();
}
static bool BNO08x_waitForSPI_timeout(uint32_t timeout_ms) {
    uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < timeout_ms) {
        if (HAL_GPIO_ReadPin(BNO08X_INT_GPIO_Port, BNO08X_INT_Pin) == GPIO_PIN_RESET)
            return true;
    }
    return false;
}
// Set feature for sensor
static void BNO08x_Set_Feature(uint8_t report_id, uint32_t interval_us) {
    uint8_t cmd[17] = {REPORT_ID_SET_FEATURE, report_id, 0x00,  // Flags
                       0x00, 0x00,  // Change sens 0
                       interval_us & 0xFF, (interval_us >> 8) & 0xFF, (interval_us >> 16) & 0xFF, (interval_us >> 24) & 0xFF,  // Interval
                       0x00, 0x00, 0x00, 0x00,  // Batch 0
                       0x00, 0x00, 0x00, 0x00};  // Sensor config 0
    BNO08x_Wake();   
    BNO08x_Send_Command(cmd, 17);
    while(HAL_GPIO_ReadPin(BNO08X_INT_GPIO_Port, BNO08X_INT_Pin) == GPIO_PIN_SET) ;
    BNO08x_ReadData();
}

// Calibration command (using Command Request 0xF2, command 0x07 for ME Calibration)
// void BNO08x_Calibrate(uint8_t subcommand) {
//     uint8_t cmd[12] = {REPORT_ID_COMMAND_REQ, 0x00,  // Seq (unused)
//                        0x07,  // ME Calibration command
//                        subcommand,  // Subcommand
//                        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};  // Padded zeros
//     BNO08x_Send_Command(cmd, 12);
//     HAL_Delay(50);  // Allow time for response/processing
// }

// Check if all sensors are calibrated (accuracy == 3)
// uint8_t BNO08x_Is_Calibrated(void) {
//     return (sensor_data.accel_accuracy == 3 &&
//             sensor_data.gyro_accuracy == 3 &&
//             sensor_data.mag_accuracy == 3);
// }

static inline void BNO08x_Reset(){
    // BNO08x_RST_High();
    // HAL_Delay(10);
    BNO08x_RST_Low();
    delay_us(2);
    BNO08x_RST_High();
    HAL_Delay(100);
}

// Initialization (refactored based on SparkFun BNO080 library flow)
bool BNO08x_Init() {
    // printf("Init BNO08x...\n");
    // BNO08x_CS_High();
    // BNO08x_PS0_High();
    BNO08x_PS0_High();
    HAL_Delay(2);
    BNO08x_Reset();
    BNO08x_CS_High();

    // channel 0 adverisement 0x14 0x01 0x00 0x00 
    if (BNO08x_waitForSPI_timeout(500)) BNO08x_ReadData();
    else return false;
    
    // channel 2 0x14 0x00 0x02 0x00 0xF1 
    uint8_t axk_emp[2] = {0x00, 0x00};
    BNO08x_Send_Command(axk_emp, 2);
    if (BNO08x_waitForSPI_timeout(500)) BNO08x_ReadData();
    else return false;

    // channel 1 0x05 0x00 0x01 0x00 0x01
    BNO08x_Send_Command(axk_emp, 2);
    if (BNO08x_waitForSPI_timeout(500)) BNO08x_ReadData();
    else return false;


    // Send Product ID request
    BNO08x_Wake();
    uint8_t prod_req[2] = {REPORT_ID_PRODUCT_ID_REQ, 0x00};
    BNO08x_Send_Command(prod_req, 2);

    //Product ID RESPONSE 1
    if (BNO08x_waitForSPI_timeout(500)) BNO08x_ReadData();
    else return false;

    if (shtp_rx_buf[2] != 2 || shtp_rx_buf[4] != REPORT_ID_PRODUCT_ID_RESP){
        return false;
    }
    //Product ID RESPONSE 2
    if (BNO08x_waitForSPI_timeout(500)) BNO08x_ReadData();
    else return false;
    if (shtp_rx_buf[2] != 2 || shtp_rx_buf[4] != REPORT_ID_PRODUCT_ID_RESP){
        return false;
    }
    HAL_Delay(1000);
    // Configure sensors at 100Hz (10000 µs)
    uint32_t rate_us = 10000;
    BNO08x_Set_Feature(REPORT_ID_ACCEL, rate_us);
    BNO08x_Set_Feature(REPORT_ID_GYRO, rate_us);
    BNO08x_Set_Feature(REPORT_ID_MAG, rate_us);
    BNO08x_Set_Feature(REPORT_ID_ROT_VEC, rate_us);
    // Enable dynamic calibration
    // BNO08x_Calibrate(CALIB_ENABLE_ALL);

    return true;
}