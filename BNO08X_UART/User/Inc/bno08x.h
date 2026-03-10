#ifndef _BNO08X_H_
#define _BNO08X_H_
#include <stdint.h>
typedef struct {
		uint16_t header;
		uint8_t index;
		float pitch;
		float roll;
		float yaw;
		float ax;
		float ay;
		float az;
} BNO085_Data_t;
void parseBNO085Data(uint8_t *buffer, BNO085_Data_t *data) ;
// void BNO085_Init(void) ;
#endif