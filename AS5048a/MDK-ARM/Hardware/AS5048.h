#ifndef __AS5048_H__
#define __AS5048_H__

#include "spi.h"
#include "math.h"

#define Com_Ang     0xFFFF
#define _2PI       6.28318530718f
#define __AS5048A2_CS_ENABLE() HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET)
#define __AS5048A2_CS_DISABLE() HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET)

uint16_t SPI_AS5048A_ReadData(void);
float GetAngle_NoTrack(void);
float GetAngle(void);

#endif
