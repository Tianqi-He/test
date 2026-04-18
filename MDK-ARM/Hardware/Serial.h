#ifndef __SERIAL_H
#define __SERIAL_H

#include "main.h"
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <ctype.h> // ÓÃÓÚ isdigit º¯Êý

typedef struct
{
    float Cx;
    float Cy;
    uint8_t stay_flag;
} rdk_DATA_TypeDef;

enum
{
    //??
    POSITION = 0,
    //??
    SPEED = 1,
    //??
    ANGLE = 2,
    //??
    STOP = 3,
    //??
    FORWARD = 4,
    //??
    BACK = 5,
    //??
    TURN_LEFT = 6,
    //??
    TURN_RIGHT = 7,
    Kp_pos = 8,
    Ki_pos = 9,
    Kd_pos = 10,
    Kp_spe = 11,
    Ki_spe = 12,
    Kd_spe = 13,
    Kvff = 14,
    
    NUM_OF_ENUM
};

extern uint8_t rx_byte;
extern uint8_t rx_finished;
extern float serial_data[NUM_OF_ENUM + 1];
extern rdk_DATA_TypeDef rdk_DATA;

void rdk_Init(void);
void Serial_Init(void);
void Serial_Get_Data(void);
float Rx_Data_Enabled(void); // ??????

#endif
