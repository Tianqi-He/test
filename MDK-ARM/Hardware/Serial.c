#include "Serial.h"
#include "usart.h"
#include "Tracking.h"
#include <stdio.h> // 包含标准输入输出头文件


// 接收的数据包
uint8_t data_package[100];
// 接收到的一字节
uint8_t rx_byte;
// 串口接收到数据的序号
uint8_t id_flag = 0;
// 串口接收的数据长度
uint8_t data_length;
// 一段数据接收完毕标志位，为1时接收完成，需手动复位
uint8_t rx_finished;

// 串口接收到的数据
float serial_data[NUM_OF_ENUM + 1];

#define rdk_Size	100


rdk_DATA_TypeDef rdk_DATA;

uint8_t rdk_buff[rdk_Size];

void rdk_Init(void)
{
	HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rdk_buff, rdk_Size);
}


void Serial_Init(void)
{
    HAL_UART_Receive_IT(&huart5, &rx_byte, 1);
}

void Serial_Get_Data(void)
{
    // 防止指针越界
    if (id_flag > NUM_OF_ENUM)
    {
        id_flag = 0;
        printf("ID错误");
    }

    serial_data[id_flag] = Rx_Data_Enabled();
    // 数据接收完成进行复位
    rx_finished = 0;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) // 串口接受中断回调函数
{
    static uint8_t rx_state = 0;
    static uint8_t rx_length = 0;

    // VOFA+串口调试中断,发送格式为如"#P1=%.2f!"
    if (huart->Instance == UART5)
    {
        if (rx_state == 0 && rx_byte == '#') // #
        {
            rx_state = 1;
        }
        else if (rx_state == 1 && rx_byte == 'P') // P
        {
            rx_state = 2;
        }
        else if (rx_state == 2)
        {
            id_flag = rx_byte - '0'; // 发送过来的阿拉伯数字都为ASCLL码，需转换
            rx_state = 3;
        }
        else if (rx_state == 3 && rx_byte == '=') //=
        {
            rx_state = 4;
        }
        else if (rx_state == 4)
        {
            if (rx_byte == '!') //! 帧尾
            {
                data_length = rx_length; // 获取数据长度
                rx_length = 0;
                rx_state = 0;
                rx_finished = 1;
            }
            else
            {
                data_package[rx_length++] = rx_byte;
            }
        }

        HAL_UART_Receive_IT(&huart5, &rx_byte, 1);
    }
}

/**
 * @brief 函数功能：返回串口接收处理后的数据
 * @note
 */
float Rx_Data_Enabled(void) // 处理后的数据
{
    float data = 0;
    uint8_t dot_flag = 0; // 判断小数点
    int8_t sign = 1;      // 判断符号正负
    uint8_t num_after_dot = 1;
    uint8_t data_after_dot;
    for (uint8_t i = 0; i < data_length; i++)
    {
        if (data_package[i] == 0x2D) // 第一位为负号
        {
            sign = -1;
            continue;
        }
        if (dot_flag == 0) // 未遇到小数点
        {
            if (data_package[i] == 0x2E)
            {
                dot_flag = 1;
            }
            else
            {
                data = data * 10 + data_package[i] - 48;
            }
        }
        else
        {
            data_after_dot = (data_package[i] - 48);
            for (uint8_t j = 0; j < num_after_dot; j++)
            {
                data_after_dot = data_after_dot / 10.0;
            }
            data = data + data_after_dot;
            num_after_dot++;
        }
    }
    return data * sign;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if (huart->Instance == USART1)
    {
        HAL_UART_DMAStop(&huart1); // 把DMA接收停掉，防止DMA接收速度过快导致中断重入，数据被覆写
        // 校验帧头和校验和
        if(rdk_buff[0] == 0xAA)
        {
            // 解析float类型的x和y坐标
            memcpy(&rdk_DATA.Cx, &rdk_buff[1], sizeof(float));
            memcpy(&rdk_DATA.Cy, &rdk_buff[5], sizeof(float));
            rdk_DATA.stay_flag = rdk_buff[9];
        }
    }
	HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rdk_buff, rdk_Size); // 接收完毕后重开空闲DMA接收
	
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
   if (HAL_UART_GetError(huart) & HAL_UART_ERROR_PE)
   { /*!< Parity error            */
       // 奇偶校验错误
       __HAL_UART_CLEAR_PEFLAG(huart);
   }
   else if (HAL_UART_GetError(huart) & HAL_UART_ERROR_NE)
   { /*!< Noise error             */
       // 噪声错误
       __HAL_UART_CLEAR_NEFLAG(huart);
   }
   else if (HAL_UART_GetError(huart) & HAL_UART_ERROR_FE)
   { /*!< Frame error             */
       // 帧格式错误
       __HAL_UART_CLEAR_FEFLAG(huart);
   }
   else if (HAL_UART_GetError(huart) & HAL_UART_ERROR_ORE)
   { /*!< Overrun error           */
       // 数据太多串口来不及接收错误
       __HAL_UART_CLEAR_OREFLAG(huart);
   }

   if (huart->Instance == USART1)
   {
    //    memset(rx_Buffer_Stepmotor, 0, BUFF_SIZE);
	    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rdk_buff, rdk_Size);
   }
}

int fputc(int ch, FILE *f)
{
    // 采用轮询方式发送1字节数据，超时时间设置为无限等待
    HAL_UART_Transmit(&huart5, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}

int fgetc(FILE *f)
{
    uint8_t ch;
    // 采用轮询方式接收 1字节数据，超时时间设置为无限等待
    HAL_UART_Receive(&huart5, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
    return ch;
}
