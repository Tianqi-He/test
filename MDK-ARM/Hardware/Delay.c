#include "main.h"

void Systick_CountMode(void)
{
    SysTick->LOAD = 0xFFFFFF - 1;
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_ENABLE_Msk;
}

/**
  * @brief  微秒级延时
  * @param  xus 延时时长，范围：0~某个值（受限于定时器溢出等情况）
  * @retval 无
  */
void Delay_us(uint32_t xus)
{
    // 系统时钟频率为168MHz，1us需要计数168次
    SysTick->LOAD = 168 * xus; 
    SysTick->VAL = 0x00;                   
    SysTick->CTRL = 0x00000005;            // 设置时钟源为HCLK，启动定时器
    while (!(SysTick->CTRL & 0x00010000)); 
    SysTick->CTRL = 0x00000004;            // 关闭定时器
}

/**
  * @brief  毫秒级延时
  * @param  xms 延时时长，范围：0~4294967295
  * @retval 无
  */
void Delay_ms(uint32_t xms)
{
    while (xms--)
    {
        Delay_us(1000);
    }
}

/**
  * @brief  秒级延时
  * @param  xs 延时时长，范围：0~4294967295
  * @retval 无
  */
void Delay_s(uint32_t xs)
{
    while (xs--)
    {
        Delay_ms(1000);
    }
}

/*******非嘀嗒定时器延时********/
void delay_us(uint16_t time)
{    
   uint16_t i=0;  
   while(time--)
   {
      i=10;
      while(i--) ;    
   }
}
//毫秒级的延时
void delay_ms(uint16_t time)
{    
   uint16_t i=0;  
   while(time--)
   {
      i=12000;
      while(i--) ;    
   }
}
