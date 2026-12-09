#include "stm32f4xx.h"

/**
  * 函    数：微秒级延时
  * 参    数：us 要延时的微秒数
  * 返 回 值：无
  * 说    明：基于 168MHz 主频的软件延时
  *           循环次数 40 是实测值，如果换主频需要重新校准
  *           精度约 ±5%，用于 TFT/I2C 等不严格的场合足够
  */
void Delay_us(uint32_t us)
{
	uint32_t i, j;
	
	for (i = 0; i < us; i ++)
	{
		for (j = 0; j < 40; j ++) __NOP();
	}
}

/**
  * 函    数：毫秒级延时
  * 参    数：ms 要延时的毫秒数
  * 返 回 值：无
  */
void Delay_ms(uint32_t ms)
{
	uint32_t i, j;
	
	for (i = 0; i < ms; i ++)
	{
		for (j = 0; j < 40000; j ++) __NOP();
	}
}
