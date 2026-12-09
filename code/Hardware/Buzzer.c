#include "stm32f4xx.h"
#include "Delay.h"

/**
  * 函    数：蜂鸣器初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：PC3 经 1kΩ 接 NPN 三极管基极，三极管驱动 5V 有源蜂鸣器
  *           所以 PC3 输出高电平 = 响
  */
void Buzzer_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	/*开启 GPIOC 时钟*/
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
	
	/*配置 PC3 为推挽输出*/
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
	GPIO_Init(GPIOC, &GPIO_InitStructure);
	
	/*默认不响*/
	GPIO_ResetBits(GPIOC, GPIO_Pin_3);
}

/**
  * 函    数：蜂鸣器响
  */
void Buzzer_ON(void)
{
	GPIO_SetBits(GPIOC, GPIO_Pin_3);
}

/**
  * 函    数：蜂鸣器停
  */
void Buzzer_OFF(void)
{
	GPIO_ResetBits(GPIOC, GPIO_Pin_3);
}

/**
  * 函    数：蜂鸣器响一段时间（阻塞式）
  * 参    数：ms 响的毫秒数
  */
void Buzzer_Beep(uint16_t ms)
{
	Buzzer_ON();
	Delay_ms(ms);
	Buzzer_OFF();
}

