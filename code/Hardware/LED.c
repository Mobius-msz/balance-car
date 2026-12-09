#include "stm32f4xx.h"

/**
  * 函    数：LED初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：LED1 接 PB0，LED2 接 PB1
  *           LED 阳极经 330Ω 接 3V3，阴极接 IO
  *           所以 IO 输出低电平亮，高电平灭
  */
void LED_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	/*开启 GPIOB 时钟*/
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
	
	/*配置 PB0、PB1 为推挽输出*/
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;			/*输出模式*/
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;			/*推挽输出*/
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;	/*PB0、PB1*/
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;		/*无上下拉*/
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;		/*高速*/
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	/*默认熄灭（输出高电平）*/
	GPIO_SetBits(GPIOB, GPIO_Pin_0 | GPIO_Pin_1);
}

/**
  * 函    数：LED1 点亮（PB0 输出低电平）
  */
void LED1_ON(void)
{
	GPIO_ResetBits(GPIOB, GPIO_Pin_0);
}

/**
  * 函    数：LED1 熄灭
  */
void LED1_OFF(void)
{
	GPIO_SetBits(GPIOB, GPIO_Pin_0);
}

/**
  * 函    数：LED1 状态取反
  */
void LED1_Turn(void)
{
	if (GPIO_ReadOutputDataBit(GPIOB, GPIO_Pin_0) == 0)		/*当前是亮的*/
	{
		LED1_OFF();
	}
	else
	{
		LED1_ON();
	}
}

/**
  * 函    数：LED2 点亮（PB1 输出低电平）
  */
void LED2_ON(void)
{
	GPIO_ResetBits(GPIOB, GPIO_Pin_1);
}

/**
  * 函    数：LED2 熄灭
  */
void LED2_OFF(void)
{
	GPIO_SetBits(GPIOB, GPIO_Pin_1);
}

/**
  * 函    数：LED2 状态取反
  */
void LED2_Turn(void)
{
	if (GPIO_ReadOutputDataBit(GPIOB, GPIO_Pin_1) == 0)
	{
		LED2_OFF();
	}
	else
	{
		LED2_ON();
	}
}

