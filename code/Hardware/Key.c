#include "stm32f4xx.h"

/*定义按键相关变量*/
static uint8_t Key_State[3] = {0, 0, 0};	/*按键状态：0=松开，1=按下*/
static uint8_t Key_Count[3] = {0, 0, 0};	/*消抖计数器*/
static uint8_t Key_Num = 0;					/*键码：1~3，0 表示无按键*/

/**
  * 函    数：按键初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：KEY1/2/3 接 PC0/PC1/PC2
  *           外部 10kΩ 上拉到 3V3，按下经 1kΩ 接 GND
  *           所以按下 = 低电平
  */
void Key_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	/*开启 GPIOC 时钟*/
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
	
	/*配置 PC0、PC1、PC2 为输入*/
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;			/*输入模式*/
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;			/*内部上拉（外部已有，双保险）*/
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOC, &GPIO_InitStructure);
}

/**
  * 函    数：按键扫描（需要每 1ms 调用一次）
  * 参    数：无
  * 返 回 值：无
  * 说    明：非阻塞式，用状态机 + 计数消抖
  *           检测到电平变化后，必须持续 20ms 才确认，避免抖动误判
  *           确认按下时把键码写入 Key_Num，等 Key_GetNum 读走后清零
  */
void Key_Tick(void)
{
	uint8_t i;
	uint8_t Level;
	
	for (i = 0; i < 3; i ++)
	{
		/*读取当前电平并取反：按下（低电平）→ 1，松开（高电平）→ 0*/
		Level = GPIO_ReadInputDataBit(GPIOC, (uint16_t)(1 << i)) ? 0 : 1;
		
		if (Key_State[i] == 0)					/*当前处于"松开"状态*/
		{
			if (Level == 1)						/*检测到按下电平*/
			{
				Key_Count[i] ++;
				if (Key_Count[i] >= 20)			/*持续 20ms，确认按下*/
				{
					Key_Count[i] = 0;
					Key_State[i] = 1;			/*切换到"按下"状态*/
					Key_Num = i + 1;			/*记录键码 1/2/3*/
				}
			}
			else								/*电平又回到松开，说明是抖动*/
			{
				Key_Count[i] = 0;
			}
		}
		else									/*当前处于"按下"状态*/
		{
			if (Level == 0)						/*检测到松开电平*/
			{
				Key_Count[i] ++;
				if (Key_Count[i] >= 20)			/*持续 20ms，确认松开*/
				{
					Key_Count[i] = 0;
					Key_State[i] = 0;			/*切换到"松开"状态*/
				}
			}
			else
			{
				Key_Count[i] = 0;
			}
		}
	}
}

/**
  * 函    数：获取键码
  * 参    数：无
  * 返 回 值：1/2/3 表示 KEY1/2/3 按下，0 表示无按键
  * 说    明：读走后自动清零，保证一次按下只返回一次
  */
uint8_t Key_GetNum(void)
{
	uint8_t Temp = Key_Num;
	Key_Num = 0;
	return Temp;
}


