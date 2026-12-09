#include "stm32f4xx.h"
#include "PWM.h"

/**
  * 函    数：电机初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：DRV8871 驱动
  *           IN1 接 PWM（PA8/PA10），IN2 接方向（PA9/PB6）
  *           IN2 = 0 → 正转，占空比 = PWM
  *           IN2 = 1 → 反转，占空比 = |PWM|
  */
void Motor_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	/*初始化 PWM（PA8、PA10）*/
	PWM_Init();
	
	/*开启 GPIOA、GPIOB 时钟*/
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB, ENABLE);
	
	/*PA9、PB6 方向引脚，推挽输出*/
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	/*默认正转方向*/
	GPIO_ResetBits(GPIOA, GPIO_Pin_9);
	GPIO_ResetBits(GPIOB, GPIO_Pin_6);
	
	/*占空比清零*/
	PWM_SetCompare1(0);
	PWM_SetCompare3(0);
}

/**
  * 函    数：设置两个电机的 PWM
  * 参    数：Left  左电机，-1000~1000（负数表示反转）
  *           Right 右电机，-1000~1000
  * 返 回 值：无
  */
void Motor_SetPWM(int16_t Left, int16_t Right)
{
	/*左电机*/
	if (Left >= 0)								/*正转*/
	{
		GPIO_ResetBits(GPIOA, GPIO_Pin_9);		/*PA9 = 0*/
		PWM_SetCompare1((uint16_t)Left);
	}
	else										/*反转*/
	{
		GPIO_SetBits(GPIOA, GPIO_Pin_9);		/*PA9 = 1*/
		PWM_SetCompare1((uint16_t)(-Left));
	}
	
	/*右电机*/
	if (Right >= 0)
	{
		GPIO_ResetBits(GPIOB, GPIO_Pin_6);		/*PB6 = 0*/
		PWM_SetCompare3((uint16_t)Right);
	}
	else
	{
		GPIO_SetBits(GPIOB, GPIO_Pin_6);		/*PB6 = 1*/
		PWM_SetCompare3((uint16_t)(-Right));
	}
}

/**
  * 函    数：电机停止（占空比 0，惯性滑行）
  */
void Motor_Stop(void)
{
	PWM_SetCompare1(0);
	PWM_SetCompare3(0);
}

