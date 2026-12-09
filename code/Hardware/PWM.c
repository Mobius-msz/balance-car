#include "stm32f4xx.h"

/**
  * 函    数：PWM初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：使用 TIM1 的通道1（PA8）和通道3（PA10）输出 PWM
  *           1. 开启 GPIOA、TIM1 时钟
  *           2. PA8、PA10 配置为复用推挽，复用号 AF1（TIM1）
  *           3. 时基单元：168MHz / 168 = 1MHz，计数 1000 = 1kHz
  *           4. 输出比较：PWM 模式1
  *           5. 高级定时器必须使能 MOE，否则没有波形
  *           比较值范围：0~1000，1000 表示 100% 占空比
  */
void PWM_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	TIM_OCInitTypeDef TIM_OCInitStructure;
	
	/*开启时钟*/
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
	
	/*PA8、PA10 复用推挽输出*/
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;			/*复用模式*/
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;			/*推挽*/
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_10;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	/*配置复用号：PA8 和 PA10 都映射到 TIM1（AF1）*/
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource8, GPIO_AF_TIM1);
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_TIM1);
	
	/*时基单元*/
	TIM_InternalClockConfig(TIM1);
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_Period = 1000 - 1;				/*ARR：1kHz*/
	TIM_TimeBaseInitStructure.TIM_Prescaler = 168 - 1;				/*PSC：168MHz→1MHz*/
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;			/*高级定时器必须赋 0*/
	TIM_TimeBaseInit(TIM1, &TIM_TimeBaseInitStructure);
	
	/*输出比较通道1*/
	TIM_OCStructInit(&TIM_OCInitStructure);							/*先给所有成员默认值*/
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;				/*PWM 模式1*/
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;		/*高电平有效*/
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;	/*输出使能*/
	TIM_OCInitStructure.TIM_Pulse = 0;								/*初始比较值*/
	TIM_OC1Init(TIM1, &TIM_OCInitStructure);
	
	/*输出比较通道3*/
	TIM_OCStructInit(&TIM_OCInitStructure);
	TIM_OCInitStructure.TIM_OCMode = TIM_OCMode_PWM1;
	TIM_OCInitStructure.TIM_OCPolarity = TIM_OCPolarity_High;
	TIM_OCInitStructure.TIM_OutputState = TIM_OutputState_Enable;
	TIM_OCInitStructure.TIM_Pulse = 0;
	TIM_OC3Init(TIM1, &TIM_OCInitStructure);
	
	/*使能预装载（改 CCR 时不会立即生效，等下一个周期，避免毛刺）*/
	TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
	TIM_OC3PreloadConfig(TIM1, TIM_OCPreload_Enable);
	
	/*高级定时器必须使能主输出*/
	TIM_CtrlPWMOutputs(TIM1, ENABLE);
	
	/*启动定时器*/
	TIM_Cmd(TIM1, ENABLE);
}

/**
  * 函    数：设置通道1的比较值（PA8，左电机）
  * 参    数：Compare 比较值，范围 0~1000
  * 返 回 值：无
  */
void PWM_SetCompare1(uint16_t Compare)
{
	if (Compare > 1000) { Compare = 1000; }
	TIM_SetCompare1(TIM1, Compare);
}

/**
  * 函    数：设置通道3的比较值（PA10，右电机）
  * 参    数：Compare 比较值，范围 0~1000
  * 返 回 值：无
  */
void PWM_SetCompare3(uint16_t Compare)
{
	if (Compare > 1000) { Compare = 1000; }
	TIM_SetCompare3(TIM1, Compare);
}


