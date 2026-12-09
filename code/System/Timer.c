#include "stm32f4xx.h"

/**
  * 函    数：定时中断初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：使用 TIM7，定时 1ms 中断一次
  *           1. 开启 TIM7 时钟（TIM7 在 APB1 上，定时器时钟 84MHz）
  *           2. 配置时基单元：84MHz / 84 = 1MHz，计数 1000 = 1ms
  *           3. 开启更新中断，配置 NVIC
  *           4. 启动定时器
  */
void Timer_Init(void)
{
	/*定义结构体变量*/
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;
	
	/*开启时钟*/
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);
	
	/*选择内部时钟*/
	TIM_InternalClockConfig(TIM7);
	
	/*配置时基单元*/
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;		/*时钟分频，不影响时基*/
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;	/*向上计数*/
	TIM_TimeBaseInitStructure.TIM_Period = 1000 - 1;				/*ARR，自动重装值*/
	TIM_TimeBaseInitStructure.TIM_Prescaler = 84 - 1;				/*PSC，预分频值*/
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;			/*重复计数，基本定时器用不到*/
	TIM_TimeBaseInit(TIM7, &TIM_TimeBaseInitStructure);
	
	/*清除更新标志，避免一上电就进一次中断*/
	TIM_ClearFlag(TIM7, TIM_FLAG_Update);
	
	/*开启更新中断*/
	TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);
	
	/*配置 NVIC*/
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);					/*2 位抢占，2 位响应*/
	NVIC_InitStructure.NVIC_IRQChannel = TIM7_IRQn;					/*TIM7 中断通道*/
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;					/*使能*/
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;		/*抢占优先级*/
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;				/*响应优先级*/
	NVIC_Init(&NVIC_InitStructure);
	
	/*启动定时器*/
	TIM_Cmd(TIM7, ENABLE);
}

/*
void TIM7_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM7, TIM_IT_Update) == SET)
	{
		//每 1ms 执行一次
		
		Key_Tick();		//驱动按键模块
		
		TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
	}
}
*/

