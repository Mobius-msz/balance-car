#include "stm32f4xx.h"

/*保存上次读到的计数值，用来算增量*/
static uint16_t Encoder_LastL = 0;
static uint16_t Encoder_LastR = 0;

/*编码器方向修正：如果向前推车时读数为负，把对应的宏改成 -1*/
#define ENCODER_L_DIR	(+1)
#define ENCODER_R_DIR	(+1)

/**
  * 函    数：编码器初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：左编码器 TIM2（PA0/PA1，AF1）
  *           右编码器 TIM3（PA6/PA7，AF2）
  *           都配置为编码器模式3（TI1 和 TI2 都计数，四倍频）
  */
void Encoder_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseInitStructure;
	TIM_ICInitTypeDef TIM_ICInitStructure;
	
	/*开启时钟*/
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM3, ENABLE);
	
	/*---- 左编码器 PA0 / PA1 ----*/
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;			/*上拉，防止悬空误计数*/
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_TIM2);
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF_TIM2);
	
	/*---- 右编码器 PA6 / PA7 ----*/
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF_TIM3);
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource7, GPIO_AF_TIM3);
	
	/*========== TIM2 时基（编码器模式下主要用 ARR 和 CNT）==========*/
	TIM_TimeBaseInitStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseInitStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInitStructure.TIM_Period = 65536 - 1;		/*ARR 拉满，16 位计数*/
	TIM_TimeBaseInitStructure.TIM_Prescaler = 1 - 1;		/*不分频*/
	TIM_TimeBaseInitStructure.TIM_RepetitionCounter = 0;
	TIM_TimeBaseInit(TIM2, &TIM_TimeBaseInitStructure);
	
	/*输入捕获通道1、2*/
	TIM_ICStructInit(&TIM_ICInitStructure);					/*先给默认值*/
	TIM_ICInitStructure.TIM_ICFilter = 0xF;					/*输入滤波，抗抖动*/
	
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;
	TIM_ICInit(TIM2, &TIM_ICInitStructure);
	
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;
	TIM_ICInit(TIM2, &TIM_ICInitStructure);
	
	/*配置为编码器接口模式3*/
	TIM_EncoderInterfaceConfig(TIM2, TIM_EncoderMode_TI12,
	                           TIM_ICPolarity_Rising, TIM_ICPolarity_Falling);
	
	/*清零并启动*/
	TIM_SetCounter(TIM2, 0);
	TIM_Cmd(TIM2, ENABLE);
	
	/*========== TIM3 时基（配置同上）==========*/
	TIM_TimeBaseInitStructure.TIM_Period = 65536 - 1;
	TIM_TimeBaseInitStructure.TIM_Prescaler = 1 - 1;
	TIM_TimeBaseInit(TIM3, &TIM_TimeBaseInitStructure);
	
	TIM_ICStructInit(&TIM_ICInitStructure);
	TIM_ICInitStructure.TIM_ICFilter = 0xF;
	
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_1;
	TIM_ICInit(TIM3, &TIM_ICInitStructure);
	
	TIM_ICInitStructure.TIM_Channel = TIM_Channel_2;
	TIM_ICInit(TIM3, &TIM_ICInitStructure);
	
	TIM_EncoderInterfaceConfig(TIM3, TIM_EncoderMode_TI12,
	                           TIM_ICPolarity_Rising, TIM_ICPolarity_Falling);
	
	TIM_SetCounter(TIM3, 0);
	TIM_Cmd(TIM3, ENABLE);
	
	/*记录初值*/
	Encoder_LastL = (uint16_t)TIM_GetCounter(TIM2);
	Encoder_LastR = (uint16_t)TIM_GetCounter(TIM3);
}

/**
  * 函    数：获取左编码器增量（两次调用之间的计数变化）
  * 参    数：无
  * 返 回 值：增量，正负表示方向
  * 说    明：16 位减法会自动处理计数器溢出，不需要额外判断
  */
int16_t Encoder_GetLeft(void)
{
	uint16_t Now = (uint16_t)TIM_GetCounter(TIM2);
	int16_t Delta = (int16_t)(Now - Encoder_LastL);
	Encoder_LastL = Now;
	return (int16_t)(Delta * ENCODER_L_DIR);
}

/**
  * 函    数：获取右编码器增量
  * 参    数：无
  * 返 回 值：增量
  */
int16_t Encoder_GetRight(void)
{
	uint16_t Now = (uint16_t)TIM_GetCounter(TIM3);
	int16_t Delta = (int16_t)(Now - Encoder_LastR);
	Encoder_LastR = Now;
	return (int16_t)(Delta * ENCODER_R_DIR);
}

