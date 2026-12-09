#include "stm32f4xx.h"
#include "Delay.h"

/*引脚定义：改板子时只改这里*/
#define MYI2C_SCL_PIN		GPIO_Pin_8		/*PB8*/
#define MYI2C_SDA_PIN		GPIO_Pin_9		/*PB9*/
#define MYI2C_GPIO			GPIOB

/**
  * 函    数：软件 I2C 初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：SCL、SDA 都配置为**开漏输出**
  *           开漏输出 = 只能主动拉低，拉高靠外部上拉电阻
  *           这是 I2C 总线的标准要求（避免多设备冲突）
  *           读取 SDA 时：先写 1 释放总线，再读输入寄存器
  */
void MyI2C_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	/*开启 GPIOB 时钟*/
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
	
	/*配置为开漏输出 + 上拉*/
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;		/*输出模式*/
	GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;		/*⭐ 开漏输出*/
	GPIO_InitStructure.GPIO_Pin = MYI2C_SCL_PIN | MYI2C_SDA_PIN;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;		/*⭐ 内部上拉*/
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(MYI2C_GPIO, &GPIO_InitStructure);
	
	/*初始状态：两根线都释放（高电平）*/
	GPIO_SetBits(MYI2C_GPIO, MYI2C_SCL_PIN | MYI2C_SDA_PIN);
}

/**
  * 函    数：写 SCL 电平
  * 参    数：BitValue 0=低电平，1=高电平（释放）
  */
void MyI2C_W_SCL(uint8_t BitValue)
{
	GPIO_WriteBit(MYI2C_GPIO, MYI2C_SCL_PIN, (BitAction)BitValue);
	Delay_us(2);			/*延时，控制 SCL 频率约 200kHz*/
}

/**
  * 函    数：写 SDA 电平
  */
void MyI2C_W_SDA(uint8_t BitValue)
{
	GPIO_WriteBit(MYI2C_GPIO, MYI2C_SDA_PIN, (BitAction)BitValue);
	Delay_us(2);
}

/**
  * 函    数：读 SDA 电平
  * 返 回 值：0 或 1
  */
uint8_t MyI2C_R_SDA(void)
{
	uint8_t BitValue;
	BitValue = GPIO_ReadInputDataBit(MYI2C_GPIO, MYI2C_SDA_PIN);
	Delay_us(2);
	return BitValue;
}

/**
  * 函    数：I2C 起始条件
  * 说    明：SCL 高电平期间，SDA 由高变低
  */
void MyI2C_Start(void)
{
	MyI2C_W_SDA(1);			/*先释放 SDA*/
	MyI2C_W_SCL(1);			/*SCL 拉高*/
	MyI2C_W_SDA(0);			/*SDA 拉低 → 起始*/
	MyI2C_W_SCL(0);			/*SCL 拉低，准备发数据*/
}

/**
  * 函    数：I2C 终止条件
  * 说    明：SCL 高电平期间，SDA 由低变高
  */
void MyI2C_Stop(void)
{
	MyI2C_W_SDA(0);			/*先拉低 SDA*/
	MyI2C_W_SCL(1);			/*SCL 拉高*/
	MyI2C_W_SDA(1);			/*SDA 拉高 → 终止*/
}

/**
  * 函    数：发送一个字节
  * 参    数：Byte 要发送的字节
  * 说    明：高位先发，每次 SCL 高电平期间数据稳定
  */
void MyI2C_SendByte(uint8_t Byte)
{
	uint8_t i;
	for (i = 0; i < 8; i ++)
	{
		MyI2C_W_SDA(Byte & (0x80 >> i));		/*从最高位开始发*/
		MyI2C_W_SCL(1);							/*SCL 高，从机采样*/
		MyI2C_W_SCL(0);							/*SCL 低，准备下一位*/
	}
}

/**
  * 函    数：接收一个字节
  * 返 回 值：接收到的字节
  */
uint8_t MyI2C_ReceiveByte(void)
{
	uint8_t i, Byte = 0x00;
	
	MyI2C_W_SDA(1);			/*⭐ 释放 SDA，让从机驱动*/
	
	for (i = 0; i < 8; i ++)
	{
		MyI2C_W_SCL(1);						/*SCL 高，读数据*/
		if (MyI2C_R_SDA() == 1) { Byte |= (0x80 >> i); }
		MyI2C_W_SCL(0);						/*SCL 低*/
	}
	return Byte;
}

/**
  * 函    数：发送应答
  * 参    数：AckBit 0=应答(ACK)，1=非应答(NACK)
  */
void MyI2C_SendAck(uint8_t AckBit)
{
	MyI2C_W_SDA(AckBit);	/*拉低 = ACK，保持高 = NACK*/
	MyI2C_W_SCL(1);
	MyI2C_W_SCL(0);
}

/**
  * 函    数：接收应答
  * 返 回 值：0=收到应答(ACK)，1=未应答(NACK)
  */
uint8_t MyI2C_ReceiveAck(void)
{
	uint8_t AckBit;
	
	MyI2C_W_SDA(1);			/*释放 SDA，让从机应答*/
	MyI2C_W_SCL(1);			/*SCL 高，采样应答位*/
	AckBit = MyI2C_R_SDA();
	MyI2C_W_SCL(0);			/*SCL 低，结束应答*/
	
	return AckBit;
}

