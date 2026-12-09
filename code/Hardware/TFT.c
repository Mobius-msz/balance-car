#include "stm32f4xx.h"
#include "TFT.h"
#include "Delay.h"

/*引脚定义（改板子时只需要改这里）*/
#define TFT_CS_PIN		GPIO_Pin_4		/*PC4*/
#define TFT_DC_PIN		GPIO_Pin_5		/*PC5*/
#define TFT_RST_PIN		GPIO_Pin_6		/*PC6*/
#define TFT_BL_PIN		GPIO_Pin_7		/*PC7*/

#define TFT_W			240
#define TFT_H			320

/*==================== 底层驱动 ====================*/

/**
  * 函    数：TFT 控制引脚初始化（CS/DC/RST/BL）
  * 参    数：无
  * 返 回 值：无
  */
static void TFT_GPIO_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_Pin = TFT_CS_PIN | TFT_DC_PIN | TFT_RST_PIN | TFT_BL_PIN;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_Init(GPIOC, &GPIO_InitStructure);
	
	/*初始状态：CS 高（不选中），RST 高（不复位），DC 低，BL 低（背光亮，低有效）*/
	GPIO_SetBits(GPIOC, TFT_CS_PIN | TFT_RST_PIN);
	GPIO_ResetBits(GPIOC, TFT_DC_PIN | TFT_BL_PIN);
}

/**
  * 函    数：SPI2 初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：SCK = PB13，MISO = PB14，MOSI = PB15，AF5
  *           模式3（CPOL=1, CPHA=1），8 分频 → 42MHz/8 = 5.25MHz
  *           ⚠️ 必须软件管理 NSS（NSS = SPI_NSS_Soft），否则会进 MODF 错误
  */
static void TFT_SPI_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	SPI_InitTypeDef SPI_InitStructure;
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI2, ENABLE);
	
	/*PB13/14/15 复用推挽*/
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	GPIO_PinAFConfig(GPIOB, GPIO_PinSource13, GPIO_AF_SPI2);
	GPIO_PinAFConfig(GPIOB, GPIO_PinSource14, GPIO_AF_SPI2);
	GPIO_PinAFConfig(GPIOB, GPIO_PinSource15, GPIO_AF_SPI2);
	
	/*SPI 参数*/
	SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;	/*双线全双工*/
	SPI_InitStructure.SPI_Mode = SPI_Mode_Master;						/*主机*/
	SPI_InitStructure.SPI_DataSize = SPI_DataSize_8b;					/*8 位*/
	SPI_InitStructure.SPI_CPOL = SPI_CPOL_High;							/*模式3：空闲高*/
	SPI_InitStructure.SPI_CPHA = SPI_CPHA_2Edge;						/*模式3：第二个边沿采样*/
	SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;							/*软件 NSS*/
	SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_8;	/*42MHz/8 = 5.25MHz*/
	SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;					/*高位先发*/
	SPI_InitStructure.SPI_CRCPolynomial = 7;
	SPI_Init(SPI2, &SPI_InitStructure);
	
	SPI_Cmd(SPI2, ENABLE);
}

/**
  * 函    数：SPI 交换一个字节（发送同时接收）
  * 参    数：Byte 要发送的字节
  * 返 回 值：接收到的字节
  */
static uint8_t TFT_SPI_Swap(uint8_t Byte)
{
	while (SPI_I2S_GetFlagStatus(SPI2, SPI_I2S_FLAG_TXE) == RESET);
	SPI_I2S_SendData(SPI2, Byte);
	while (SPI_I2S_GetFlagStatus(SPI2, SPI_I2S_FLAG_RXNE) == RESET);
	return (uint8_t)SPI_I2S_ReceiveData(SPI2);
}

/**
  * 函    数：写命令
  * 参    数：Cmd 命令字节
  * 返 回 值：无
  */
static void TFT_WriteCmd(uint8_t Cmd)
{
	GPIO_ResetBits(GPIOC, TFT_CS_PIN);		/*CS = 0*/
	GPIO_ResetBits(GPIOC, TFT_DC_PIN);		/*DC = 0，命令*/
	TFT_SPI_Swap(Cmd);
	GPIO_SetBits(GPIOC, TFT_CS_PIN);		/*CS = 1*/
}

/**
  * 函    数：写数据（1 字节）
  * 参    数：Data 数据字节
  * 返 回 值：无
  */
static void TFT_WriteData(uint8_t Data)
{
	GPIO_ResetBits(GPIOC, TFT_CS_PIN);
	GPIO_SetBits(GPIOC, TFT_DC_PIN);		/*DC = 1，数据*/
	TFT_SPI_Swap(Data);
	GPIO_SetBits(GPIOC, TFT_CS_PIN);
}

/**
  * 函    数：写数据（2 字节，用于坐标/颜色）
  * 参    数：Data 16 位数据
  * 返 回 值：无
  */
static void TFT_WriteData16(uint16_t Data)
{
	GPIO_ResetBits(GPIOC, TFT_CS_PIN);
	GPIO_SetBits(GPIOC, TFT_DC_PIN);
	TFT_SPI_Swap((uint8_t)(Data >> 8));
	TFT_SPI_Swap((uint8_t)Data);
	GPIO_SetBits(GPIOC, TFT_CS_PIN);
}

/**
  * 函    数：设置显示窗口
  * 参    数：x1,y1 左上角坐标；x2,y2 右下角坐标
  * 返 回 值：无
  */
static void TFT_SetWindow(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2)
{
	TFT_WriteCmd(0x2A);			/*列地址设置*/
	TFT_WriteData16(x1);
	TFT_WriteData16(x2);
	
	TFT_WriteCmd(0x2B);			/*行地址设置*/
	TFT_WriteData16(y1);
	TFT_WriteData16(y2);
}

/*==================== 5x7 ASCII 字库 ====================*/

static const uint8_t TFT_Font5x7[95][5] = {
	0x00,0x00,0x00,0x00,0x00, 0x00,0x00,0x5F,0x00,0x00, 0x00,0x07,0x00,0x07,0x00,
	0x14,0x7F,0x14,0x7F,0x14, 0x24,0x2A,0x7F,0x2A,0x12, 0x23,0x13,0x08,0x64,0x62,
	0x36,0x49,0x55,0x22,0x50, 0x00,0x05,0x03,0x00,0x00, 0x00,0x1C,0x22,0x41,0x00,
	0x00,0x41,0x22,0x1C,0x00, 0x14,0x08,0x3E,0x08,0x14, 0x08,0x08,0x3E,0x08,0x08,
	0x00,0x50,0x30,0x00,0x00, 0x08,0x08,0x08,0x08,0x08, 0x00,0x60,0x60,0x00,0x00,
	0x20,0x10,0x08,0x04,0x02, 0x3E,0x51,0x49,0x45,0x3E, 0x00,0x42,0x7F,0x40,0x00,
	0x42,0x61,0x51,0x49,0x46, 0x21,0x41,0x45,0x4B,0x31, 0x18,0x14,0x12,0x7F,0x10,
	0x27,0x45,0x45,0x45,0x39, 0x3C,0x4A,0x49,0x49,0x30, 0x01,0x71,0x09,0x05,0x03,
	0x36,0x49,0x49,0x49,0x36, 0x06,0x49,0x49,0x29,0x1E, 0x00,0x36,0x36,0x00,0x00,
	0x00,0x56,0x36,0x00,0x00, 0x08,0x14,0x22,0x41,0x00, 0x14,0x14,0x14,0x14,0x14,
	0x00,0x41,0x22,0x14,0x08, 0x02,0x01,0x51,0x09,0x06, 0x32,0x49,0x79,0x41,0x3E,
	0x7E,0x11,0x11,0x11,0x7E, 0x7F,0x49,0x49,0x49,0x36, 0x3E,0x41,0x41,0x41,0x22,
	0x7F,0x41,0x41,0x22,0x1C, 0x7F,0x49,0x49,0x49,0x41, 0x7F,0x09,0x09,0x09,0x01,
	0x3E,0x41,0x49,0x49,0x7A, 0x7F,0x08,0x08,0x08,0x7F, 0x00,0x41,0x7F,0x41,0x00,
	0x20,0x40,0x41,0x3F,0x01, 0x7F,0x08,0x14,0x22,0x41, 0x7F,0x40,0x40,0x40,0x40,
	0x7F,0x02,0x0C,0x02,0x7F, 0x7F,0x04,0x08,0x10,0x7F, 0x3E,0x41,0x41,0x41,0x3E,
	0x7F,0x09,0x09,0x09,0x06, 0x3E,0x41,0x51,0x21,0x5E, 0x7F,0x09,0x19,0x29,0x46,
	0x46,0x49,0x49,0x49,0x31, 0x01,0x01,0x7F,0x01,0x01, 0x3F,0x40,0x40,0x40,0x3F,
	0x1F,0x20,0x40,0x20,0x1F, 0x3F,0x40,0x38,0x40,0x3F, 0x63,0x14,0x08,0x14,0x63,
	0x07,0x08,0x70,0x08,0x07, 0x61,0x51,0x49,0x45,0x43, 0x00,0x7F,0x41,0x41,0x00,
	0x02,0x04,0x08,0x10,0x20, 0x00,0x41,0x41,0x7F,0x00, 0x04,0x02,0x01,0x02,0x04,
	0x40,0x40,0x40,0x40,0x40, 0x00,0x01,0x02,0x04,0x00, 0x20,0x54,0x54,0x54,0x78,
	0x7F,0x48,0x44,0x44,0x38, 0x38,0x44,0x44,0x44,0x20, 0x38,0x44,0x44,0x48,0x7F,
	0x38,0x54,0x54,0x54,0x18, 0x08,0x7E,0x09,0x01,0x02, 0x0C,0x52,0x52,0x52,0x3E,
	0x7F,0x08,0x04,0x04,0x78, 0x00,0x44,0x7D,0x40,0x00, 0x20,0x40,0x44,0x3D,0x00,
	0x7F,0x10,0x28,0x44,0x00, 0x00,0x41,0x7F,0x40,0x00, 0x7C,0x04,0x18,0x04,0x78,
	0x7C,0x08,0x04,0x04,0x78, 0x38,0x44,0x44,0x44,0x38, 0x7C,0x14,0x14,0x14,0x08,
	0x08,0x14,0x14,0x18,0x7C, 0x7C,0x08,0x04,0x04,0x08, 0x48,0x54,0x54,0x54,0x20,
	0x04,0x3F,0x44,0x40,0x20, 0x3C,0x40,0x40,0x20,0x7C, 0x1C,0x20,0x40,0x20,0x1C,
	0x3C,0x40,0x30,0x40,0x3C, 0x44,0x28,0x10,0x28,0x44, 0x0C,0x50,0x50,0x50,0x3C,
	0x44,0x64,0x54,0x4C,0x44, 0x00,0x08,0x36,0x41,0x00, 0x00,0x00,0x7F,0x00,0x00,
	0x00,0x41,0x36,0x08,0x00, 0x08,0x04,0x08,0x10,0x08
};

/*==================== 上层显示函数 ====================*/

/**
  * 函    数：TFT 初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：命令只做最少的一组（软复位、睡眠退出、颜色格式、方向、开显示）
  *           加太多电源/伽马命令容易花屏，这块屏实测精简命令最稳
  */
void TFT_Init(void)
{
	/*引脚和 SPI 初始化*/
	TFT_GPIO_Init();
	TFT_SPI_Init();
	
	/*硬件复位*/
	GPIO_ResetBits(GPIOC, TFT_RST_PIN);
	Delay_ms(20);
	GPIO_SetBits(GPIOC, TFT_RST_PIN);
	Delay_ms(120);
	
	/*软复位*/
	TFT_WriteCmd(0x01);
	Delay_ms(50);
	
	/*退出睡眠*/
	TFT_WriteCmd(0x11);
	Delay_ms(120);
	
	/*像素格式：16 位 RGB565*/
	TFT_WriteCmd(0x3A);
	TFT_WriteData(0x55);
	Delay_ms(10);
	
	/*显示方向*/
	TFT_WriteCmd(0x36);
	TFT_WriteData(0x00);
	Delay_ms(10);
	
	/*反色开（这块屏需要）*/
	TFT_WriteCmd(0x21);
	Delay_ms(10);
	
	/*开显示*/
	TFT_WriteCmd(0x29);
	Delay_ms(20);
}

/**
  * 函    数：整屏填充
  * 参    数：Color 颜色
  * 返 回 值：无
  */
void TFT_Clear(uint16_t Color)
{
	uint32_t i, n;
	uint8_t Hi = (uint8_t)(Color >> 8);
	uint8_t Lo = (uint8_t)Color;
	
	TFT_SetWindow(0, 0, TFT_W - 1, TFT_H - 1);
	TFT_WriteCmd(0x2C);					/*开始写显存*/
	
	GPIO_ResetBits(GPIOC, TFT_CS_PIN);
	GPIO_SetBits(GPIOC, TFT_DC_PIN);
	
	n = (uint32_t)TFT_W * TFT_H;
	for (i = 0; i < n; i ++)
	{
		TFT_SPI_Swap(Hi);
		TFT_SPI_Swap(Lo);
	}
	
	GPIO_SetBits(GPIOC, TFT_CS_PIN);
}

/**
  * 函    数：显示一个字符
  * 参    数：x, y    左上角坐标
  *           Char    字符（ASCII 32~126）
  *           Color   前景色
  *           Back    背景色
  *           Size    字号（1=5x7，2=10x14，3=15x21）
  * 返 回 值：无
  */
static void TFT_ShowChar(uint16_t x, uint16_t y, char Char, uint16_t Color, uint16_t Back, uint8_t Size)
{
	uint8_t i, j;
	uint8_t Data;
	
	if (Char < 32 || Char > 126) { Char = ' '; }
	
	TFT_SetWindow(x, y, x + 6 * Size - 1, y + 7 * Size - 1);
	TFT_WriteCmd(0x2C);
	
	GPIO_ResetBits(GPIOC, TFT_CS_PIN);
	GPIO_SetBits(GPIOC, TFT_DC_PIN);
	
	for (i = 0; i < 7 * Size; i ++)				/*7 行*/
	{
		Data = TFT_Font5x7[Char - 32][i / Size];	/*取这一行的 5 位数据*/
		
		for (j = 0; j < 5 * Size; j ++)			/*5 列*/
		{
			if (Data & (1U << (i / Size)))
			{
				TFT_SPI_Swap((uint8_t)(Color >> 8));
				TFT_SPI_Swap((uint8_t)Color);
			}
			else
			{
				TFT_SPI_Swap((uint8_t)(Back >> 8));
				TFT_SPI_Swap((uint8_t)Back);
			}
		}
		
		/*字符右侧留 Size 列空隙*/
		for (j = 0; j < Size; j ++)
		{
			TFT_SPI_Swap((uint8_t)(Back >> 8));
			TFT_SPI_Swap((uint8_t)Back);
		}
	}
	
	GPIO_SetBits(GPIOC, TFT_CS_PIN);
}

/**
  * 函    数：显示字符串
  * 参    数：x, y    左上角坐标
  *           String  字符串
  *           Color   颜色
  *           Size    字号
  * 返 回 值：无
  */
void TFT_ShowString(uint16_t x, uint16_t y, char *String, uint16_t Color, uint8_t Size)
{
	uint16_t i;
	for (i = 0; String[i] != '\0'; i ++)
	{
		TFT_ShowChar(x + i * 6 * Size, y, String[i], Color, TFT_BLACK, Size);
	}
}

/**
  * 函    数：显示整数
  * 参    数：x, y    左上角坐标
  *           Number  数字
  *           Len     显示位数
  *           Color   颜色
  *           Size    字号
  * 返 回 值：无
  */
void TFT_ShowNum(uint16_t x, uint16_t y, int32_t Number, uint8_t Len, uint16_t Color, uint8_t Size)
{
	char String[12];
	uint8_t i;
	
	/*符号位*/
	if (Number < 0)
	{
		String[0] = '-';
		Number = -Number;
	}
	else
	{
		String[0] = ' ';
	}
	
	/*从低位往高位填数字*/
	for (i = 0; i < Len; i ++)
	{
		String[Len - i] = (char)('0' + Number % 10);
		Number /= 10;
	}
	String[Len + 1] = '\0';
	
	TFT_ShowString(x, y, String, Color, Size);
}

/**
  * 函    数：显示浮点数
  * 参    数：x, y    左上角坐标
  *           Number  数字
  *           IntLen  整数位数
  *           DecLen  小数位数
  *           Color   颜色
  *           Size    字号
  * 返 回 值：无
  */
void TFT_ShowFloatNum(uint16_t x, uint16_t y, float Number, uint8_t IntLen, uint8_t DecLen, uint16_t Color, uint8_t Size)
{
	char String[16];
	uint8_t i;
	int32_t IntPart;
	uint32_t DecPart;
	
	/*符号*/
	if (Number < 0)
	{
		String[0] = '-';
		Number = -Number;
	}
	else
	{
		String[0] = ' ';
	}
	
	/*拆整数和小数*/
	IntPart = (int32_t)Number;
	DecPart = (uint32_t)((Number - IntPart) * 1000000.0f);
	
	/*整数部分*/
	for (i = 0; i < IntLen; i ++)
	{
		String[IntLen - i] = (char)('0' + IntPart % 10);
		IntPart /= 10;
	}
	
	/*小数点*/
	String[IntLen + 1] = '.';
	
	/*小数部分*/
	for (i = 0; i < DecLen; i ++)
	{
		String[IntLen + 2 + i] = (char)('0' + (DecPart / 100000) % 10);
		DecPart = (DecPart % 100000) * 10;
	}
	String[IntLen + 2 + DecLen] = '\0';
	
	TFT_ShowString(x, y, String, Color, Size);
}

