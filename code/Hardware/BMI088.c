#include "stm32f4xx.h"
#include "BMI088.h"
#include "Delay.h"

/*片选引脚定义*/
#define ACC_CS_LOW()		GPIO_ResetBits(GPIOB, GPIO_Pin_12)		/*CSA 拉低，选中加速度计*/
#define ACC_CS_HIGH()		GPIO_SetBits(GPIOB, GPIO_Pin_12)
#define GYRO_CS_LOW()		GPIO_ResetBits(GPIOB, GPIO_Pin_5)		/*CSG 拉低，选中陀螺仪*/
#define GYRO_CS_HIGH()		GPIO_SetBits(GPIOB, GPIO_Pin_5)

/*灵敏度（量程决定）*/
#define ACC_SENS			10920.0f		/*±3g  →  10920 LSB/g*/
#define GYRO_SENS			65.6f			/*±500°/s → 65.6 LSB/(°/s)*/

/*==================== 底层：SPI + 片选 ====================*/

/**
  * 函    数：SPI2 初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：SCK=PB13、MISO=PB14、MOSI=PB15，AF5，模式3，5.25MHz
  *           ⚠️ 和 TFT 共用 SPI2，配置相同，重复初始化无害
  *           ⚠️ 必须软件 NSS（SPI_NSS_Soft），否则会进 MODF 错误
  */
static void BMI088_SPI_Init(void)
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
	
	/*SPI 参数：主机、8 位、模式3、8 分频*/
	SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
	SPI_InitStructure.SPI_Mode = SPI_Mode_Master;
	SPI_InitStructure.SPI_DataSize = SPI_DataSize_8b;
	SPI_InitStructure.SPI_CPOL = SPI_CPOL_High;
	SPI_InitStructure.SPI_CPHA = SPI_CPHA_2Edge;
	SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;
	SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_8;	/*42MHz/8 = 5.25MHz*/
	SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;
	SPI_InitStructure.SPI_CRCPolynomial = 7;
	SPI_Init(SPI2, &SPI_InitStructure);
	
	SPI_Cmd(SPI2, ENABLE);
}

/**
  * 函    数：SPI 交换一个字节
  * 参    数：Byte 要发送的字节
  * 返 回 值：接收到的字节
  */
static uint8_t BMI088_SPI_Swap(uint8_t Byte)
{
	while (SPI_I2S_GetFlagStatus(SPI2, SPI_I2S_FLAG_TXE) == RESET);
	SPI_I2S_SendData(SPI2, Byte);
	while (SPI_I2S_GetFlagStatus(SPI2, SPI_I2S_FLAG_RXNE) == RESET);
	return (uint8_t)SPI_I2S_ReceiveData(SPI2);
}

/*==================== 加速度计 ====================*/

/**
  * 函    数：加速度计写寄存器
  * 参    数：Reg 寄存器地址，Data 数据
  * 返 回 值：无
  * 说    明：⚠️ 加速度计写操作用原地址（最高位为 0）
  */
static void Acc_WriteReg(uint8_t Reg, uint8_t Data)
{
	ACC_CS_LOW();
	BMI088_SPI_Swap(Reg & 0x7F);		/*最高位清 0 表示写*/
	BMI088_SPI_Swap(Data);
	ACC_CS_HIGH();
}

/**
  * 函    数：加速度计读寄存器
  * 参    数：Reg 寄存器地址
  * 返 回 值：读到的数据
  * 说    明：⚠️⚠️ 加速度计读操作必须**多一个哑字节**
  *           时序：发命令 → 哑字节（丢弃） → 读数据
  */
static uint8_t Acc_ReadReg(uint8_t Reg)
{
	uint8_t Data;
	
	ACC_CS_LOW();
	BMI088_SPI_Swap(Reg | 0x80);		/*最高位置 1 表示读*/
	BMI088_SPI_Swap(0x00);				/*⭐ 哑字节，必须发*/
	Data = BMI088_SPI_Swap(0x00);		/*真正的数据*/
	ACC_CS_HIGH();
	
	return Data;
}

/*==================== 陀螺仪 ====================*/

/**
  * 函    数：陀螺仪写寄存器
  * 参    数：Reg 寄存器地址，Data 数据
  * 返 回 值：无
  */
static void Gyro_WriteReg(uint8_t Reg, uint8_t Data)
{
	GYRO_CS_LOW();
	BMI088_SPI_Swap(Reg & 0x7F);
	BMI088_SPI_Swap(Data);
	GYRO_CS_HIGH();
}

/**
  * 函    数：陀螺仪读寄存器
  * 参    数：Reg 寄存器地址
  * 返 回 值：读到的数据
  * 说    明：⚠️ 陀螺仪读操作**不需要**哑字节
  */
static uint8_t Gyro_ReadReg(uint8_t Reg)
{
	uint8_t Data;
	
	GYRO_CS_LOW();
	BMI088_SPI_Swap(Reg | 0x80);
	Data = BMI088_SPI_Swap(0x00);		/*直接读*/
	GYRO_CS_HIGH();
	
	return Data;
}

/*==================== 初始化 ====================*/

/**
  * 函    数：BMI088 初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：1. 初始化 SPI2 和片选引脚
  *           2. 加速度计：软复位 → 开启 → 配置量程和采样率
  *           3. 陀螺仪：软复位 → **退出深睡眠** → 配置量程和带宽
  */
void BMI088_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	
	/*---- 硬件层 ----*/
	BMI088_SPI_Init();
	
	/*CSA（PB12）、CSG（PB5）推挽输出*/
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12 | GPIO_Pin_5;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	/*默认都不选中*/
	ACC_CS_HIGH();
	GYRO_CS_HIGH();
	Delay_ms(50);
	
	/*---- 加速度计 ----*/
	Acc_WriteReg(0x7E, 0xB6);			/*软复位*/
	Delay_ms(50);
	
	Acc_WriteReg(0x7D, 0x04);			/*ACC_PWR_CTRL：开启加速度计*/
	Delay_ms(5);
	
	Acc_WriteReg(0x7C, 0x00);			/*ACC_PWR_CONF：active 模式*/
	Delay_ms(5);
	
	Acc_WriteReg(0x40, 0xA9);			/*ACC_CONF：200Hz 采样，normal 带宽*/
	Acc_WriteReg(0x41, 0x00);			/*ACC_RANGE：±3g*/
	Delay_ms(10);
	
	/*---- 陀螺仪 ----*/
	Gyro_WriteReg(0x14, 0xB6);			/*软复位*/
	Delay_ms(30);
	
	Gyro_WriteReg(0x11, 0x00);			/*⭐⭐ GYRO_LPM1：退出深睡眠（关键！）*/
	Delay_ms(30);
	
	Gyro_WriteReg(0x0F, 0x02);			/*GYRO_RANGE：±500°/s*/
	Gyro_WriteReg(0x10, 0x02);			/*GYRO_BANDWIDTH：1000Hz / 116Hz*/
	Delay_ms(10);
}

/*==================== 读 ID ====================*/

/**
  * 函    数：读取加速度计 ID
  * 返 回 值：应为 0x1E
  */
uint8_t BMI088_GetAccID(void)
{
	return Acc_ReadReg(0x00);
}

/**
  * 函    数：读取陀螺仪 ID
  * 返 回 值：应为 0x0F
  */
uint8_t BMI088_GetGyroID(void)
{
	return Gyro_ReadReg(0x00);
}

/*==================== 读数据 ====================*/

/**
  * 函    数：读取六轴数据
  * 参    数：六个指针，用于返回数据
  * 返 回 值：无
  * 说    明：加速度数据寄存器 0x12~0x17（低字节在前）
  *           陀螺数据寄存器 0x02~0x07（低字节在前）
  *           ⚠️ 两边的字节序和 MPU6050（高字节在前）相反！
  */
void BMI088_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                    int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
	uint8_t Data[6];
	uint8_t i;
	
	/*---- 加速度计：0x12 起连读 6 字节（⭐ 带哑字节）----*/
	ACC_CS_LOW();
	BMI088_SPI_Swap(0x12 | 0x80);
	BMI088_SPI_Swap(0x00);						/*哑字节*/
	for (i = 0; i < 6; i ++) { Data[i] = BMI088_SPI_Swap(0x00); }
	ACC_CS_HIGH();
	
	/*低字节在前*/
	*AccX = (int16_t)((Data[1] << 8) | Data[0]);
	*AccY = (int16_t)((Data[3] << 8) | Data[2]);
	*AccZ = (int16_t)((Data[5] << 8) | Data[4]);
	
	/*---- 陀螺仪：0x02 起连读 6 字节（无哑字节）----*/
	GYRO_CS_LOW();
	BMI088_SPI_Swap(0x02 | 0x80);
	for (i = 0; i < 6; i ++) { Data[i] = BMI088_SPI_Swap(0x00); }
	GYRO_CS_HIGH();
	
	*GyroX = (int16_t)((Data[1] << 8) | Data[0]);
	*GyroY = (int16_t)((Data[3] << 8) | Data[2]);
	*GyroZ = (int16_t)((Data[5] << 8) | Data[4]);
}

/*==================== 陀螺校准 ====================*/

/**
  * 函    数：陀螺仪零偏校准
  * 参    数：三个指针，返回零偏值（原始计数）
  * 返 回 值：无
  * 说    明：静止采样 200 次取平均，耗时约 2 秒
  */
void BMI088_CalibrateGyro(int16_t *OffX, int16_t *OffY, int16_t *OffZ)
{
	int32_t SumX = 0, SumY = 0, SumZ = 0;
	int16_t Ax, Ay, Az, Gx, Gy, Gz;
	uint16_t i;
	
	for (i = 0; i < 200; i ++)
	{
		BMI088_GetData(&Ax, &Ay, &Az, &Gx, &Gy, &Gz);
		SumX += Gx;
		SumY += Gy;
		SumZ += Gz;
		Delay_ms(10);
	}
	
	*OffX = (int16_t)(SumX / 200);
	*OffY = (int16_t)(SumY / 200);
	*OffZ = (int16_t)(SumZ / 200);
}

