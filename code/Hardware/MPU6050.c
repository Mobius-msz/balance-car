#include "stm32f4xx.h"
#include "MyI2C.h"
#include "MPU6050.h"
#include "Delay.h"

/*器件地址（AD0 接地 → 0x68）*/
#define MPU6050_ADDR	0x68

/**
  * 函    数：MPU6050 写寄存器
  * 参    数：RegAddress 寄存器地址，Data 要写入的数据
  * 返 回 值：无
  */
static void MPU6050_WriteReg(uint8_t RegAddress, uint8_t Data)
{
	MyI2C_Start();
	MyI2C_SendByte(MPU6050_ADDR << 1);		/*发送地址 + 写方向（最低位 0）*/
	MyI2C_ReceiveAck();
	MyI2C_SendByte(RegAddress);				/*发送寄存器地址*/
	MyI2C_ReceiveAck();
	MyI2C_SendByte(Data);					/*发送数据*/
	MyI2C_ReceiveAck();
	MyI2C_Stop();
}

/**
  * 函    数：MPU6050 读寄存器
  * 参    数：RegAddress 寄存器地址
  * 返 回 值：读到的数据
  */
static uint8_t MPU6050_ReadReg(uint8_t RegAddress)
{
	uint8_t Data;
	
	MyI2C_Start();
	MyI2C_SendByte(MPU6050_ADDR << 1);		/*地址 + 写*/
	MyI2C_ReceiveAck();
	MyI2C_SendByte(RegAddress);				/*要读的寄存器*/
	MyI2C_ReceiveAck();
	
	MyI2C_Start();							/*重复起始条件*/
	MyI2C_SendByte((MPU6050_ADDR << 1) | 0x01);	/*地址 + 读*/
	MyI2C_ReceiveAck();
	Data = MyI2C_ReceiveByte();				/*读数据*/
	MyI2C_SendAck(1);						/*发 NACK，告诉从机不要了*/
	MyI2C_Stop();
	
	return Data;
}

/**
  * 函    数：MPU6050 初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：依次配置：复位 → 唤醒 → 陀螺量程 → 加速度量程 → 滤波 → 采样率
  *           ⚠️ 注意：MPU6050 和 MPU6500 寄存器兼容，都能用这套配置
  */
void MPU6050_Init(void)
{
	/*先初始化软件 I2C*/
	MyI2C_Init();
	Delay_ms(50);
	
	/*1. 软复位*/
	MPU6050_WriteReg(0x6B, 0x80);
	Delay_ms(100);
	
	/*2. 唤醒，时钟源选 X 轴陀螺 PLL（最稳定）*/
	MPU6050_WriteReg(0x6B, 0x01);
	Delay_ms(10);
	
	/*3. 陀螺量程 ±500°/s（灵敏度 65.5 LSB/(°/s)）*/
	MPU6050_WriteReg(0x1B, 0x08);
	
	/*4. 加速度量程 ±2g（灵敏度 16384 LSB/g）*/
	MPU6050_WriteReg(0x1C, 0x00);
	
	/*5. 数字低通滤波 44Hz（DLPF_CFG = 3）*/
	MPU6050_WriteReg(0x1A, 0x03);
	
	/*6. 采样率 200Hz（1kHz / (1 + 4) = 200Hz）*/
	MPU6050_WriteReg(0x19, 0x04);
	
	Delay_ms(50);
}

/**
  * 函    数：读取器件 ID
  * 返 回 值：WHO_AM_I 寄存器的值
  * 说    明：0x68 = MPU6050，0x70 = MPU6500，0x71 = MPU9250，0x12 = ICM20602
  *           ⚠️ 读到 0x70 是正常的（模块是 MPU6500），不是故障
  */
uint8_t MPU6050_GetID(void)
{
	return MPU6050_ReadReg(0x75);
}

/**
  * 函    数：读取六轴数据
  * 参    数：六个指针，用于返回数据
  * 返 回 值：无
  * 说    明：从 0x3B 开始连续读 14 字节：
  *           [0-1] AccX  [2-3] AccY  [4-5] AccZ
  *           [6-7] 温度  [8-9] GyroX [10-11] GyroY [12-13] GyroZ
  *           每个轴都是高字节在前
  */
void MPU6050_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                     int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ)
{
	uint8_t Data[14];
	uint8_t i;
	
	/*连续读 14 个寄存器*/
	MyI2C_Start();
	MyI2C_SendByte(MPU6050_ADDR << 1);
	MyI2C_ReceiveAck();
	MyI2C_SendByte(0x3B);					/*起始寄存器*/
	MyI2C_ReceiveAck();
	
	MyI2C_Start();
	MyI2C_SendByte((MPU6050_ADDR << 1) | 0x01);
	MyI2C_ReceiveAck();
	
	for (i = 0; i < 14; i ++)
	{
		Data[i] = MyI2C_ReceiveByte();
		if (i < 13) { MyI2C_SendAck(0); }	/*前 13 字节应答，继续读*/
		else        { MyI2C_SendAck(1); }	/*最后一字节非应答，停止*/
	}
	MyI2C_Stop();
	
	/*拼成 16 位有符号数（高字节在前）*/
	*AccX  = (int16_t)((Data[0]  << 8) | Data[1]);
	*AccY  = (int16_t)((Data[2]  << 8) | Data[3]);
	*AccZ  = (int16_t)((Data[4]  << 8) | Data[5]);
	*GyroX = (int16_t)((Data[8]  << 8) | Data[9]);
	*GyroY = (int16_t)((Data[10] << 8) | Data[11]);
	*GyroZ = (int16_t)((Data[12] << 8) | Data[13]);
}

/**
  * 函    数：陀螺仪零偏校准
  * 参    数：三个指针，返回三个轴的零偏值
  * 返 回 值：无
  * 说    明：静止状态下采样 200 次取平均
  *           调用时一定要保证车体完全静止！
  */
void MPU6050_CalibrateGyro(int16_t *OffX, int16_t *OffY, int16_t *OffZ)
{
	int32_t SumX = 0, SumY = 0, SumZ = 0;
	int16_t Ax, Ay, Az, Gx, Gy, Gz;
	uint16_t i;
	
	for (i = 0; i < 200; i ++)
	{
		MPU6050_GetData(&Ax, &Ay, &Az, &Gx, &Gy, &Gz);
		SumX += Gx;
		SumY += Gy;
		SumZ += Gz;
		Delay_ms(10);
	}
	
	*OffX = (int16_t)(SumX / 200);
	*OffY = (int16_t)(SumY / 200);
	*OffZ = (int16_t)(SumZ / 200);
}

