#include "stm32f4xx.h"
#include <math.h>

/* ============================================================
   双轮平衡车 - 提速版
     控制周期 5ms → 2ms
     死区补偿：加法 → 非线性映射
   ============================================================ */

/* ==================== 互补滤波 ==================== */
#define COMP_ALPHA   0.99f        /* τ ≈ 200ms（配合 2ms 周期）*/
#define SAMPLE_DT    0.002f       /* ⭐ 必须和 2ms 周期一致 */

/* ==================== 电机死区（实测）==================== */
#define DZ_LF    530
#define DZ_LR     40
#define DZ_RF    530
#define DZ_RR     40

/* ==================== 方向符号 ==================== */
#define SIGN_PITCH      (-1.0f)
#define SIGN_MOTOR_L    (+1)
#define SIGN_MOTOR_R    (-1)
#define SIGN_ENC_L      (-1)
#define SIGN_ENC_R      (+1)
#define SIGN_GYRO_Z     (+1.0f)
#define SIGN_SPEED      (-1.0f)

#define ENC_MAX_PER_MS  1000
#define FALL_ANGLE      45.0f

#define BLACK   0x0000
#define WHITE   0xFFFF
#define RED     0xF800
#define GREEN   0x07E0
#define BLUE    0x001F
#define YELLOW  0xFFE0
#define CYAN    0x07FF
#define GRAY    0x7BEF
#define MAGENTA 0xF81F
#define ORANGE  0xFD20

#define TFT_LOCK()    NVIC_DisableIRQ(TIM7_IRQn)
#define TFT_UNLOCK()  NVIC_EnableIRQ(TIM7_IRQn)

static void Delay_ms(uint32_t ms)
{
    uint32_t i, j;
    for (i = 0; i < ms; i++)
        for (j = 0; j < 40000; j++) __NOP();
}

/* ==================== PID ==================== */
typedef struct {
    float Kp, Ki, Kd;
    float Target, Actual;
    float Error0, Error1, ErrorInt;
    float ActualLast;
    float Out;
    float OutMax, IntMax;
} PID;

static PID AnglePID, SpeedPID, TurnPID;

static void PID_Init(PID *p, float kp, float ki, float kd, float outmax, float intmax)
{
    p->Kp = kp; p->Ki = ki; p->Kd = kd;
    p->Target = 0; p->Actual = 0;
    p->Error0 = 0; p->Error1 = 0; p->ErrorInt = 0;
    p->ActualLast = 0;
    p->Out = 0;
    p->OutMax = outmax;
    p->IntMax = intmax;
}

static void PID_Update(PID *p)
{
    float d;

    p->Error1 = p->Error0;
    p->Error0 = p->Target - p->Actual;

    p->ErrorInt += p->Error0;
    if (p->ErrorInt >  p->IntMax) p->ErrorInt =  p->IntMax;
    if (p->ErrorInt < -p->IntMax) p->ErrorInt = -p->IntMax;

    d = -(p->Actual - p->ActualLast);
    p->ActualLast = p->Actual;

    p->Out = p->Kp * p->Error0 + p->Ki * p->ErrorInt + p->Kd * d;

    if (p->Out >  p->OutMax) p->Out =  p->OutMax;
    if (p->Out < -p->OutMax) p->Out = -p->OutMax;
}

/* ==================== 差速微调 ==================== */
static float TURN_TRIM = 0.0f;

/* ==================== SPI2 ==================== */
static void SPI2_Init(void)
{
    GPIO_InitTypeDef g;
    SPI_InitTypeDef s;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI2, ENABLE);

    g.GPIO_Mode  = GPIO_Mode_AF;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Pin   = GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    g.GPIO_PuPd  = GPIO_PuPd_UP;
    g.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(GPIOB, &g);

    GPIO_PinAFConfig(GPIOB, GPIO_PinSource13, GPIO_AF_SPI2);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource14, GPIO_AF_SPI2);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource15, GPIO_AF_SPI2);

    s.SPI_Direction         = SPI_Direction_2Lines_FullDuplex;
    s.SPI_Mode              = SPI_Mode_Master;
    s.SPI_DataSize          = SPI_DataSize_8b;
    s.SPI_CPOL              = SPI_CPOL_High;
    s.SPI_CPHA              = SPI_CPHA_2Edge;
    s.SPI_NSS               = SPI_NSS_Soft;
    s.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_16;
    s.SPI_FirstBit          = SPI_FirstBit_MSB;
    s.SPI_CRCPolynomial     = 7;
    SPI_Init(SPI2, &s);
    SPI_Cmd(SPI2, ENABLE);
}

static uint8_t SPI_Swap(uint8_t b)
{
    while (SPI_I2S_GetFlagStatus(SPI2, SPI_I2S_FLAG_TXE) == RESET);
    SPI_I2S_SendData(SPI2, b);
    while (SPI_I2S_GetFlagStatus(SPI2, SPI_I2S_FLAG_RXNE) == RESET);
    return (uint8_t)SPI_I2S_ReceiveData(SPI2);
}

/* ==================== TFT ==================== */
static void TFT_GPIO_Init(void)
{
    GPIO_InitTypeDef g;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    g.GPIO_Mode  = GPIO_Mode_OUT;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Pin   = GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7;
    g.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    g.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(GPIOC, &g);
    GPIO_SetBits(GPIOC, GPIO_Pin_4 | GPIO_Pin_6);
    GPIO_ResetBits(GPIOC, GPIO_Pin_5 | GPIO_Pin_7);
}

static void TFT_WriteCmd(uint8_t c)
{
    GPIO_ResetBits(GPIOC, GPIO_Pin_4); GPIO_ResetBits(GPIOC, GPIO_Pin_5);
    SPI_Swap(c);
    GPIO_SetBits(GPIOC, GPIO_Pin_4);
}
static void TFT_WriteData(uint8_t d)
{
    GPIO_ResetBits(GPIOC, GPIO_Pin_4); GPIO_SetBits(GPIOC, GPIO_Pin_5);
    SPI_Swap(d);
    GPIO_SetBits(GPIOC, GPIO_Pin_4);
}
static void TFT_WriteData16(uint16_t d)
{
    TFT_WriteData((uint8_t)(d >> 8));
    TFT_WriteData((uint8_t)d);
}
static void TFT_SetWindow(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2)
{
    TFT_WriteCmd(0x2A);
    TFT_WriteData((uint8_t)(x1 >> 8)); TFT_WriteData((uint8_t)x1);
    TFT_WriteData((uint8_t)(x2 >> 8)); TFT_WriteData((uint8_t)x2);
    TFT_WriteCmd(0x2B);
    TFT_WriteData((uint8_t)(y1 >> 8)); TFT_WriteData((uint8_t)y1);
    TFT_WriteData((uint8_t)(y2 >> 8)); TFT_WriteData((uint8_t)y2);
}
static void TFT_Init(void)
{
    SPI2_Init();
    TFT_GPIO_Init();
    GPIO_ResetBits(GPIOC, GPIO_Pin_6); Delay_ms(20);
    GPIO_SetBits(GPIOC, GPIO_Pin_6);   Delay_ms(120);
    TFT_WriteCmd(0x01); Delay_ms(50);
    TFT_WriteCmd(0x11); Delay_ms(120);
    TFT_WriteCmd(0x3A); TFT_WriteData(0x55); Delay_ms(10);
    TFT_WriteCmd(0x36); TFT_WriteData(0x00); Delay_ms(10);
    TFT_WriteCmd(0x21); Delay_ms(10);
    TFT_WriteCmd(0x29); Delay_ms(20);
}
static void TFT_Fill(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2, uint16_t c)
{
    uint32_t i, n;
    uint8_t hi = (uint8_t)(c >> 8), lo = (uint8_t)c;
    if (x1 >= x2 || y1 >= y2) return;
    TFT_SetWindow(x1, y1, x2 - 1, y2 - 1);
    TFT_WriteCmd(0x2C);
    GPIO_ResetBits(GPIOC, GPIO_Pin_4); GPIO_SetBits(GPIOC, GPIO_Pin_5);
    n = (uint32_t)(x2 - x1) * (y2 - y1);
    for (i = 0; i < n; i++) { SPI_Swap(hi); SPI_Swap(lo); }
    GPIO_SetBits(GPIOC, GPIO_Pin_4);
}
static void TFT_Clear(uint16_t c) { TFT_Fill(0, 0, 240, 320, c); }

static const uint8_t Font5x7[95][5] = {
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

static void TFT_ShowChar(uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg, uint8_t size)
{
    uint8_t i, j, data;
    if (ch < 32 || ch > 126) ch = ' ';

    TFT_LOCK();
    TFT_SetWindow(x, y, x + 6 * size - 1, y + 7 * size - 1);
    TFT_WriteCmd(0x2C);
    GPIO_ResetBits(GPIOC, GPIO_Pin_4); GPIO_SetBits(GPIOC, GPIO_Pin_5);
    for (i = 0; i < 7 * size; i++) {
        for (j = 0; j < 5 * size; j++) {
            data = Font5x7[ch - 32][j / size];
            if (data & (1 << (i / size))) TFT_WriteData16(fg);
            else                          TFT_WriteData16(bg);
        }
        for (j = 0; j < size; j++) TFT_WriteData16(bg);
    }
    GPIO_SetBits(GPIOC, GPIO_Pin_4);
    TFT_UNLOCK();
}

static void TFT_ShowString(uint16_t x, uint16_t y, char *s, uint16_t fg, uint16_t bg, uint8_t size)
{
    uint16_t i;
    for (i = 0; s[i] != '\0'; i++)
        TFT_ShowChar(x + i * 6 * size, y, s[i], fg, bg, size);
}

static void TFT_ShowFloatPad(uint16_t x, uint16_t y, float v, uint8_t width, uint16_t fg, uint8_t size)
{
    char buf[16], tmp[10];
    int n = 0, p = 0, i, ip, dp;
    uint32_t u;

    if (v < 0) { buf[p++] = '-'; v = -v; } else { buf[p++] = ' '; }

    ip = (int)v;
    dp = (int)((v - ip) * 100.0f + 0.5f);
    if (dp >= 100) { dp = 0; ip++; }

    tmp[n++] = (char)('0' + dp % 10);
    tmp[n++] = (char)('0' + dp / 10 % 10);
    tmp[n++] = '.';
    u = (uint32_t)ip;
    if (u == 0) tmp[n++] = '0';
    while (u > 0 && n < 9) { tmp[n++] = (char)('0' + u % 10); u /= 10; }

    for (i = 0; i < width - n - 1; i++) buf[p++] = ' ';
    while (n > 0) buf[p++] = tmp[--n];
    buf[p] = '\0';
    TFT_ShowString(x, y, buf, fg, BLACK, size);
}

static void TFT_ShowNumPad(uint16_t x, uint16_t y, int32_t num, uint8_t width, uint16_t fg, uint8_t size)
{
    char buf[20], tmp[14];
    int n = 0, p = 0, i;
    uint32_t v;

    if (num < 0) { buf[p++] = '-'; v = (uint32_t)(-num); }
    else         { buf[p++] = ' '; v = (uint32_t)num; }

    if (v == 0) tmp[n++] = '0';
    while (v > 0 && n < 13) { tmp[n++] = (char)('0' + v % 10); v /= 10; }

    for (i = 0; i < width - n - 1; i++) buf[p++] = ' ';
    while (n > 0) buf[p++] = tmp[--n];
    buf[p] = '\0';
    TFT_ShowString(x, y, buf, fg, BLACK, size);
}

/* ==================== BMI088 ==================== */
#define ACC_CS_L()    GPIO_ResetBits(GPIOB, GPIO_Pin_12)
#define ACC_CS_H()    GPIO_SetBits(GPIOB, GPIO_Pin_12)
#define GYRO_CS_L()   GPIO_ResetBits(GPIOB, GPIO_Pin_5)
#define GYRO_CS_H()   GPIO_SetBits(GPIOB, GPIO_Pin_5)

static void BMI_GPIO_Init(void)
{
    GPIO_InitTypeDef g;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    g.GPIO_Mode  = GPIO_Mode_OUT;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Pin   = GPIO_Pin_12 | GPIO_Pin_5;
    g.GPIO_PuPd  = GPIO_PuPd_UP;
    g.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(GPIOB, &g);
    ACC_CS_H();
    GYRO_CS_H();
}

static void ACC_Write(uint8_t reg, uint8_t val)
{
    ACC_CS_L(); SPI_Swap(reg & 0x7F); SPI_Swap(val); ACC_CS_H();
}
static uint8_t ACC_Read(uint8_t reg)
{
    uint8_t v;
    ACC_CS_L(); SPI_Swap(reg | 0x80); SPI_Swap(0x00);
    v = SPI_Swap(0x00); ACC_CS_H();
    return v;
}
static void GYRO_Write(uint8_t reg, uint8_t val)
{
    GYRO_CS_L(); SPI_Swap(reg & 0x7F); SPI_Swap(val); GYRO_CS_H();
}

static void BMI_Init(void)
{
    BMI_GPIO_Init();
    Delay_ms(100);

    ACC_Write(0x7E, 0xB6); Delay_ms(200);
    ACC_Write(0x7D, 0x04); Delay_ms(20);
    ACC_Write(0x7D, 0x04); Delay_ms(20);
    ACC_Write(0x7D, 0x04); Delay_ms(20);
    ACC_Write(0x7C, 0x00); Delay_ms(20);
    ACC_Write(0x40, 0xA9);          /* 800Hz ODR */
    ACC_Write(0x41, 0x00);          /* ±3g */
    Delay_ms(100);

    GYRO_Write(0x14, 0xB6); Delay_ms(100);
    GYRO_Write(0x11, 0x00); Delay_ms(50);
    GYRO_Write(0x0F, 0x02);         /* ±500°/s */
    GYRO_Write(0x10, 0x02);         /* 116Hz BW */
    Delay_ms(20);
}

static int16_t ax_r, ay_r, az_r, gy_r, gz_r;

static float raw_pitch(void)
{
    float ax = (float)ax_r / 10920.0f;
    float ay = (float)ay_r / 10920.0f;
    float az = (float)az_r / 10920.0f;
    return atan2f(-ax, sqrtf(ay * ay + az * az)) * 57.29578f;
}

static void BMI_ReadAll(void)
{
    uint8_t b[6], i;

    ACC_CS_L();
    SPI_Swap(0x12 | 0x80); SPI_Swap(0x00);
    for (i = 0; i < 6; i++) b[i] = SPI_Swap(0x00);
    ACC_CS_H();
    ax_r = (int16_t)((b[1] << 8) | b[0]);
    ay_r = (int16_t)((b[3] << 8) | b[2]);
    az_r = (int16_t)((b[5] << 8) | b[4]);

    GYRO_CS_L();
    SPI_Swap(0x02 | 0x80);
    for (i = 0; i < 6; i++) b[i] = SPI_Swap(0x00);
    GYRO_CS_H();
    gy_r = (int16_t)((b[3] << 8) | b[2]);
    gz_r = (int16_t)((b[5] << 8) | b[4]);
}

/* ==================== 电机 ==================== */
static int16_t pwm_l_dbg = 0, pwm_r_dbg = 0;

static void Motor_Init(void)
{
    GPIO_InitTypeDef g;
    TIM_TimeBaseInitTypeDef tb;
    TIM_OCInitTypeDef oc;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    g.GPIO_Mode  = GPIO_Mode_AF;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Pin   = GPIO_Pin_8 | GPIO_Pin_10;
    g.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    g.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(GPIOA, &g);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource8,  GPIO_AF_TIM1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_TIM1);

    g.GPIO_Mode = GPIO_Mode_OUT;
    g.GPIO_Pin  = GPIO_Pin_9;
    GPIO_Init(GPIOA, &g);
    g.GPIO_Pin  = GPIO_Pin_6;
    GPIO_Init(GPIOB, &g);

    GPIO_ResetBits(GPIOA, GPIO_Pin_9);
    GPIO_ResetBits(GPIOB, GPIO_Pin_6);

    TIM_InternalClockConfig(TIM1);
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = 1000 - 1;
    tb.TIM_Prescaler         = 8 - 1;          /* 21kHz */
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM1, &tb);

    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = 0;
    TIM_OC1Init(TIM1, &oc);
    TIM_OC3Init(TIM1, &oc);
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_OC3PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
    TIM_Cmd(TIM1, ENABLE);
}

/* ⭐ 非线性死区映射：0~1000 → dz~1000 */
static int16_t MapDrive(int16_t out, int16_t dz_pos, int16_t dz_neg)
{
    int32_t d;

    if (out > 0) {
        d = dz_pos + (int32_t)(1000 - dz_pos) * out / 1000;
        if (d > 1000) d = 1000;
        return (int16_t)d;
    } else if (out < 0) {
        d = dz_neg + (int32_t)(1000 - dz_neg) * (-out) / 1000;
        if (d > 1000) d = 1000;
        return (int16_t)(-d);
    }
    return 0;
}

static void Motor_SetPWM(int16_t left, int16_t right)
{
    int16_t a, b;

    a = MapDrive(left  * SIGN_MOTOR_L, DZ_LF, DZ_LR);
    b = MapDrive(right * SIGN_MOTOR_R, DZ_RF, DZ_RR);

    pwm_l_dbg = a;
    pwm_r_dbg = b;

    /* ---- 左 ---- */
    if (a >= 0) {
        GPIO_ResetBits(GPIOA, GPIO_Pin_9);
        TIM_SetCompare1(TIM1, (uint16_t)a);
    } else {
        GPIO_SetBits(GPIOA, GPIO_Pin_9);
        TIM_SetCompare1(TIM1, (uint16_t)(1000 + a));
    }

    /* ---- 右 ---- */
    if (b >= 0) {
        GPIO_ResetBits(GPIOB, GPIO_Pin_6);
        TIM_SetCompare3(TIM1, (uint16_t)b);
    } else {
        GPIO_SetBits(GPIOB, GPIO_Pin_6);
        TIM_SetCompare3(TIM1, (uint16_t)(1000 + b));
    }
}

/* ==================== 编码器 ==================== */
static void Encoder_Init(void)
{
    GPIO_InitTypeDef g;
    TIM_TimeBaseInitTypeDef tb;
    TIM_ICInitTypeDef ic;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM3, ENABLE);

    g.GPIO_Mode  = GPIO_Mode_AF;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_6 | GPIO_Pin_7;
    g.GPIO_PuPd  = GPIO_PuPd_UP;
    g.GPIO_Speed = GPIO_Speed_100MHz;
    GPIO_Init(GPIOA, &g);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_TIM2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource1, GPIO_AF_TIM2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF_TIM3);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource7, GPIO_AF_TIM3);

    /* ---------- TIM2（左）---------- */
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = 65535;
    tb.TIM_Prescaler         = 0;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM2, &tb);

    TIM_EncoderInterfaceConfig(TIM2, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

    TIM_ICStructInit(&ic);
    ic.TIM_ICFilter = 0x6;
    ic.TIM_Channel = TIM_Channel_1; TIM_ICInit(TIM2, &ic);
    ic.TIM_Channel = TIM_Channel_2; TIM_ICInit(TIM2, &ic);

    TIM_SetCounter(TIM2, 0);
    TIM_Cmd(TIM2, ENABLE);

    /* ---------- TIM3（右）---------- */
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = 65535;
    tb.TIM_Prescaler         = 0;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM3, &tb);

    TIM_EncoderInterfaceConfig(TIM3, TIM_EncoderMode_TI12,
                               TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);

    TIM_ICStructInit(&ic);
    ic.TIM_ICFilter = 0x6;
    ic.TIM_Channel = TIM_Channel_1; TIM_ICInit(TIM3, &ic);
    ic.TIM_Channel = TIM_Channel_2; TIM_ICInit(TIM3, &ic);

    TIM_SetCounter(TIM3, 0);
    TIM_Cmd(TIM3, ENABLE);
}

static int16_t encL_last = 0, encR_last = 0;
static int32_t encL_acc = 0, encR_acc = 0;
static int32_t encL_total = 0, encR_total = 0;
static int32_t speedL = 0, speedR = 0;

static void Encoder_Tick1ms(void)
{
    int16_t nowL = (int16_t)TIM_GetCounter(TIM2);
    int16_t nowR = (int16_t)TIM_GetCounter(TIM3);
    int16_t dL = (int16_t)(nowL - encL_last);
    int16_t dR = (int16_t)(nowR - encR_last);

    encL_last = nowL;
    encR_last = nowR;

    if (dL > -ENC_MAX_PER_MS && dL < ENC_MAX_PER_MS) {
        encL_acc   += dL;
        encL_total += dL;
    }
    if (dR > -ENC_MAX_PER_MS && dR < ENC_MAX_PER_MS) {
        encR_acc   += dR;
        encR_total += dR;
    }
}

static void Encoder_Update(void)
{
    speedL = (int32_t)(SIGN_ENC_L * encL_acc);
    speedR = (int32_t)(SIGN_ENC_R * encR_acc);
    encL_acc = 0;
    encR_acc = 0;
}

/* ==================== 按键 ==================== */
static uint8_t Key_State[3], Key_Count[3];
static uint8_t Key_Num = 0;
static uint8_t Key_Long = 0;
static uint16_t Key1_Hold = 0;

static void Key_Init(void)
{
    GPIO_InitTypeDef g;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    g.GPIO_Mode  = GPIO_Mode_IN;
    g.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2;
    g.GPIO_PuPd  = GPIO_PuPd_UP;
    g.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOC, &g);
}

static void Key_Tick(void)
{
    uint8_t i, level;
    for (i = 0; i < 3; i++) {
        level = GPIO_ReadInputDataBit(GPIOC, (uint16_t)(1 << i)) ? 0 : 1;
        if (Key_State[i] == 0) {
            if (level == 1) {
                if (++Key_Count[i] >= 20) { Key_Count[i] = 0; Key_State[i] = 1; Key_Num = i + 1; }
            } else Key_Count[i] = 0;
        } else {
            if (level == 0) {
                if (++Key_Count[i] >= 20) { Key_Count[i] = 0; Key_State[i] = 0; }
            } else Key_Count[i] = 0;
        }
    }

    if (GPIO_ReadInputDataBit(GPIOC, GPIO_Pin_0) == 0) {
        if (Key1_Hold < 1200) Key1_Hold++;
        if (Key1_Hold == 100) Key_Long = 1;
    } else {
        Key1_Hold = 0;
    }
}

static uint8_t Key_GetNum(void)  { uint8_t t = Key_Num;  Key_Num = 0;  return t; }
static uint8_t Get_KeyLong(void) { uint8_t t = Key_Long; Key_Long = 0; return t; }

/* ==================== 蜂鸣器 ==================== */
static void Buzzer_Init(void)
{
    GPIO_InitTypeDef g;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);
    g.GPIO_Mode  = GPIO_Mode_OUT;
    g.GPIO_OType = GPIO_OType_PP;
    g.GPIO_Pin   = GPIO_Pin_3;
    g.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    g.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOC, &g);
    GPIO_ResetBits(GPIOC, GPIO_Pin_3);
}
static void Buzzer_Beep(uint16_t ms)
{
    GPIO_SetBits(GPIOC, GPIO_Pin_3);
    Delay_ms(ms);
    GPIO_ResetBits(GPIOC, GPIO_Pin_3);
}

/* ==================== 姿态 ==================== */
static float pitch = 0;
static float pitch_f = 0;
static float gyro_y = 0;
static float gyro_z = 0;
static float gyro_off = 0;
static float gz_off = 0;
static float angle_offset = 0;
static uint8_t run_flag = 0;
static uint8_t fallen = 0;

static void Complementary_Update(float accel_angle, float gyro_rate)
{
    pitch_f = COMP_ALPHA * (pitch_f + gyro_rate * SAMPLE_DT)
            + (1.0f - COMP_ALPHA) * accel_angle;
}

static void Attitude_Update(void)
{
    float gy = ((float)gy_r - gyro_off) / 65.6f;
    float gz = ((float)gz_r - gz_off) / 65.6f;
    float acc_angle;

    gyro_y = gy;
    gyro_z = gz;

    if (ax_r == 0 && az_r == 0) return;

    acc_angle = raw_pitch();
    Complementary_Update(acc_angle, gy);
    pitch = pitch_f;
}

/* ==================== 控制 ==================== */
static void Control_Loop(void)
{
    float turn;
    int16_t ol, or_;

    if (fallen || !run_flag) {
        Motor_SetPWM(0, 0);
        return;
    }

    AnglePID.Actual = (pitch - angle_offset) * SIGN_PITCH;
    AnglePID.Target = 0.0f - SpeedPID.Out * SIGN_SPEED;
    PID_Update(&AnglePID);

    TurnPID.Actual = gyro_z * SIGN_GYRO_Z;
    TurnPID.Target = 0.0f;
    PID_Update(&TurnPID);

    turn = TurnPID.Out + TURN_TRIM;

    ol  = (int16_t)( AnglePID.Out + turn);
    or_ = (int16_t)( AnglePID.Out - turn);

    if (ol  >  1000) ol  =  1000;
    if (ol  < -1000) ol  = -1000;
    if (or_ >  1000) or_ =  1000;
    if (or_ < -1000) or_ = -1000;

    Motor_SetPWM(ol, or_);
}

static void Speed_Loop(void)
{
    SpeedPID.Actual = ((float)speedL + (float)speedR) * 0.5f;
    SpeedPID.Target = 0.0f;
    PID_Update(&SpeedPID);
}

/* ==================== 定时中断 ==================== */
static void Timer_Init(void)
{
    TIM_TimeBaseInitTypeDef tb;
    NVIC_InitTypeDef nv;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM7, ENABLE);

    TIM_InternalClockConfig(TIM7);
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = 1000 - 1;
    tb.TIM_Prescaler         = 84 - 1;
    tb.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIM7, &tb);

    TIM_ClearFlag(TIM7, TIM_FLAG_Update);
    TIM_ITConfig(TIM7, TIM_IT_Update, ENABLE);

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    nv.NVIC_IRQChannel                   = TIM7_IRQn;
    nv.NVIC_IRQChannelCmd                = ENABLE;
    nv.NVIC_IRQChannelPreemptionPriority = 2;
    nv.NVIC_IRQChannelSubPriority        = 1;
    NVIC_Init(&nv);

    TIM_Cmd(TIM7, ENABLE);
}

void TIM7_IRQHandler(void)
{
    static uint8_t c1 = 0, c2 = 0;

    if (TIM_GetITStatus(TIM7, TIM_IT_Update) == SET) {

        Key_Tick();
        Encoder_Tick1ms();

        c1++;
        if (c1 >= 2) {                      /* ⭐ 2ms：姿态 + 角度环 + 转向环 */
            c1 = 0;
            BMI_ReadAll();
            Attitude_Update();
            Control_Loop();
        }

        c2++;
        if (c2 >= 50) {                     /* 50ms：速度环 */
            c2 = 0;
            Encoder_Update();
            Speed_Loop();
        }

        TIM_ClearITPendingBit(TIM7, TIM_IT_Update);
    }
}

/* ==================== main ==================== */
int main(void)
{
    uint8_t k, kl;
    uint8_t sel = 0;      /* 0=AKp 1=AKd 2=TKp 3=TRM 4=SKp 5=SKi */
    uint16_t i;
    float sum_g = 0, sum_z = 0, sum_p = 0;
    uint32_t disp_t = 0;

    TFT_Init();
    TFT_Clear(BLACK);
    BMI_Init();
    Motor_Init();
    Encoder_Init();
    Key_Init();
    Buzzer_Init();

    PID_Init(&AnglePID, 25.0f,  0.0f,    1.2f, 1000.0f,     0.0f);
    PID_Init(&SpeedPID,  0.002f, 0.0002f, 0.0f,   8.0f, 20000.0f);
    PID_Init(&TurnPID,   2.0f,  0.0f,    0.0f,  400.0f,     0.0f);
    TURN_TRIM = 0.0f;

    TFT_ShowString(10, 5, "BALANCE", CYAN, BLACK, 3);

    TFT_ShowString(10, 45, "CALIB", YELLOW, BLACK, 2);
    TFT_ShowString(10, 70, "HOLD UPRIGHT", YELLOW, BLACK, 1);
    Delay_ms(800);

    for (i = 0; i < 200; i++) {
        BMI_ReadAll();
        sum_g += (float)gy_r;
        sum_z += (float)gz_r;
        sum_p += raw_pitch();
        Delay_ms(10);
    }
    gyro_off = sum_g / 200.0f;
    gz_off   = sum_z / 200.0f;
    angle_offset = sum_p / 200.0f;

    pitch_f = angle_offset;
    pitch   = angle_offset;

    TFT_Fill(0, 40, 240, 90, BLACK);
    TFT_ShowString(10, 45, "READY", GREEN, BLACK, 2);

    TFT_ShowString(10, 68,  "ANG",   GRAY, BLACK, 2);
    TFT_ShowString(10, 93,  "ANGLE", GRAY, BLACK, 2);
    TFT_ShowString(10, 118, "SPEED", GRAY, BLACK, 2);
    TFT_ShowString(10, 143, "PWM L/R", GRAY, BLACK, 2);
    TFT_ShowString(10, 165, "CNT",   GRAY, BLACK, 2);
    TFT_ShowString(10, 187, "GZ",    GRAY, BLACK, 2);
    TFT_ShowString(10, 209, "STATE", GRAY, BLACK, 2);

    TFT_ShowString(10,  238, "AKp", GRAY, BLACK, 2);
    TFT_ShowString(120, 238, "AKd", GRAY, BLACK, 2);
    TFT_ShowString(10,  263, "TKp", GRAY, BLACK, 2);
    TFT_ShowString(120, 263, "TRM", GRAY, BLACK, 2);
    TFT_ShowString(10,  288, "SKp", GRAY, BLACK, 2);
    TFT_ShowString(120, 288, "SKi", GRAY, BLACK, 2);

    Timer_Init();
    Buzzer_Beep(100);

    while (1)
    {
        kl = Get_KeyLong();
        if (kl) {
            run_flag = !run_flag;
            if (run_flag) { fallen = 0; Buzzer_Beep(200); }
            else          { Buzzer_Beep(80); Delay_ms(80); Buzzer_Beep(80); }
        }

        k = Key_GetNum();
        if (k == 1) {
            sel = (sel + 1) % 6;
            Buzzer_Beep(150);
        } else if (k == 2) {
            if (sel == 0) { AnglePID.Kp -= 2.0f;    if (AnglePID.Kp < 0.0f)   AnglePID.Kp = 0.0f; }
            if (sel == 1) { AnglePID.Kd -= 0.1f;    if (AnglePID.Kd < 0.0f)   AnglePID.Kd = 0.0f; }
            if (sel == 2) { TurnPID.Kp  -= 0.2f;    if (TurnPID.Kp  < 0.0f)   TurnPID.Kp  = 0.0f; }
            if (sel == 3) { TURN_TRIM   -= 5.0f;    if (TURN_TRIM < -300.0f)  TURN_TRIM = -300.0f; }
            if (sel == 4) { SpeedPID.Kp -= 0.0005f; if (SpeedPID.Kp < 0.0f)   SpeedPID.Kp = 0.0f; }
            if (sel == 5) { SpeedPID.Ki -= 0.0001f; if (SpeedPID.Ki < 0.0f)   SpeedPID.Ki = 0.0f; }
            Buzzer_Beep(20);
        } else if (k == 3) {
            if (sel == 0) { AnglePID.Kp += 2.0f;    if (AnglePID.Kp > 200.0f)  AnglePID.Kp = 200.0f; }
            if (sel == 1) { AnglePID.Kd += 0.1f;    if (AnglePID.Kd > 8.0f)    AnglePID.Kd = 8.0f; }
            if (sel == 2) { TurnPID.Kp  += 0.2f;    if (TurnPID.Kp  > 20.0f)   TurnPID.Kp  = 20.0f; }
            if (sel == 3) { TURN_TRIM   += 5.0f;    if (TURN_TRIM > 300.0f)   TURN_TRIM = 300.0f; }
            if (sel == 4) { SpeedPID.Kp += 0.0005f; if (SpeedPID.Kp > 0.05f)   SpeedPID.Kp = 0.05f; }
            if (sel == 5) { SpeedPID.Ki += 0.0001f; if (SpeedPID.Ki > 0.01f)   SpeedPID.Ki = 0.01f; }
            Buzzer_Beep(20);
        }

        if (pitch > FALL_ANGLE || pitch < -FALL_ANGLE) {
            fallen = 1;
            run_flag = 0;
            Motor_SetPWM(0, 0);
        }

        disp_t += 10;
        if (disp_t >= 200) {
            disp_t = 0;

            TFT_ShowFloatPad(105, 68,  pitch - angle_offset, 7, GREEN, 2);
            TFT_ShowNumPad(105, 93,  (int32_t)AnglePID.Out, 5, YELLOW, 2);
            TFT_ShowFloatPad(105, 118, SpeedPID.Out, 7, CYAN, 2);

            /* ⭐ 左右实际 PWM（看映射效果）*/
            TFT_ShowNumPad(55,  147, pwm_l_dbg, 5, MAGENTA, 1);
            TFT_ShowNumPad(150, 147, pwm_r_dbg, 5, MAGENTA, 1);

            TFT_ShowNumPad(55,  169, speedL, 6, ORANGE, 1);
            TFT_ShowNumPad(150, 169, speedR, 6, ORANGE, 1);

            TFT_ShowFloatPad(105, 187, gyro_z, 7, WHITE, 2);

            TFT_ShowString(110, 209,
                           fallen ? "FALL" : (run_flag ? "RUN " : "STOP"),
                           fallen ? RED : (run_flag ? GREEN : GRAY), BLACK, 2);

            TFT_ShowFloatPad(50,  238, AnglePID.Kp, 5, sel == 0 ? YELLOW : WHITE, 2);
            TFT_ShowFloatPad(165, 238, AnglePID.Kd, 5, sel == 1 ? YELLOW : WHITE, 2);
            TFT_ShowFloatPad(50,  263, TurnPID.Kp,  5, sel == 2 ? YELLOW : WHITE, 2);
            TFT_ShowFloatPad(165, 263, TURN_TRIM,   5, sel == 3 ? YELLOW : WHITE, 2);
            TFT_ShowFloatPad(50,  288, SpeedPID.Kp, 5, sel == 4 ? YELLOW : WHITE, 2);
            TFT_ShowFloatPad(165, 288, SpeedPID.Ki, 5, sel == 5 ? YELLOW : WHITE, 2);
        }

        Delay_ms(10);
    }
}

