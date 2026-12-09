#ifndef __BMI088_H
#define __BMI088_H

void BMI088_Init(void);
uint8_t BMI088_GetAccID(void);
uint8_t BMI088_GetGyroID(void);
void BMI088_GetData(int16_t *AccX, int16_t *AccY, int16_t *AccZ,
                    int16_t *GyroX, int16_t *GyroY, int16_t *GyroZ);
void BMI088_CalibrateGyro(int16_t *OffX, int16_t *OffY, int16_t *OffZ);

#endif

