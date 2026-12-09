#ifndef __MOTOR_H
#define __MOTOR_H

void Motor_Init(void);
void Motor_SetPWM(int16_t Left, int16_t Right);
void Motor_Stop(void);

#endif

