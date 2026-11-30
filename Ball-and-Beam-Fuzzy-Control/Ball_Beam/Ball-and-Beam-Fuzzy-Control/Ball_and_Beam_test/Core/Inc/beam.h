#ifndef BEAM_H  //Header guard 
#define BEAM_H
#include "main.h"
#include <stdint.h>

/* Public application interface, called after CubeMX initialization. */
void Beam_Init(TIM_HandleTypeDef *echo_timer, TIM_HandleTypeDef *pwm_timer,
               UART_HandleTypeDef *uart);
void Beam_Task(void);

/* Interfaces between the three modules. */
void Sonar_Init(TIM_HandleTypeDef *timer);
uint32_t Sonar_ReadUs(void);
int Sonar_PairOK(uint32_t a, uint32_t b);
float Sonar_PositionMm(uint32_t width, uint32_t a, uint32_t b);
void Servo_Init(TIM_HandleTypeDef *timer);
void Servo_Off(void);
void Servo_Level(void);
void Servo_Jog(int direction);
int Servo_Calibrated(void);
void Servo_CommandRad(float theta);
uint32_t Servo_PulseUs(void);
#endif
