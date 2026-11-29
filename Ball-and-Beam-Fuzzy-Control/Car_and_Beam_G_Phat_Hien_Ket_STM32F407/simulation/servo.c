#include "beam.h"
#include "beam_config.h"
#include <math.h>
static TIM_HandleTypeDef *pwm;
static uint32_t pulse_us;
static int active;

static void write_pulse(long pulse)
{
    if (pulse < (long)BB_JOG_MIN_US) pulse = (long)BB_JOG_MIN_US;
    if (pulse > (long)BB_JOG_MAX_US) pulse = (long)BB_JOG_MAX_US;
    pulse_us = (uint32_t)pulse;
    __HAL_TIM_SET_COMPARE(pwm, TIM_CHANNEL_1, pulse_us);
    if (!active) {
        if (HAL_TIM_PWM_Start(pwm, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
        active = 1;
    }
}
void Servo_Init(TIM_HandleTypeDef *timer)
{
    pwm = timer;
    if (!(BB_JOG_MIN_US < BB_LEVEL_US && BB_LEVEL_US < BB_JOG_MAX_US))
        Error_Handler();
    __HAL_TIM_SET_COMPARE(pwm, TIM_CHANNEL_1, 0U);
}
void Servo_Off(void)
{
    if (active && HAL_TIM_PWM_Stop(pwm, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
    active = 0;
    pulse_us = 0U;
    __HAL_TIM_SET_COMPARE(pwm, TIM_CHANNEL_1, 0U);
}
void Servo_Level(void) { write_pulse(BB_LEVEL_US); }
uint32_t Servo_PulseUs(void) { return pulse_us; }
void Servo_Jog(int direction)
{
    if (active) write_pulse((long)pulse_us + direction * (long)BB_JOG_STEP_US);
}
int Servo_Calibrated(void)
{
    int bracket = (BB_PULSE_POS_US < BB_LEVEL_US && BB_LEVEL_US < BB_PULSE_NEG_US) ||
                  (BB_PULSE_NEG_US < BB_LEVEL_US && BB_LEVEL_US < BB_PULSE_POS_US);
    return bracket && BB_THETA_POS_DEG > 0.0f && BB_THETA_NEG_DEG > 0.0f &&
           BB_PULSE_POS_US >= BB_JOG_MIN_US && BB_PULSE_POS_US <= BB_JOG_MAX_US &&
           BB_PULSE_NEG_US >= BB_JOG_MIN_US && BB_PULSE_NEG_US <= BB_JOG_MAX_US;
}
void Servo_CommandRad(float theta)
{
    float degrees = theta * 57.2957795f;
    float endpoint = theta >= 0.0f ? (float)BB_PULSE_POS_US : (float)BB_PULSE_NEG_US;
    float max_deg = theta >= 0.0f ? BB_THETA_POS_DEG : BB_THETA_NEG_DEG;
    float fraction;
    if (!Servo_Calibrated() || !isfinite(theta)) { Servo_Level(); return; }
    fraction = fabsf(degrees) / max_deg;
    if (fraction > 1.0f) fraction = 1.0f;
    write_pulse((long)(BB_LEVEL_US + fraction * (endpoint - BB_LEVEL_US) + 0.5f));
}
