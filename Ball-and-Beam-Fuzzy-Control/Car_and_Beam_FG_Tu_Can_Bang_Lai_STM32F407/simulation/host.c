#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "main.h"
#include "../Core/Src/ball_beam.c"
unsigned mock_irq;
static uint32_t mock_tick, mock_width;
static uint8_t *rx_ptr;
static int polled = -1;
static char rows[32768];
static TIM_HandleTypeDef servo_timer, sonar_timer;
static UART_HandleTypeDef uart;
uint32_t HAL_GetTick(void){return mock_tick;}
int HAL_UART_Transmit(UART_HandleTypeDef *p,uint8_t *s,uint16_t n,uint32_t t){
    size_t len=strlen(rows); (void)p;(void)t;
    assert(len+n<sizeof(rows)); memcpy(rows+len,s,n);rows[len+n]=0;return HAL_OK;
}
int HAL_UART_Receive_IT(UART_HandleTypeDef *p,uint8_t *s,uint16_t n){assert(n==1);rx_ptr=s;p->RxState=HAL_UART_STATE_BUSY_RX;return HAL_OK;}
int HAL_UART_Receive(UART_HandleTypeDef *p,uint8_t *s,uint16_t n,uint32_t t){(void)p;(void)t;assert(n==1);if(polled<0)return HAL_TIMEOUT;*s=(uint8_t)polled;polled=-1;return HAL_OK;}
void Error_Handler(void){abort();}
int HAL_TIM_Base_Start(TIM_HandleTypeDef*t){(void)t;return HAL_OK;}
int HAL_TIM_PWM_Start(TIM_HandleTypeDef*t,uint32_t ch){(void)t;(void)ch;return HAL_OK;}
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef*t,uint32_t ch){(void)t;(void)ch;return HAL_OK;}
int HAL_GPIO_ReadPin(unsigned a,unsigned b){(void)a;(void)b;return 0;}
void HAL_GPIO_WritePin(unsigned a,unsigned b,unsigned c){(void)a;(void)b;(void)c;}
uint32_t Sonar_ReadUs(void){return mock_width;}
void reset_test(unsigned irq){
    mock_irq=irq; mock_tick=0; mode='I'; have_sample=last_position_ok=0;
    missed=0; batch=0; vel_m_s=0; mock_width=0; uart.RxState=HAL_UART_STATE_READY;
    polled=-1; rx_ptr=NULL; rows[0]=0; Beam_Init(&sonar_timer,&servo_timer,&uart);
}
void send_key(char k){
    if(mock_irq){assert(rx_ptr);*rx_ptr=(uint8_t)k;uart.RxState=HAL_UART_STATE_READY;HAL_UART_RxCpltCallback(&uart);}
    else polled=(unsigned char)k;
    Beam_Task();
}
void sample_at(uint32_t tick,uint32_t width_in){mock_tick=tick;mock_width=width_in;Beam_Task();}
const char* get_rows(void){return rows;}
int mode_now(void){return mode;}
int pulse_now(void){return (int)Servo_PulseUs();}
float ref_now(void){return ref_mm;}
float v_now(void){return vel_m_s;}


/* Geometry and validation are the same as the STM32 ultrasonic module.
 * On the host Sonar_ReadUs is driven by the simulated cart. */
int Sonar_PairOK(uint32_t a, uint32_t b)
{
    uint32_t delta = a > b ? a - b : b - a;
    return a >= 100U && a <= 24000U && b >= 100U && b <= 24000U &&
           delta * 300U >= BB_SPAN_MM * 1400U &&
           delta * 300U <= BB_SPAN_MM * 2100U;
}

float Sonar_PositionMm(uint32_t echo, uint32_t a, uint32_t b)
{
    return BB_SPAN_MM * ((float)echo - (float)a) / ((float)b - (float)a);
}

void Sonar_Init(TIM_HandleTypeDef *timer) { (void)timer; }

float pos_now(void) { return x_mm; }
#if BB_HAS_FIS
float requested_theta(void) { return fis_theta_req_rad; }
float commanded_theta(void) { return fuzzy_theta_cmd_rad; }
int stiction_phase(void) { return stiction_enabled() ? (int)stiction.phase : '-'; }
unsigned boost_count(void) { return stiction.attempts; }
int pulse_for_theta(float theta) { Servo_CommandRad(theta); return (int)Servo_PulseUs(); }
#endif

#if BB_HAS_FIS
int stall_phase(void) { return (int)stall_guard.phase; }
int stall_reason(void) { return stall_guard.reason; }
unsigned stall_count(void) { return stall_guard.attempts; }
float e_norm(void) { return fis_error; }
float de_norm(void) { return fis_rate; }
#endif
