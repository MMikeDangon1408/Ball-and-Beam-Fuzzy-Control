#ifndef MOCK_MAIN_H
#define MOCK_MAIN_H
#include <stdint.h>
typedef struct {uint32_t compare;} TIM_HandleTypeDef;
typedef struct {uint32_t ErrorCode, RxState;} UART_HandleTypeDef;
enum {HAL_OK, HAL_ERROR, HAL_TIMEOUT, HAL_UART_ERROR_NONE=0, HAL_UART_STATE_READY=0, HAL_UART_STATE_BUSY_RX=1, USART2_IRQn=38};
enum {UART_FLAG_ORE, TIM_CHANNEL_1=1, TRIG_GPIO_Port=1, ECHO_GPIO_Port=2, TRIG_Pin=1, ECHO_Pin=2, GPIO_PIN_SET=1, GPIO_PIN_RESET=0};
extern unsigned mock_irq;
static inline uint32_t NVIC_GetEnableIRQ(unsigned irq){(void)irq;return mock_irq;}
static inline uint32_t __get_PRIMASK(void){return 0;}
static inline void __disable_irq(void){}
static inline void __set_PRIMASK(uint32_t s){(void)s;}
#define __HAL_UART_GET_FLAG(p,f) ((void)(p), (void)(f), 0)
#define __HAL_UART_CLEAR_OREFLAG(p) ((void)(p))
#define __HAL_TIM_SET_COMPARE(t,c,val) ((void)(c), (t)->compare=(val))
#define __HAL_TIM_GET_COUNTER(t) ((void)(t),0U)
int HAL_UART_Transmit(UART_HandleTypeDef*, uint8_t*,uint16_t,uint32_t);
int HAL_UART_Receive_IT(UART_HandleTypeDef*,uint8_t*,uint16_t);
int HAL_UART_Receive(UART_HandleTypeDef*,uint8_t*,uint16_t,uint32_t);
int HAL_TIM_Base_Start(TIM_HandleTypeDef*);
int HAL_TIM_PWM_Start(TIM_HandleTypeDef*,uint32_t);
int HAL_TIM_PWM_Stop(TIM_HandleTypeDef*,uint32_t);
int HAL_GPIO_ReadPin(unsigned,unsigned);
void HAL_GPIO_WritePin(unsigned,unsigned,unsigned);
uint32_t HAL_GetTick(void);
void Error_Handler(void);
#endif
