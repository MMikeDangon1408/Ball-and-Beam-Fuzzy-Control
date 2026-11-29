/* STM32F407 / STM32Cube HAL. Standalone bench calibration, no control loop.
 * CubeMX: TIM2 at 1 MHz, ARR = 0xFFFFFFFF, internal clock.
 * GPIO labels TRIG (push-pull output, initially low), ECHO (input).
 * CubeMX: USART2, PA2 TX / PA3 RX, 115200 8N1, no hardware flow control.
 * In main.c declare:
 * void BeamCal_Run(TIM_HandleTypeDef *timer, UART_HandleTypeDef *uart);
 * Call BeamCal_Run(&htim2, &huart2) after the MX_* initialization calls.
 * UART commands: A = first point, B = second point, V = verification.
 * Keil Watch: write cal_cmd = 1, 2, or 3 for the same commands.
 * CAL_SPAN_MM is the distance between the two ball-center marks.
 * To retain a pair after reset, enter the measured median widths below.
 */
#include "main.h"
#include <stdint.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#define CAL_SPAN_MM 300U
#define SAVED_A_US 0U
#define SAVED_B_US 0U
#define BATCH_SIZE 21U
#define MIN_GOOD   17U

volatile uint32_t cal_cmd, cal_busy, cal_done, cal_good, cal_bad;
volatile uint32_t median_us, min_us, max_us;
volatile uint32_t a_us = SAVED_A_US, b_us = SAVED_B_US;
volatile uint32_t sample_ok, echo_us, cal_ready;
volatile float raw_cm, x_cm, batch_x_cm;

/* All elapsed times use subtraction modulo 2^32 (full-width TIM2). */
static uint32_t now_us(TIM_HandleTypeDef *timer)
{
    return __HAL_TIM_GET_COUNTER(timer);
}

static int echo_high(void)
{
    return HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_SET;
}

static uint32_t read_width(TIM_HandleTypeDef *timer)
{
    uint32_t start, rise, width;
    if (echo_high()) return 0U;

    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_SET);
    start = now_us(timer);
    while ((uint32_t)(now_us(timer) - start) < 12U) {}
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);

    start = now_us(timer);
    while (!echo_high()) {
        if ((uint32_t)(now_us(timer) - start) >= 30000U) return 0U;
    }
    rise = now_us(timer);
    while (echo_high()) {
        if ((uint32_t)(now_us(timer) - rise) >= 30000U) return 0U;
    }
    width = now_us(timer) - rise;
    return (width >= 100U && width <= 24000U) ? width : 0U;
}

static int pair_plausible(void)
{
    uint32_t a = a_us, b = b_us;
    uint32_t span = (a > b) ? a - b : b - a;
    /* Bench sanity check scaled from a 1400–2100 us range over 300 mm. */
    return a && b &&
           span * 300U >= CAL_SPAN_MM * 1400U &&
           span * 300U <= CAL_SPAN_MM * 2100U;
}

static float position_cm(uint32_t width)
{
    return ((float)CAL_SPAN_MM / 10.0f) * ((float)width - (float)a_us) / ((float)b_us - (float)a_us);
}

static uint32_t take_sample(TIM_HandleTypeDef *timer)
{
    uint32_t width;
    HAL_Delay(70U);
    width = read_width(timer);
    echo_us = width;
    sample_ok = (width != 0U);
    raw_cm = width ? (float)width / 58.0f : NAN;
    x_cm = (width && cal_ready) ? position_cm(width) : NAN;
    return width;
}

static void sort_widths(uint32_t values[], uint32_t count)
{
    uint32_t i, j, value;
    for (i = 1U; i < count; ++i) {
        value = values[i];
        for (j = i; j > 0U && values[j - 1U] > value; --j)
            values[j] = values[j - 1U];
        values[j] = value;
    }
}

static void capture_batch(TIM_HandleTypeDef *timer, uint32_t command)
{
    uint32_t values[BATCH_SIZE], count = 0U, i, width;
    cal_busy = command;
    cal_good = cal_bad = median_us = min_us = max_us = 0U;
    batch_x_cm = NAN;
    /* A failed recapture invalidates that endpoint, including the old value. */
    if (command == 1U) a_us = 0U;
    if (command == 2U) b_us = 0U;
    cal_ready = (uint32_t)pair_plausible();
    for (i = 0U; i < BATCH_SIZE; ++i) {
        width = take_sample(timer);
        if (width) values[count++] = width;
    }
    cal_good = count;
    cal_bad = BATCH_SIZE - count;
    if (count) {
        sort_widths(values, count);
        min_us = values[0];
        max_us = values[count - 1U];
    }
    if (count >= MIN_GOOD) {
        median_us = (values[(count - 1U) / 2U] + values[count / 2U]) / 2U;
        if (command == 1U) a_us = median_us;
        if (command == 2U) b_us = median_us;
        cal_ready = (uint32_t)pair_plausible();
        if (cal_ready) batch_x_cm = position_cm(median_us);
    }
    ++cal_done;
    cal_busy = 0U;
}

static void uart_write(UART_HandleTypeDef *uart, const char *line)
{
    (void)HAL_UART_Transmit(uart, (const uint8_t *)line,
                            (uint16_t)strlen(line), 100U);
}

static uint32_t uart_command(UART_HandleTypeDef *uart)
{
    uint8_t key;
    HAL_StatusTypeDef status = HAL_UART_Receive(uart, &key, 1U, 0U);

    /* The terminal sends one command at a time. Clear overrun if it sent a burst. */
    if (__HAL_UART_GET_FLAG(uart, UART_FLAG_ORE) != RESET) {
        __HAL_UART_CLEAR_OREFLAG(uart);
    }
    if (status != HAL_OK) return 0U;

    switch (key) {
    case 'A':
    case 'a': return 1U;
    case 'B':
    case 'b': return 2U;
    case 'V':
    case 'v': return 3U;
    default: return 0U;
    }
}

static long rounded_mm(float cm)
{
    float mm = 10.0f * cm;
    return (long)(mm + (mm >= 0.0f ? 0.5f : -0.5f));
}

void BeamCal_Run(TIM_HandleTypeDef *timer, UART_HandleTypeDef *uart)
{
    char line[160];
    uint32_t command;
    uint32_t last_log_ms;

    if (HAL_TIM_Base_Start(timer) != HAL_OK) Error_Handler();
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
    cal_ready = (uint32_t)pair_plausible();
    raw_cm = x_cm = batch_x_cm = NAN;

    (void)snprintf(line, sizeof(line),
                   "\r\nHC-SR04: A / B / V. One key, no Enter. Span=%lu mm"
                   "  a_us=%lu  b_us=%lu  ready=%lu\r\n",
                   (unsigned long)CAL_SPAN_MM, (unsigned long)a_us,
                   (unsigned long)b_us, (unsigned long)cal_ready);
    uart_write(uart, line);
    last_log_ms = HAL_GetTick();

    for (;;) {
        command = uart_command(uart);
        if (cal_cmd >= 1U && cal_cmd <= 3U) {
            command = cal_cmd;
            cal_cmd = 0U;
        }
        if (command >= 1U && command <= 3U) {
            uart_write(uart, "Capturing 21 samples. Hold the ball still.\r\n");
            capture_batch(timer, command);
            (void)snprintf(line, sizeof(line),
                           "%c good=%lu/21 median_us=%lu min_us=%lu max_us=%lu"
                           " a_us=%lu b_us=%lu ready=%lu\r\n",
                           "ABV"[command - 1U], (unsigned long)cal_good,
                           (unsigned long)median_us, (unsigned long)min_us,
                           (unsigned long)max_us, (unsigned long)a_us,
                           (unsigned long)b_us, (unsigned long)cal_ready);
            uart_write(uart, line);
            if (cal_good >= MIN_GOOD && cal_ready) {
                (void)snprintf(line, sizeof(line), "batch_x_mm=%ld\r\n",
                               rounded_mm(batch_x_cm));
                uart_write(uart, line);
            }
            last_log_ms = HAL_GetTick();
            continue;
        }

        (void)take_sample(timer);
        if ((uint32_t)(HAL_GetTick() - last_log_ms) < 500U) continue;
        last_log_ms = HAL_GetTick();
        if (!sample_ok) {
            uart_write(uart, "NO_VALID_ECHO\r\n");
        } else if (cal_ready) {
            (void)snprintf(line, sizeof(line), "echo_us=%lu x_mm=%ld\r\n",
                           (unsigned long)echo_us, rounded_mm(x_cm));
            uart_write(uart, line);
        } else {
            (void)snprintf(line, sizeof(line),
                           "echo_us=%lu raw_mm=%ld  CAL_REQUIRED\r\n",
                           (unsigned long)echo_us, rounded_mm(raw_cm));
            uart_write(uart, line);
        }
    }
}
