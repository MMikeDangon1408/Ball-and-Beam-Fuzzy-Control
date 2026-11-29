/*
 * Dieu phoi chuong trinh Ball & Beam.
 * main.c goi Beam_Init() mot lan, sau do goi Beam_Task() trong while (1).
 * hcsr04.c do ECHO va doi vi tri. mg995.c doi goc lenh thanh PWM.
 */
#include "beam.h"
#include "beam_config.h"
#include "beam_fis_table.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "beam_stiction.h"
#include "beam_stall.h"

#ifndef BB_LOG_PERIOD_MS
#ifdef LOG_PERIOD_MS
#define BB_LOG_PERIOD_MS LOG_PERIOD_MS
#else
#define BB_LOG_PERIOD_MS 500U
#endif
#endif
#define UART_RX_QUEUE_SIZE 32U

#if BB_HAS_FIS
#if BB_FIS_OUTPUTS != 1
#error FUzzy_Controller needs the one-output table exported from Fuzzy.fis
#endif
#if !defined(BB_FIS_E_SCALE) || !defined(BB_FIS_DE_SCALE) || \
    !defined(BB_DIRECT_RAD_SCALE) || !defined(BB_FIS_SLEW_RAD_S)
#error Set the Fuzzy gains and slew limit in beam_config.h before building
#endif
#endif

static UART_HandleTypeDef *port;
static int use_uart_rx_irq;
static uint8_t uart_rx_byte;
/* USART2 interrupt writes head; Beam_Task() reads data and advances tail. */
static volatile uint8_t uart_rx_queue[UART_RX_QUEUE_SIZE];
static volatile unsigned uart_rx_head, uart_rx_tail;
static volatile int uart_rx_lost;

static enum { REF_IDLE, REF_EMPTY, REF_NUMBER, REF_INVALID } ref_input;
static uint32_t requested_mm;

/* a_us, b_us, width tinh bang us. last_ping, last_valid tinh bang ms. */
static uint32_t a_us, b_us, width, last_ping, last_valid;
static uint32_t last_log_ms;
static float x_mm, ref_mm, vel_m_s;
static int have_sample, last_position_ok;
static unsigned missed;
static char mode = 'I';  /* I = PWM off, M = manual, P = PD, F = fuzzy, G = stall recovery */
static char batch;       /* A/B/V = dang thu mot luot. 0 = do binh thuong. */
static uint32_t samples[21];
static unsigned attempts, good;

// -----------------------------
// Input: s la chuoi C can gui. port la handle UART do Beam_Init() luu.
// Output: void. Gui cac ky tu trong s len UART.
// Operation: Lay do dai bang strlen() va goi HAL_UART_Transmit() voi
//            timeout 30 ms.
// Used by: Beam_Init(), command(), read_reference(), service_uart(),
//          start_batch(), collect(), arm(), update() and log_sample().
// -----------------------------
static void say(const char *s)
{
    HAL_UART_Transmit(port, (uint8_t *)s, (uint16_t)strlen(s), 30U);
}

// -----------------------------
// Input: uart la handle cua UART vua nhan xong mot byte.
// Output: void. Byte duoc dua vao hang doi de xu ly trong Beam_Task().
// Operation: Luu byte neu con cho, sau do dang ky nhan byte tiep theo.
// Used by: HAL_UART_IRQHandler() calls this inside the USART2 interrupt.
// -----------------------------
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{
    unsigned next;
    if (uart != port || uart->ErrorCode != HAL_UART_ERROR_NONE) return;

    next = (uart_rx_head + 1U) % UART_RX_QUEUE_SIZE;
    if (next == uart_rx_tail) {
        uart_rx_lost = 1;
    } else {
        uart_rx_queue[uart_rx_head] = uart_rx_byte;
        uart_rx_head = next;
    }
    (void)HAL_UART_Receive_IT(uart, &uart_rx_byte, 1U);
}

// -----------------------------
// Input: uart la handle cua UART bao loi.
// Output: void. Danh dau du lieu nhan co the da mat.
// Operation: Bao cho Beam_Task() huy lenh nhan do. Neu HAL da dung nhan,
//            service_uart() se khoi dong lai sau khi thoat ngat.
// Used by: HAL_UART_IRQHandler() calls this on UART receive errors.
// -----------------------------
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == port) uart_rx_lost = 1;
}

// -----------------------------
// Input: x la gia tri float can hien thi.
// Output: Gia tri long da lam tron.
// Operation: Goi lroundf() de lay so nguyen gan nhat khi ghi log.
// Used by: collect() and log_sample() format measurements for UART.
// -----------------------------
static long rounded(float x) { return lroundf(x); }

// -----------------------------
// Input: Khong co tham so. Doc mode cua chuong trinh.
// Output: 1 neu mode la P hoac F, 0 neu o che do khac.
// Operation: So sanh mode voi hai che do dieu khien tu dong.
// Used by: start_batch(), update(), and Beam_Task() choose the active path.
// -----------------------------
static int automatic(void) { return mode == 'P' || mode == 'F' || mode == 'G'; }

// -----------------------------
// Input: Khong co tham so. Servo_Level() dung xung moc BB_LEVEL_US.
// Output: void. Phat xung moc ngang, chuyen mode sang M va xoa missed.
// Operation: Goi Servo_Level() de dua co cau ve tu the giu mang ngang
//            theo moc da hieu chuan.
// Used by: command() handles N and S. arm() sets the level command before
//          enabling auto mode. update() exits auto mode after a fault.
// -----------------------------
static void level(void)
{
    Servo_Level();
    mode = 'M';
    missed = 0U;
}

// -----------------------------
// Input: key la A, B hoac V tu Hercules.
// Output: void. Khoi tao batch, attempts, good va cac co mau vi tri.
// Operation: Khi dang o P/F, yeu cau S truoc. Khi bat dau luot moi, xoa
//            moc cu tuong ung neu key la A hoac B. V dung cap moc hien co.
// Used by: command() starts a capture before Beam_Task() calls collect().
// -----------------------------
static void start_batch(char key)
{
    if (automatic()) { say("Use S before calibration.\r\n"); return; }
    batch = key;
    attempts = good = 0U;
    if (key == 'A') a_us = 0U;
    if (key == 'B') b_us = 0U;
    have_sample = last_position_ok = 0;
    say("Capturing 21 samples. Hold the ball still.\r\n");
}

// -----------------------------
// Input: width la do rong ECHO cua lan thu hien tai. batch la A, B hoac V.
// Output: void. Ket thuc luot bang log thong ke va cap nhat a_us hoac b_us
//         neu dang lay moc A hoac B va du mau hop le.
// Operation: Chen width khac 0 vao mang mau theo thu tu tang dan. Sau 21
//            lan thu, lay trung vi neu good >= 17. In ready theo ket qua
//            Sonar_PairOK(). In batch_x_mm neu du mau va cap moc hop le,
//            sau do dat batch = 0 de tro ve luong do binh thuong.
// Used by: Beam_Task() passes one ECHO measurement per capture attempt.
// -----------------------------
static void collect(void)
{
    char line[150];
    unsigned j;
    uint32_t median = 0U;
    if (width) {
        j = good;
        while (j > 0U && samples[j-1U] > width) {
            samples[j] = samples[j-1U];
            --j;
        }
        samples[j] = width;
        ++good;
    }
    if (++attempts < 21U) return;
    if (good >= 17U) {
        median = (samples[(good-1U)/2U] + samples[good/2U]) / 2U;
        if (batch == 'A') a_us = median;
        if (batch == 'B') b_us = median;
    }
    snprintf(line, sizeof(line),
             "%c good=%u/21 median_us=%lu min_us=%lu max_us=%lu a_us=%lu b_us=%lu ready=%d\r\n",
             batch, good, (unsigned long)median, (unsigned long)(good ? samples[0] : 0),
             (unsigned long)(good ? samples[good-1U] : 0), (unsigned long)a_us,
             (unsigned long)b_us, Sonar_PairOK(a_us,b_us));
    say(line);
    if (good >= 17U && Sonar_PairOK(a_us,b_us)) {
        snprintf(line,sizeof(line),"batch_x_mm=%ld\r\n",
                 rounded(Sonar_PositionMm(median,a_us,b_us)));
        say(line);
    }
    batch = 0;
}
#if BB_HAS_FIS
/* F inputs and requested angle for the log. The slew limiter starts at level. */
static float fis_error, fis_rate, fis_output, fis_theta_req_rad;
static float fuzzy_theta_cmd_rad;
static uint32_t fuzzy_angle_stamp;
static StictionState stiction;
static StallGuard stall_guard;

static float clip(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

// -----------------------------
// Input: value da scale, bien low/high cua truc luoi va con tro part.
// Output: Chi so nut thap cua o luoi (0 den BB_GRID_N - 2). Ghi vi tri
//         tuong doi trong o vao *part, tu 0 den 1.
// Operation: Doi value sang vi tri tren luoi. Kep gia tri ngoai mien vao
//            nut dau hoac nut cuoi cua truc.
// Used by: lookup() locates the cell and interpolation fraction on each axis.
// -----------------------------
static unsigned grid_index(float value, float low, float high, float *part)
{
    float index;
    unsigned i;
    if (value <= low) { *part = 0; return 0U; }
    if (value >= high) { *part = 1; return BB_GRID_N-2U; }
    index = (value-low)/(high-low)*(BB_GRID_N-1U);
    i = (unsigned)index;
    if (i >= BB_GRID_N-1U) { *part = 1; return BB_GRID_N-2U; }
    *part = index-i;
    return i;
}

// -----------------------------
// Input: e va de da chuan hoa va kep tren hai truc cua bang FIS.
// Output: Gia tri float noi suy cua ngo ra FIS do.
// Operation: Tim o luoi, noi suy theo DE tren hai hang E va noi suy theo E.
// Used by: control_rad() reads the FIS output table in mode F.
// -----------------------------
static float lookup(float e, float de)
{
    float fraction_e, fraction_de, lower, upper;
    unsigned i = grid_index(e, BB_E_LOW, BB_E_HIGH, &fraction_e);
    unsigned j = grid_index(de, BB_DE_LOW, BB_DE_HIGH, &fraction_de);
    lower = bb_table_1[i][j] * (1.0f - fraction_de) + bb_table_1[i][j+1U] * fraction_de;
    upper = bb_table_1[i+1U][j] * (1.0f - fraction_de) + bb_table_1[i+1U][j+1U] * fraction_de;
    return lower * (1.0f - fraction_e) + upper * fraction_e;
}

static void reset_fuzzy_angle(uint32_t stamp)
{
    fuzzy_theta_cmd_rad = 0.0f;
    fuzzy_angle_stamp = stamp;
}

/* Rate Limiter after Gain5 in Car_and_Beam. Track the command within the
 * calibrated horn angle so the state never accumulates beyond a servo limit. */
static float limit_fuzzy_angle(float requested_rad, uint32_t stamp, float slew_rad_s)
{
    const float radians_per_degree = 0.01745329252f;
    float target = clip(requested_rad, -BB_THETA_NEG_DEG * radians_per_degree,
                       BB_THETA_POS_DEG * radians_per_degree);

    if (slew_rad_s > 0.0f) {
        float dt = (stamp - fuzzy_angle_stamp) * 0.001f;
        float max_step = dt * slew_rad_s;
        target = clip(target, fuzzy_theta_cmd_rad - max_step,
                      fuzzy_theta_cmd_rad + max_step);
    }
    fuzzy_theta_cmd_rad = target;
    fuzzy_angle_stamp = stamp;
    return target;
}
#endif

// -----------------------------
// Input: e = r - x (m), de = -vel_m_s (m/s). Dung mode, gain va bang FIS.
// Output: Goc tay servo yeu cau tinh tu moc mang ngang (float, rad).
// Operation: P dung gain PD. F chuan hoa e va de, tra bang de lay u,
//            sau do nhan radian moi don vi u va doi sang dau cua xe that.
// Used by: update() applies the F slew limit and sends the command to the servo.
// -----------------------------
static float control_rad(float e, float de)
{
#if BB_HAS_FIS
    if (mode == 'F' || mode == 'G') {
        fis_error = clip(e * BB_FIS_E_SCALE, BB_E_LOW, BB_E_HIGH);
        fis_rate = clip(de * BB_FIS_DE_SCALE, BB_DE_LOW, BB_DE_HIGH);
        fis_output = lookup(fis_error, fis_rate);
        fis_theta_req_rad = BB_DIRECT_RAD_SCALE * fis_output;
        return fis_theta_req_rad;
    }
#endif
    return -(BB_KP * e + BB_KD * de);
}

// -----------------------------
// Input: key la P, F hoac G. Doc hieu chuan cam bien, servo va mau vi tri.
// Output: void. Vao che do yeu cau neu du dieu kien, hoac bao loi qua UART.
// Operation: Kiem tra cap A/B va b_us > a_us, Servo_Calibrated(), bang FIS
//            cho mode F va gain PD cho mode P.
//            Yeu cau mau vi tri hop le, khong cu qua hai chu ky do. Khi
//            dat, phat xung ngang, dat mode va khoi tao lai van toc.
// Used by: command() calls this when Hercules sends P, F or G.
// -----------------------------
static void arm(char key)
{
    if (!Sonar_PairOK(a_us,b_us) || b_us <= a_us) {
        say("Need valid A near and B far.\r\n"); return;
    }
    if (!Servo_Calibrated()) { say("Enter servo calibration in beam_config.h.\r\n"); return; }
    if (key == 'F' || key == 'G') {
#if BB_HAS_FIS
        if (!isfinite(BB_FIS_E_SCALE) || BB_FIS_E_SCALE == 0.0f ||
            !isfinite(BB_FIS_DE_SCALE) || BB_FIS_DE_SCALE == 0.0f ||
            !isfinite(BB_DIRECT_RAD_SCALE) || BB_DIRECT_RAD_SCALE == 0.0f ||
            !isfinite(BB_FIS_SLEW_RAD_S) || BB_FIS_SLEW_RAD_S < 0.0f) {
            say("Check the Fuzzy gains and slew limit in beam_config.h.\r\n");
            return;
        }
        if (key == 'G' && !stall_configured()) {
            say("G needs measured BB_STICTION_* and valid BB_STALL_*.\r\n");
            return;
        }
        if (!stiction_configured()) {
            say("Check BB_STICTION_* in beam_config.h.\r\n");
            return;
        }
#else
        say("Export Fuzzy.fis to beam_fis_table.h first.\r\n");
        return;
#endif
    }
    if (key == 'P' && !(BB_KP > 0 && BB_KD >= 0)) {
        say("Enter PD gains in SI units.\r\n"); return;
    }
    if (!have_sample || !last_position_ok || HAL_GetTick()-last_valid > 2U*BB_PING_PERIOD_MS) {
        say("Need fresh in-range position.\r\n"); return;
    }
    level(); mode = key;
#if BB_HAS_FIS
    if (mode == 'F' || mode == 'G') {
        reset_fuzzy_angle(HAL_GetTick());
        if (mode == 'F') reset_stiction(&stiction, ref_mm);
        else reset_stall(&stall_guard, HAL_GetTick(), ref_mm, x_mm);
    }
#endif
    have_sample = 0; vel_m_s = 0;
    say(key == 'P' ? "RUN PD\r\n" : "RUN FUZZY\r\n");
#if BB_HAS_FIS
    if (key == 'F' || key == 'G') {
        say("FIS FUzzy_Controller / Controller2 / Fuzzy.fis\r\n");
        if (key == 'G') say("RUN G STALL RECOVERY\r\n");
        else say(stiction_enabled() ? "STICTION ON\r\n" : "STICTION OFF\r\n");
    }
#endif
}

// -----------------------------
// Input: key la ky tu ASCII trong lenh R<mm>; vi du R120;.
// Output: 1 neu da xu ly ky tu, 0 neu ky tu thuoc lenh don khac.
// Operation: R bat dau lenh, doc so nguyen theo mm. Chi cap nhat ref_mm
//            khi den dau ket thuc va so nam trong 0..BB_SPAN_MM.
// Used by: command() calls this before checking the single-character keys.
// -----------------------------
static int read_reference(char key)
{
    uint32_t digit;
    const uint32_t limit = BB_SPAN_MM;

    if (key == 'R') {
        requested_mm = 0U;
        ref_input = batch ? REF_INVALID : REF_EMPTY;
        return 1;
    }
    if (ref_input == REF_IDLE) return 0;

    if (key == ';' || key == '\r' || key == '\n') {
        char line[72];
        int valid = ref_input == REF_NUMBER;
        ref_input = REF_IDLE;
        if (batch) {
            say("Wait for A/B/V capture to finish.\r\n");
        } else if (valid) {
            ref_mm = (float)requested_mm;
            snprintf(line, sizeof(line), "SET r_mm=%lu\r\n", (unsigned long)requested_mm);
            say(line);
        } else {
            snprintf(line, sizeof(line), "Use R<mm>; with an integer from 0 to %lu.\r\n",
                     (unsigned long)limit);
            say(line);
        }
        return 1;
    }

    if (ref_input == REF_INVALID) return 1;
    if (key < '0' || key > '9') {
        ref_input = REF_INVALID;
        return 1;
    }

    digit = (uint32_t)(key - '0');
    if (requested_mm > limit / 10U ||
        (requested_mm == limit / 10U && digit > limit % 10U)) {
        ref_input = REF_INVALID;
    } else {
        requested_mm = requested_mm * 10U + digit;
        ref_input = REF_NUMBER;
    }
    return 1;
}

// -----------------------------
// Input: k la mot byte lenh ASCII nhan qua UART.
// Output: void. Dieu phoi che do, servo, diem dat, luot do va thong bao.
// Operation: Doi chu thuong sang chu hoa. Xu ly X (tat PWM) va S (ve ngang)
//            truoc de co the huy luot do hoac lenh R dang nhap. R<mm>;
//            dat diem tuy chon. A/B/V mo luot do, N va +/- chinh tay,
//            1/2/3 doi diem dat, P/F xin vao tu dong, ? in tro giup.
// Used by: service_uart() dispatches each byte received on UART.
// -----------------------------
static void command(uint8_t k)
{
    char key = (char)k;
    if (key >= 'a' && key <= 'z') key = (char)(key-'a'+'A');
    if (key == 'X') {
        ref_input = REF_IDLE;
        Servo_Off(); mode = 'I'; batch = 0;
        say("STOP PWM OFF\r\n"); return;
    }
    if (key == 'S') {
        ref_input = REF_IDLE;
        level(); batch = 0; say("STOP LEVEL\r\n"); return;
    }
    if (read_reference(key)) return;
    if (batch) return;
    switch (key) {
    case 'A': case 'B': case 'V': start_batch(key); break;
    case 'N': level(); say("MANUAL LEVEL\r\n"); break;
    case '+': case '-':
        if (mode != 'M') { say("Use N for manual.\r\n"); break; }
        Servo_Jog(key == '+' ? 1 : -1);
        break;
    case 'P': case 'F': case 'G': arm(key); break;
    case '1': ref_mm = BB_SPAN_MM/3.0f; break;
    case '2': ref_mm = BB_SPAN_MM/2.0f; break;
    case '3': ref_mm = 2.0f*BB_SPAN_MM/3.0f; break;
    case '?':
        say("A/B/V capture; N level, +/- jog, P/F run, G stall recovery, S level stop, X off, 1/2/3 ref, R<mm>; custom ref\r\n");
        break;
    default: break;
    }
}

// -----------------------------
// Input: Hang doi byte nhan tu ngat USART2.
// Output: void. Xu ly toi da mot byte moi lan goi.
// Operation: Lay byte trong doan ngan bao ve khoi ngat, roi goi command()
//            ben ngoai doan do. Khi mat byte, bo lenh dang nhan.
// Used by: Beam_Task() calls this before checking the measurement period.
// -----------------------------
static void service_uart(void)
{
    uint32_t irq_state;
    int lost, have_byte = 0;
    uint8_t key = 0U;

    /* Older CubeMX builds poll USART2. Enable its interrupt in CubeMX to
     * receive a multi-byte R command during sensor reads. */
    if (!use_uart_rx_irq) {
        if (__HAL_UART_GET_FLAG(port, UART_FLAG_ORE)) {
            __HAL_UART_CLEAR_OREFLAG(port);
            ref_input = REF_INVALID;
            say("UART data lost. Resend R<mm>; or send S to stop.\r\n");
        } else if (HAL_UART_Receive(port, &key, 1U, 0U) == HAL_OK) {
            command(key);
        }
        return;
    }
    irq_state = __get_PRIMASK();
    __disable_irq();
    if (port->RxState == HAL_UART_STATE_READY) {
        if (__HAL_UART_GET_FLAG(port, UART_FLAG_ORE)) {
            __HAL_UART_CLEAR_OREFLAG(port);
            uart_rx_lost = 1;
        }
        (void)HAL_UART_Receive_IT(port, &uart_rx_byte, 1U);
    }
    lost = uart_rx_lost;
    if (lost) {
        uart_rx_tail = uart_rx_head;
        uart_rx_lost = 0;
    } else if (uart_rx_tail != uart_rx_head) {
        key = uart_rx_queue[uart_rx_tail];
        uart_rx_tail = (uart_rx_tail + 1U) % UART_RX_QUEUE_SIZE;
        have_byte = 1;
    }
    __set_PRIMASK(irq_state);

    if (lost) {
        ref_input = REF_INVALID;
        say("UART data lost. Resend R<mm>; or send S to stop.\r\n");
    } else if (have_byte) {
        command(key);
    }
}

// -----------------------------
// Input: stamp la moc bat dau lan do (ms). Dung width (us), a_us, b_us,
//        ref_mm va trang thai tu mau truoc.
// Output: void. Cap nhat x_mm, vel_m_s, co mau hop le va goc lenh neu o P/F.
// Operation: Doi ECHO sang mm, kiem tra mien va tuy chon loai buoc nhay.
//            Mot mau loi o P/F phat xung ngang. Hai mau loi lien tiep,
//            hoac gian doan mau qua hai chu ky khi co mau truoc, ve M.
//            Uoc luong van toc tu hai mau hop le va loc thong thap.
//            Trong P/F, doi sai so mm sang m. de = -vel_m_s de tranh
//            xung dao ham khi Hercules doi diem dat.
// Used by: Beam_Task() updates feedback outside a capture batch.
// -----------------------------
static void update(uint32_t stamp)
{
    float previous = x_mm, dt;
    float raw_velocity = 0.0f;
    uint32_t elapsed = stamp-last_valid;
    int calibrated = Sonar_PairOK(a_us,b_us);
    last_position_ok = 0;
    if (width && calibrated) {
        x_mm = Sonar_PositionMm(width,a_us,b_us);
        last_position_ok = x_mm >= 0.0f && x_mm <= BB_SPAN_MM;
        if (BB_MAX_BALL_M_S > 0.0f && have_sample &&
            fabsf(x_mm-previous) > BB_MAX_BALL_M_S*elapsed + BB_NOISE_MARGIN_MM)
            last_position_ok = 0;
    }
    if (!last_position_ok) {
        have_sample = 0;
        vel_m_s = 0;
        if (automatic()) {
            Servo_Level();
#if BB_HAS_FIS
            if (mode == 'F' || mode == 'G') {
                reset_fuzzy_angle(stamp);
                if (mode == 'F') interrupt_stiction(&stiction);
                else interrupt_stall(&stall_guard, stamp, previous);
            }
#endif
            if (++missed >= 2U) { level(); say("FAULT echo/range; manual level.\r\n"); }
        }
        return;
    }
    if (automatic() && have_sample && elapsed > 2U*BB_PING_PERIOD_MS) {
        level(); say("FAULT stale; manual level.\r\n");
    }
    if (!have_sample || elapsed == 0 || elapsed > 2U*BB_PING_PERIOD_MS) vel_m_s = 0;
    else {
        dt = elapsed * 0.001f;
        // Doi chenh lech x tu mm sang m truoc khi tinh van toc m/s.
        raw_velocity = (x_mm-previous)*0.001f/dt;
        vel_m_s += dt/(BB_VEL_FILTER_S+dt) * (raw_velocity - vel_m_s);
    }
    have_sample = 1; missed = 0; last_valid = stamp;
    if (automatic()) {
        float theta = control_rad((ref_mm-x_mm)*0.001f,-vel_m_s);
#if BB_HAS_FIS
        if (mode == 'F' || mode == 'G') {
            float slew = BB_FIS_SLEW_RAD_S;
            if (mode == 'G') {
                theta = stall_angle(&stall_guard, stamp, ref_mm, x_mm, vel_m_s,
                                    raw_velocity, theta, &slew);
            } else {
                theta = compensate_stiction(&stiction, stamp, ref_mm, x_mm, vel_m_s,
                                            raw_velocity, theta, fuzzy_theta_cmd_rad, &slew);
            }
            theta = limit_fuzzy_angle(theta, stamp, slew);
        }
#endif
        Servo_CommandRad(theta);
    }
}

// -----------------------------
// Input: stamp tinh bang ms va trang thai mau, diem dat, servo hien tai.
// Output: void. Gui trang thai. Mode F gui them tin hieu FIS cung t_ms.
// Operation: Co ECHO va cap moc dat thi in r_mm, x_mm, v_mm_s, ok, pwm_us.
//            Nhanh con lai in echo_us, raw_mm va trang thai loi/calib.
//            ok cho biet mau vi tri dat kiem tra. pwm_us la xung lenh servo.
// Used by: Beam_Task() sends periodic telemetry at the same rate in I, M, P and F.
// -----------------------------
static void log_sample(uint32_t stamp)
{
    char line[145];
    long raw = width ? rounded(width*10.0f/58.0f) : -1L;
    if (width && Sonar_PairOK(a_us,b_us)) {
        snprintf(line,sizeof(line),
                 "t_ms=%lu mode=%c r_mm=%ld x_mm=%ld v_mm_s=%ld ok=%d pwm_us=%lu\r\n",
                 (unsigned long)stamp,mode,rounded(ref_mm),rounded(x_mm),
                 rounded(1000.0f*vel_m_s),last_position_ok,(unsigned long)Servo_PulseUs());
    } else {
        snprintf(line,sizeof(line),"t_ms=%lu mode=%c echo_us=%lu raw_mm=%ld %s pwm_us=%lu\r\n",
                 (unsigned long)stamp,mode,(unsigned long)width,raw,
                 width ? "CAL_REQUIRED" : "NO_VALID_ECHO",(unsigned long)Servo_PulseUs());
    }
    say(line);
#if BB_HAS_FIS
    if (mode == 'G' && last_position_ok) {
        snprintf(line, sizeof(line),
                 "G stl=%c reason=%c pulses=%u spot=%u E_milli=%ld DE_milli=%ld "
                 "theta_cmd_mdeg=%ld\r\n",
                 (char)stall_guard.phase, stall_guard.reason, stall_guard.attempts,
                 stall_guard.strikes, rounded(1000.0f * fis_error),
                 rounded(1000.0f * fis_rate), rounded(57295.7795f * fuzzy_theta_cmd_rad));
        say(line);
    }
    if (mode == 'F' && last_position_ok) {
        snprintf(line, sizeof(line),
                 "F t_ms=%lu E_milli=%ld DE_milli=%ld u_milli=%ld "
                 "theta_req_mdeg=%ld theta_cmd_mdeg=%ld stc=%c try=%u\r\n",
                 (unsigned long)stamp, rounded(1000.0f * fis_error), rounded(1000.0f * fis_rate),
                 rounded(1000.0f * fis_output), rounded(57295.7795f * fis_theta_req_rad),
                 rounded(57295.7795f * fuzzy_theta_cmd_rad),
                 stiction_enabled() ? (char)stiction.phase : '-', stiction.attempts);
        say(line);
    }
#endif
}

// -----------------------------
// Input: echo_timer = TIM2, pwm_timer = TIM1, uart = handle USART2.
// Output: void. Khoi tao hai module, luu handle UART va nap moc A/B.
// Operation: Luu port, goi Sonar_Init() va Servo_Init(), doc BB_SAVED_A_US
//            va BB_SAVED_B_US, dat ref_mm o giua AB va khoi tao moc thoi
//            gian do/log. Nhan qua ngat neu NVIC USART2 da bat. Mode I, PWM tat.
// Used by: main.c calls this once after initializing the peripherals.
// -----------------------------
void Beam_Init(TIM_HandleTypeDef *echo_timer, TIM_HandleTypeDef *pwm_timer, UART_HandleTypeDef *uart)
{
    port = uart;
    Sonar_Init(echo_timer);
    Servo_Init(pwm_timer);
    a_us = BB_SAVED_A_US; b_us = BB_SAVED_B_US;
    ref_mm = BB_SPAN_MM/2.0f;
    last_ping = HAL_GetTick();
    last_log_ms = last_ping;
    uart_rx_head = uart_rx_tail = 0U;
    uart_rx_lost = 0;
    ref_input = REF_IDLE;
    use_uart_rx_irq = (NVIC_GetEnableIRQ(USART2_IRQn) != 0U);
    if (use_uart_rx_irq && HAL_UART_Receive_IT(port, &uart_rx_byte, 1U) != HAL_OK) {
        say("UART RX initialization failed.\r\n");
    }
    say("Ball and Beam. I=PWM off. Send ? for commands.\r\n");
}

// -----------------------------
// Input: Khong co tham so. Dung UART, HAL_GetTick() va trang thai he.
// Output: void. Xu ly lenh va cap nhat mot lan do khi den ky.
// Operation: Kiem tra mot byte UART truoc. Den ky thi do width. Neu dang
//            thu A/B/V, goi collect() roi tra ve. O luong do binh thuong,
//            goi update() moi ky do, gui log khi du BB_LOG_PERIOD_MS.
// Used by: main.c calls this continuously inside while (1).
// -----------------------------
void Beam_Task(void)
{
    uint32_t stamp;
    service_uart();

    // Nut "Den ky do?" trong so do. return dua luong chay ve while (1).
    stamp = HAL_GetTick();
    if (stamp-last_ping < BB_PING_PERIOD_MS) return;
    last_ping = stamp;
    width = Sonar_ReadUs();

    // Nut "Dang thu A, B hoac V?". Moi lan thu chi xu ly mot mau.
    if (batch) { collect(); return; }

    // Luong do binh thuong cap nhat hoi tiep, sau do kiem tra nhip gui log.
    update(stamp);
    if (stamp - last_log_ms >= BB_LOG_PERIOD_MS) {
        last_log_ms = stamp;
        log_sample(stamp);
    }
}
