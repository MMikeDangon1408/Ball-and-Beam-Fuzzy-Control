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

#ifndef BB_LOG_PERIOD_MS
#ifdef LOG_PERIOD_MS
#define BB_LOG_PERIOD_MS LOG_PERIOD_MS
#else
#define BB_LOG_PERIOD_MS 500U
#endif
#endif
#define UART_RX_QUEUE_SIZE 32U

/* [DIEM DAT] Vi tri (mm, tinh tu moc A gan cam bien) cho phim 1/2/3 tren Hercules.
 * Chon tranh cho ray bi lom o giua thanh. Doi trong beam_config.h neu can:
 *   BB_REF1_MM: vach "2" tren thanh. 0 = chua dat -> dat xe o vach 2, doc x_mm
 *               tren Hercules roi ghi vao beam_config.h, vi du #define BB_REF1_MM 160.0f
 *   BB_REF2_MM: 20 cm.   BB_REF3_MM: 5 cm. */
#ifndef BB_REF1_MM
#define BB_REF1_MM 0.0f
#endif
#ifndef BB_REF2_MM
#define BB_REF2_MM 200.0f
#endif
#ifndef BB_REF3_MM
#define BB_REF3_MM 50.0f
#endif

/* [KICH] "Nhich" thanh khi xe van ket du goc bu da len toi BB_STUCK_MAX_DEG:
 * nghieng them mot cu ngan theo chieu dua xe ve dich roi tra ve, lap lai voi bien do
 * tang dan cho toi khi xe nhuc nhich. Doi trong beam_config.h neu can:
 *   BB_STUCK_KICK_DEG      bien do cu kich dau (do tay servo). 0 = tat cu kich
 *   BB_STUCK_KICK_STEP_DEG xe van ket thi cu sau manh them chung nay
 *   BB_STUCK_KICK_MAX_DEG  bien do toi da cua cu kich
 *   BB_STUCK_KICK_SAMPLES  do dai cu kich (so mau BB_PING_PERIOD_MS)
 *   BB_STUCK_KICK_WAIT     so mau cho (goc bu da tran, xe van dung) truoc moi cu kich */
/* [VUNG GO] Doan ray co go, xe hay ket (nhom do duoc: x khoang 90..110 mm).
 * Khi xe ket TRONG doan nay, khau bu ket va cu nhich manh hon; ngoai doan giu nhu cu.
 * Toa do la x_mm tren Hercules (tinh tu moc A). De doan rong hon go ~1 cm moi phia
 * vi xe thuong ket o chan go. Dat MAX <= MIN de tat. Doi trong beam_config.h neu can. */
#ifndef BB_ROUGH_X_MIN_MM
#define BB_ROUGH_X_MIN_MM 80.0f
#endif
#ifndef BB_ROUGH_X_MAX_MM
#define BB_ROUGH_X_MAX_MM 120.0f
#endif
#ifndef BB_ROUGH_STUCK_MAX_DEG
#define BB_ROUGH_STUCK_MAX_DEG 10.0f   /* goc bu toi da trong vung go (ngoai vung: BB_STUCK_MAX_DEG) */
#endif
#ifndef BB_ROUGH_RAMP_DEG_S
#define BB_ROUGH_RAMP_DEG_S 10.0f      /* toc do tang goc bu trong vung go */
#endif
#ifndef BB_ROUGH_KICK_DEG
#define BB_ROUGH_KICK_DEG 8.0f         /* cu nhich dau tien trong vung go */
#endif
#ifndef BB_ROUGH_KICK_MAX_DEG
#define BB_ROUGH_KICK_MAX_DEG 12.0f    /* cu nhich manh nhat trong vung go */
#endif
#ifndef BB_ROUGH_KEEP
#define BB_ROUGH_KEEP 0.5f             /* xe vua nhuc nhich trong vung go: giu 50% goc bu */
#endif
/* [AN TOAN] Trong vung go, xe chay nhanh hon muc nay (m/s) la da qua go: xoa goc bu va
 * cu nhich ngay, tranh xe vuot go roi bi day tiep lao khoi ray. 0 = tat. */
#ifndef BB_STUCK_CLEAR_V_M_S
#define BB_STUCK_CLEAR_V_M_S 0.08f
#endif

#ifndef BB_STUCK_KICK_DEG
#define BB_STUCK_KICK_DEG 6.0f
#endif
#ifndef BB_STUCK_KICK_STEP_DEG
#define BB_STUCK_KICK_STEP_DEG 2.0f
#endif
#ifndef BB_STUCK_KICK_MAX_DEG
#define BB_STUCK_KICK_MAX_DEG 12.0f
#endif
#ifndef BB_STUCK_KICK_SAMPLES
#define BB_STUCK_KICK_SAMPLES 2U
#endif
#ifndef BB_STUCK_KICK_WAIT
#define BB_STUCK_KICK_WAIT 5U
#endif

#if BB_HAS_FIS
#if BB_FIS_OUTPUTS != 1
#error FUzzy_Controller needs the one-output table exported from Fuzzy.fis
#endif
#if !defined(BB_FIS_E_SCALE) || !defined(BB_FIS_DE_SCALE) || \
    !defined(BB_DIRECT_RAD_SCALE) || !defined(BB_FIS_SLEW_RAD_S)
#error Set the Fuzzy gains and slew limit in beam_config.h before building
#endif
#if !defined(BB_STUCK_DEADBAND_MM) || !defined(BB_STUCK_MOVE_MM) || \
    !defined(BB_STUCK_SAMPLES) || !defined(BB_STUCK_RAMP_DEG_S) || \
    !defined(BB_STUCK_MAX_DEG) || !defined(BB_STUCK_KEEP) || !defined(BB_STUCK_POS_FILTER_S)
#error Copy the BB_STUCK_* block into beam_config.h (BB_STUCK_MAX_DEG 0.0f turns it off)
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
static char mode = 'I';  /* I = PWM off, M = manual/level, P = PD, F = fuzzy */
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
static int automatic(void) { return mode == 'P' || mode == 'F'; }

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
static int fuzzy_slewing;        /* [BU KET] 1 = bo gioi han toc do vua cat lenh, servo chua toi goc yeu cau */

/* [BU KET] Trang thai bu ma sat nghi. Y nghia cac hang so: xem BB_STUCK_* trong beam_config.h. */
static int stuck_enabled = 1;    /* phim K bat/tat khi chay thu */
static float stuck_rad;          /* goc bu hien tai (rad tay servo, cung quy uoc dau voi theta) */
static float stuck_xf_mm;        /* vi tri da loc, chi dung de biet xe co dang chay hay khong */
static float stuck_anchor_mm;    /* moc: vi tri loc phai roi khoi moc > BB_STUCK_MOVE_MM moi la chay */
static float stuck_ref_mm;       /* setpoint dang bu; setpoint doi thi xoa goc bu */
static unsigned stuck_count;     /* so mau lien tiep xe chua dich duoc BB_STUCK_MOVE_MM */
static int stuck_ramping;        /* 1 = xe dang ket va goc bu dang tang */
static int stuck_ready;          /* 0 = vua reset, mau sau nap lai bo loc vi tri */
static int stuck_sign;           /* dau cua e o mau truoc: +1, -1; 0 = dang trong vung dich */
static float stuck_kick_rad;     /* [KICH] cu nghieng them dang phat (rad), cong SAU bo gioi han toc do */
static float stuck_kick_amp_deg; /* [KICH] bien do cua cu kich ke tiep (do tay servo) */
static unsigned stuck_kick_wait; /* [KICH] so mau goc bu da tran ma xe van dung yen */
static unsigned stuck_kick_left; /* [KICH] so mau con lai cua cu kich dang phat */

static float clip(float value, float low, float high)  // clamp gia tri lai
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

#if !defined(BB_FIS_MF)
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

#else
/* [ZE HINH THANG] Suy dien Sugeno truc tiep tren STM32, giong evalfis cua MATLAB:
 * 5 tap mo moi dau vao (bb_mf_e, bb_mf_de: {a b c d}, trimf [a b c] ghi la {a b b c}),
 * AND = prod, giai mo trung binh co trong so (wtaver), 25 luat lay hang so tu bb_table_1.
 * Nho vay bang van la 5x5 nhu cu, chi them hai bang tham so tap mo. */
#if BB_GRID_N != 5U
#error BB_FIS_MF can bang luat 5x5 (BB_GRID_N 5U)
#endif

// -----------------------------
// Input: x da chuan hoa, p = {a, b, c, d} cua mot tap mo (a <= b <= c <= d).
// Output: Do thuoc 0..1. a = b hoac c = d la vai (giong trapmf cua MATLAB).
// Operation: canh len (x - a)/(b - a), dinh = 1, canh xuong (d - x)/(d - c), lay min.
// Used by: fis_infer().
// -----------------------------
static float fis_mf(float x, const float p[4])
{
    float up, down;
    if (x >= p[1]) up = 1.0f;
    else if (x < p[0]) up = 0.0f;
    else up = (x - p[0]) / (p[1] - p[0]);
    if (x <= p[2]) down = 1.0f;
    else if (x > p[3]) down = 0.0f;
    else down = (p[3] - x) / (p[3] - p[2]);
    return up < down ? up : down;
}

// -----------------------------
// Input: e, de da chuan hoa va kep trong [-1, 1].
// Output: U cua bo mo (cung y nghia voi gia tri tra bang cu).
// Operation: Tinh do thuoc 5 tap cua E va DE, trong so luat w = muE * muDE,
//            U = tong(w * hang so luat) / tong(w).
// Used by: control_rad() o mode F.
// -----------------------------
static float fis_infer(float e, float de)
{
    float mu_e[5], mu_de[5], num = 0.0f, den = 0.0f;
    unsigned i, j;
    for (i = 0U; i < 5U; ++i) {
        mu_e[i] = fis_mf(e, bb_mf_e[i]);
        mu_de[i] = fis_mf(de, bb_mf_de[i]);
    }
    for (i = 0U; i < 5U; ++i) {
        for (j = 0U; j < 5U; ++j) {
            float w = mu_e[i] * mu_de[j];
            num += w * bb_table_1[i][j];
            den += w;
        }
    }
    return den > 0.0f ? num / den : 0.0f;
}
#endif

static void reset_fuzzy_angle(uint32_t stamp)
{
    fuzzy_theta_cmd_rad = 0.0f;
    fuzzy_angle_stamp = stamp;
    fuzzy_slewing = 0;
}

/* Rate Limiter after Gain5 in Car_and_Beam. Track the command within the
 * calibrated horn angle so the state never accumulates beyond a servo limit.
 * [BU KET] Ghi lai fuzzy_slewing: 1 neu lan nay bo gioi han phai cat lenh. */
static float limit_fuzzy_angle(float requested_rad, uint32_t stamp)
{
    const float radians_per_degree = 0.01745329252f;
    float target = clip(requested_rad, -BB_THETA_NEG_DEG * radians_per_degree,
                       BB_THETA_POS_DEG * radians_per_degree);
    float wanted = target;

    if (BB_FIS_SLEW_RAD_S > 0.0f) {
        float dt = (stamp - fuzzy_angle_stamp) * 0.001f;
        float max_step = dt * BB_FIS_SLEW_RAD_S;
        target = clip(target, fuzzy_theta_cmd_rad - max_step,
                      fuzzy_theta_cmd_rad + max_step);
    }
    fuzzy_slewing = fabsf(target - wanted) > 1.0e-6f;
    fuzzy_theta_cmd_rad = target;
    fuzzy_angle_stamp = stamp;
    return target;
}

// -----------------------------
// Input: Khong co tham so.
// Output: void. Goc bu ket = 0 va xoa trang thai nhan biet ket.
// Operation: Dat lai bo dem, co tang goc va dau sai so. Mau hop le ke tiep
//            se nap lai bo loc vi tri tu x_mm hien tai.
// Used by: arm() khi vao mode F, stuck_update() khi doi setpoint hoac bu bi tat,
//          command() khi nhan phim K.
// -----------------------------
// -----------------------------
// Input: reset_amplitude = 1 thi cu kich sau quay ve BB_STUCK_KICK_DEG.
// Output: void. Tat cu kich dang phat va xoa bo dem cho.
// Used by: reset_stuck(), stuck_update() khi xe chay lai, toi dich hoac vuot dich.
// -----------------------------
static void stop_kick(int reset_amplitude)
{
    stuck_kick_rad = 0.0f;
    stuck_kick_left = 0U;
    stuck_kick_wait = 0U;
    if (reset_amplitude) stuck_kick_amp_deg = BB_STUCK_KICK_DEG;
}

static void reset_stuck(void)
{
    stuck_rad = 0.0f;
    stuck_count = 0U;
    stuck_ramping = 0;
    stuck_ready = 0;
    stuck_sign = 0;
    stop_kick(1);
}

// -----------------------------
// Input: dt = thoi gian tu mau hop le truoc (s). Doc x_mm, ref_mm (mm), fuzzy_slewing.
// Output: Goc bu ket (rad tay servo) de cong vao goc bo mo truoc limit_fuzzy_angle().
// Operation: 1. Ngoai vung dich, servo da toi goc yeu cau ma vi tri loc khong dich qua
//               BB_STUCK_MOVE_MM trong BB_STUCK_SAMPLES mau -> xe ket.
//            2. Dang ket: tang goc bu BB_STUCK_RAMP_DEG_S theo chieu dua xe ve dich,
//               kep trong +-BB_STUCK_MAX_DEG.
//            3. Xe bat dau chay: ngung tang, giu BB_STUCK_KEEP phan goc bu.
//            4. Toi dich, vuot qua dich hoac doi setpoint: xoa goc bu.
//            5. [KICH] Goc bu da tran BB_STUCK_MAX_DEG ma xe van dung yen BB_STUCK_KICK_WAIT
//               mau: dat stuck_kick_rad = cu nghieng them BB_STUCK_KICK_SAMPLES mau, bien do
//               tang dan tu BB_STUCK_KICK_DEG toi BB_STUCK_KICK_MAX_DEG. update() cong cu kich
//               SAU bo gioi han toc do. Xe nhuc nhich la dung kich.
//            [VUNG GO] Vi tri loc trong BB_ROUGH_X_MIN_MM..BB_ROUGH_X_MAX_MM: dung
//               BB_ROUGH_STUCK_MAX_DEG, BB_ROUGH_RAMP_DEG_S, BB_ROUGH_KICK_DEG..KICK_MAX_DEG,
//               BB_ROUGH_KEEP; xe chay nhanh hon BB_STUCK_CLEAR_V_M_S thi xoa bu ngay.
//               Ngoai vung go: giu nguyen nhu ban truoc.
//            Chieu bu = dau(BB_DIRECT_RAD_SCALE) * dau(e), giong chieu khau P cua bo mo.
// Used by: update() o mode F, moi mau vi tri hop le.
// -----------------------------
static float stuck_update(float dt)
{
    const float radians_per_degree = 0.01745329252f;
    float e_mm = ref_mm - x_mm;
    float limit = BB_STUCK_MAX_DEG * radians_per_degree;
    float ramp_deg_s = BB_STUCK_RAMP_DEG_S;
    float kick_first = BB_STUCK_KICK_DEG, kick_max = BB_STUCK_KICK_MAX_DEG;
    float keep = BB_STUCK_KEEP;
    int sign = e_mm > 0.0f ? 1 : -1;
    int rough;

    if (!stuck_enabled || !(limit > 0.0f)) { reset_stuck(); return 0.0f; }
    if (stuck_ready && ref_mm != stuck_ref_mm) reset_stuck();
    if (!stuck_ready) {
        stuck_xf_mm = x_mm;
        stuck_anchor_mm = x_mm;
        stuck_ref_mm = ref_mm;
        stuck_ready = 1;
    } else {
        stuck_xf_mm += dt / (BB_STUCK_POS_FILTER_S + dt) * (x_mm - stuck_xf_mm);
    }

    /* [VUNG GO] Vi tri loc nam trong doan ray co go: bu va nhich manh hon. */
    rough = BB_ROUGH_X_MAX_MM > BB_ROUGH_X_MIN_MM &&
            stuck_xf_mm >= BB_ROUGH_X_MIN_MM && stuck_xf_mm <= BB_ROUGH_X_MAX_MM;
    if (rough) {
        limit = BB_ROUGH_STUCK_MAX_DEG * radians_per_degree;
        ramp_deg_s = BB_ROUGH_RAMP_DEG_S;
        kick_first = BB_ROUGH_KICK_DEG;
        kick_max = BB_ROUGH_KICK_MAX_DEG;
        keep = BB_ROUGH_KEEP;
    }
    stuck_rad = clip(stuck_rad, -limit, limit);   /* ra khoi vung go: goc bu ve lai muc thuong */

    /* 4. Toi dich hoac vua vuot qua dich: bo goc bu, de bo mo tu giu xe. */
    if (fabsf(e_mm) <= BB_STUCK_DEADBAND_MM || (stuck_sign != 0 && sign != stuck_sign)) {
        stuck_rad = 0.0f;
        stuck_count = 0U;
        stuck_ramping = 0;
        stuck_anchor_mm = stuck_xf_mm;
        stuck_sign = fabsf(e_mm) <= BB_STUCK_DEADBAND_MM ? 0 : sign;
        stop_kick(1);
        return 0.0f;
    }
    stuck_sign = sign;

    /* [AN TOAN] Trong vung go ma xe dang chay nhanh: da qua go, bo goc bu va cu nhich ngay. */
    if (rough && BB_STUCK_CLEAR_V_M_S > 0.0f && fabsf(vel_m_s) > BB_STUCK_CLEAR_V_M_S) {
        stuck_rad = 0.0f;
        stuck_count = 0U;
        stuck_ramping = 0;
        stuck_anchor_mm = stuck_xf_mm;
        stop_kick(0);
        return 0.0f;
    }

    /* 3. Xe da dich duoc: het ket, giu mot phan goc bu de thang ma sat lan. */
    if (fabsf(stuck_xf_mm - stuck_anchor_mm) > BB_STUCK_MOVE_MM) {
        stuck_anchor_mm = stuck_xf_mm;
        stuck_count = 0U;
        stop_kick(0);
        if (stuck_ramping) {
            stuck_ramping = 0;
            stuck_rad *= keep;
        }
        return stuck_rad;
    }

    /* 1. Xe dung yen: chi dem khi servo da toi goc yeu cau (khong bi gioi han toc do). */
    if (!fuzzy_slewing && stuck_count < BB_STUCK_SAMPLES) ++stuck_count;
    if (stuck_count < BB_STUCK_SAMPLES) return stuck_rad;

    /* 2. Ket that: tang dan goc bu cho toi khi xe nhuc nhich. */
    stuck_ramping = 1;
    stuck_rad += (BB_DIRECT_RAD_SCALE < 0.0f ? -1.0f : 1.0f) * (float)sign *
                 ramp_deg_s * radians_per_degree * dt;
    stuck_rad = clip(stuck_rad, -limit, limit);

    /* 5. [KICH] Goc bu da tran ma xe van dung yen: phat cu nghieng them ngan. */
    if (stuck_kick_left > 0U) {
        if (--stuck_kick_left == 0U) stuck_kick_rad = 0.0f;
    } else if (kick_first > 0.0f && fabsf(stuck_rad) >= limit - 1.0e-6f &&
               ++stuck_kick_wait >= BB_STUCK_KICK_WAIT) {
        if (stuck_kick_amp_deg < kick_first) stuck_kick_amp_deg = kick_first;   /* [VUNG GO] */
        if (stuck_kick_amp_deg > kick_max) stuck_kick_amp_deg = kick_max;
        stuck_kick_wait = 0U;
        stuck_kick_left = BB_STUCK_KICK_SAMPLES;
        stuck_kick_rad = (BB_DIRECT_RAD_SCALE < 0.0f ? -1.0f : 1.0f) * (float)sign *
                         stuck_kick_amp_deg * radians_per_degree;
        stuck_kick_amp_deg += BB_STUCK_KICK_STEP_DEG;
        if (stuck_kick_amp_deg > kick_max) stuck_kick_amp_deg = kick_max;
    }
    return stuck_rad;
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
    if (mode == 'F') {
        fis_error = clip(e * BB_FIS_E_SCALE, BB_E_LOW, BB_E_HIGH);
        fis_rate = clip(de * BB_FIS_DE_SCALE, BB_DE_LOW, BB_DE_HIGH);
#if defined(BB_FIS_MF)
        fis_output = fis_infer(fis_error, fis_rate);   /* [ZE HINH THANG] suy dien mo that */
#else
        fis_output = lookup(fis_error, fis_rate);      /* bang tra cu (MF tam giac deu) */
#endif
        fis_theta_req_rad = BB_DIRECT_RAD_SCALE * fis_output;
        return fis_theta_req_rad;
    }
#endif
    return -(BB_KP * e + BB_KD * de);
}

// -----------------------------
// Input: key la P hoac F. Doc hieu chuan cam bien, servo va mau vi tri.
// Output: void. Vao che do yeu cau neu du dieu kien, hoac bao loi qua UART.
// Operation: Kiem tra cap A/B va b_us > a_us, Servo_Calibrated(), bang FIS
//            cho mode F va gain PD cho mode P.
//            Yeu cau mau vi tri hop le, khong cu qua hai chu ky do. Khi
//            dat, phat xung ngang, dat mode va khoi tao lai van toc.
// Used by: command() calls this when Hercules sends P or F.
// -----------------------------
static void arm(char key)
{
    if (!Sonar_PairOK(a_us,b_us) || b_us <= a_us) {
        say("Need valid A near and B far.\r\n"); return;
    }
    if (!Servo_Calibrated()) { say("Enter servo calibration in beam_config.h.\r\n"); return; }
    if (key == 'F') {
#if BB_HAS_FIS
        if (!isfinite(BB_FIS_E_SCALE) || BB_FIS_E_SCALE == 0.0f ||
            !isfinite(BB_FIS_DE_SCALE) || BB_FIS_DE_SCALE == 0.0f ||
            !isfinite(BB_DIRECT_RAD_SCALE) || BB_DIRECT_RAD_SCALE == 0.0f ||
            !isfinite(BB_FIS_SLEW_RAD_S) || BB_FIS_SLEW_RAD_S < 0.0f) {
            say("Check the Fuzzy gains and slew limit in beam_config.h.\r\n");
            return;
        }
        /* [BU KET] Kiem tra hang so bu ket (NaN cung bi loai vi moi phep so sanh deu sai). */
        if (!(BB_STUCK_DEADBAND_MM >= 0.0f) || !(BB_STUCK_MOVE_MM > 0.0f) ||
            BB_STUCK_SAMPLES == 0U || !(BB_STUCK_RAMP_DEG_S >= 0.0f) ||
            !(BB_STUCK_MAX_DEG >= 0.0f) || !(BB_STUCK_POS_FILTER_S >= 0.0f) ||
            !(BB_STUCK_KEEP >= 0.0f && BB_STUCK_KEEP <= 1.0f) ||
            !(BB_STUCK_KICK_DEG >= 0.0f) || !(BB_STUCK_KICK_STEP_DEG >= 0.0f) ||
            !(BB_STUCK_KICK_MAX_DEG >= BB_STUCK_KICK_DEG) || BB_STUCK_KICK_SAMPLES == 0U ||
            BB_STUCK_KICK_WAIT == 0U ||
            !(BB_ROUGH_STUCK_MAX_DEG >= 0.0f) || !(BB_ROUGH_RAMP_DEG_S >= 0.0f) ||
            !(BB_ROUGH_KICK_DEG >= 0.0f) || !(BB_ROUGH_KICK_MAX_DEG >= BB_ROUGH_KICK_DEG) ||
            !(BB_ROUGH_KEEP >= 0.0f && BB_ROUGH_KEEP <= 1.0f) || !(BB_STUCK_CLEAR_V_M_S >= 0.0f)) {
            say("Check BB_STUCK_* in beam_config.h.\r\n");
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
    if (mode == 'F') { reset_fuzzy_angle(HAL_GetTick()); reset_stuck(); }
#endif
    have_sample = 0; vel_m_s = 0;
    say(key == 'P' ? "RUN PD\r\n" : "RUN FUZZY\r\n");
#if BB_HAS_FIS
    if (key == 'F') {
        say("FIS FUzzy_Controller / Controller2 / Fuzzy.fis\r\n");
        say(stuck_enabled && BB_STUCK_MAX_DEG > 0.0f ? "STUCK COMP ON (K toggles)\r\n"
                                                     : "STUCK COMP OFF (K toggles)\r\n");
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
// Input: mm = diem dat cua phim (BB_REF1_MM..BB_REF3_MM), key = '1'..'3'.
// Output: void. Cap nhat ref_mm va bao "SET r_mm=..." giong lenh R<mm>;.
// Operation: Bo qua va nhac cau hinh neu mm nam ngoai (0, BB_SPAN_MM].
//            Bu ket tu xoa khi ref_mm doi (xem stuck_update()).
// Used by: command() cho phim 1/2/3.
// -----------------------------
static void set_ref_key(float mm, char key)
{
    char line[80];
    if (!(mm > 0.0f && mm <= (float)BB_SPAN_MM)) {
        snprintf(line, sizeof(line), "Key %c: set BB_REF%c_MM in beam_config.h (1..%u mm).\r\n",
                 key, key, (unsigned)BB_SPAN_MM);
        say(line);
        return;
    }
    ref_mm = mm;
    snprintf(line, sizeof(line), "SET r_mm=%ld\r\n", rounded(mm));
    say(line);
}

// -----------------------------
// Input: k la mot byte lenh ASCII nhan qua UART.
// Output: void. Dieu phoi che do, servo, diem dat, luot do va thong bao.
// Operation: Doi chu thuong sang chu hoa. Xu ly X (tat PWM) va S (ve ngang)
//            truoc de co the huy luot do hoac lenh R dang nhap. R<mm>;
//            dat diem tuy chon. A/B/V mo luot do, N va +/- chinh tay,
//            1/2/3 doi diem dat (BB_REF1/2/3_MM), K bat/tat bu ket,
//            P/F xin vao tu dong, ? in tro giup.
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
    case 'P': case 'F': arm(key); break;
    case '1': set_ref_key(BB_REF1_MM, '1'); break;   /* [DIEM DAT] vach 2 */
    case '2': set_ref_key(BB_REF2_MM, '2'); break;   /* [DIEM DAT] 20 cm */
    case '3': set_ref_key(BB_REF3_MM, '3'); break;   /* [DIEM DAT] 5 cm */
#if BB_HAS_FIS
    case 'K':   /* [BU KET] bat/tat bu ket, ke ca khi dang chay F, de so sanh co/khong bu */
        stuck_enabled = !stuck_enabled;
        reset_stuck();
        if (BB_STUCK_MAX_DEG <= 0.0f) say("STUCK COMP OFF (BB_STUCK_MAX_DEG = 0)\r\n");
        else say(stuck_enabled ? "STUCK COMP ON\r\n" : "STUCK COMP OFF\r\n");
        break;
#endif
    case '?':
        say("A/B/V capture; N level, +/- jog, P/F run, S level stop, X off, 1/2/3 ref, R<mm>; custom ref\r\n");
        {
            char line[80];
            snprintf(line, sizeof(line), "1 = %ld mm, 2 = %ld mm, 3 = %ld mm (0 = chua dat)\r\n",
                     rounded(BB_REF1_MM), rounded(BB_REF2_MM), rounded(BB_REF3_MM));
            say(line);
        }
#if BB_HAS_FIS
        say("K stuck compensation + kick on/off (mode F)\r\n");
        {
            char zone[96];
            snprintf(zone, sizeof(zone), "Rough zone %ld..%ld mm: stuck max %ld deg, kick %ld..%ld deg\r\n",
                     rounded(BB_ROUGH_X_MIN_MM), rounded(BB_ROUGH_X_MAX_MM), rounded(BB_ROUGH_STUCK_MAX_DEG),
                     rounded(BB_ROUGH_KICK_DEG), rounded(BB_ROUGH_KICK_MAX_DEG));
            say(zone);
        }
#endif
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
//            [SUA] Mot mau loi o P/F: giu nguyen lenh servo dang phat (khong giat
//            ve ngang). Hai mau loi lien tiep, hoac gian doan mau qua hai chu ky
//            khi co mau truoc, moi ve ngang va chuyen M (FAULT).
//            [BU KET] Mode F: theta = goc bo mo + stuck_update(), roi qua bo gioi han toc do.
//            Uoc luong van toc tu hai mau hop le va loc thong thap.
//            Trong P/F, doi sai so mm sang m. de = -vel_m_s de tranh
//            xung dao ham khi Hercules doi diem dat.
// Used by: Beam_Task() updates feedback outside a capture batch.
// -----------------------------
static void update(uint32_t stamp)
{
    float previous = x_mm, dt;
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
            /* [SUA] Ban cu goi Servo_Level() ngay mau loi dau tien: thanh bi giat ve ngang
             * 1 nhip va bo gioi han goc bi xoa, xe khung lai giua duong. Nay 1 mau loi chi
             * giu nguyen lenh cu; 2 mau loi lien tiep moi ve ngang + FAULT nhu truoc. */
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
        vel_m_s += dt/(BB_VEL_FILTER_S+dt) * ((x_mm-previous)*0.001f/dt - vel_m_s);
    }
    have_sample = 1; missed = 0; last_valid = stamp;
    if (automatic()) {
        float theta = control_rad((ref_mm-x_mm)*0.001f,-vel_m_s);
#if BB_HAS_FIS
        if (mode == 'F') {
            /* [BU KET] dt that giua hai mau hop le (sau 1 mau loi la 2 chu ky). */
            float dt_s = (elapsed > 0U && elapsed <= 3U*BB_PING_PERIOD_MS) ?
                         elapsed*0.001f : BB_PING_PERIOD_MS*0.001f;
            theta = limit_fuzzy_angle(theta + stuck_update(dt_s), stamp);
            theta += stuck_kick_rad;   /* [KICH] cong sau bo gioi han toc do de cu kich du nhanh */
        }
#endif
        Servo_CommandRad(theta);
    }
}

// -----------------------------
// Input: stamp tinh bang ms va trang thai mau, diem dat, servo hien tai.
// Output: void. Gui trang thai. Mode F gui them tin hieu FIS cung t_ms,
//         gom ca stuck_mdeg = goc bu ket dang cong them (mili-do tay servo).
// Operation: Co ECHO va cap moc dat thi in r_mm, x_mm, v_mm_s, ok, pwm_us.
//            Nhanh con lai in echo_us, raw_mm va trang thai loi/calib.
//            ok cho biet mau vi tri dat kiem tra. pwm_us la xung lenh servo.
// Used by: Beam_Task() sends periodic telemetry at the same rate in I, M, P and F.
// -----------------------------
static void log_sample(uint32_t stamp)
{
    char line[170];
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
    if (mode == 'F' && last_position_ok) {
        snprintf(line, sizeof(line),
                 "F t_ms=%lu E_milli=%ld DE_milli=%ld u_milli=%ld "
                 "theta_req_mdeg=%ld theta_cmd_mdeg=%ld stuck_mdeg=%ld kick_mdeg=%ld\r\n",
                 (unsigned long)stamp, rounded(1000.0f * fis_error), rounded(1000.0f * fis_rate),
                 rounded(1000.0f * fis_output), rounded(57295.7795f * fis_theta_req_rad),
                 rounded(57295.7795f * fuzzy_theta_cmd_rad), rounded(57295.7795f * stuck_rad),
                 rounded(57295.7795f * stuck_kick_rad));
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
