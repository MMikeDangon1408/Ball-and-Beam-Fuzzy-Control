#include "beam.h"
#include "beam_config.h"

// Con tro luu dia chi cua handle TIM2 (&htim2). Tu khoa static gioi han
// viec truy cap ten clock_us trong file nay.
static TIM_HandleTypeDef *clock_us; //Khai báo 1 bien con tro toàn cuc dùng de luu address struct Timer (&htim2).

// -----------------------------
// Input: void. Dùng clock_us de doc TIM2 dã chon trong Sonar_Init().
// Output: So dem hien tai cua TIM2 (uint32_t). 1cnt = 1 µs.
// Operation: 
//    1. Ðoc thanh ghi CNT. Lay <so doc sau> - <so doc truoc> gian dã trôi qua.
//    2. Gtri thoi gian hien tai (CNT) duoc lay = cach goi now_us 
//    3. Thay vì moi lan can doc thoi gian phai gõ dài dòng __HAL_TIM_GET_COUNTER(clock_us) --> chi can goi now_us().
// Used by: Sonar_ReadUs() reads the counter to time the TRIG pulse, check
//          the receive timeout, and measure the ECHO pulse width.
// -----------------------------
static uint32_t now_us(void) { return __HAL_TIM_GET_COUNTER(clock_us); } 


// -----------------------------
// Input: timer là con tro den TIM2 (&htim2), do Beam_Init() truyen vào. (clock_us = timer)
//        CubeMX dã cau hình TIM2 dem tang moi 1 µs.
// Output: void. Khi khoi dong thành công, TIM2 chay và chân TRIG (PB0) -> Low.
// Operation: Luu timer vào clock_us de dùng cho các lan do sau, kéo TRIG -> Low,
//            roi start TIM2. If HAL báo loi, gei Error_Handler().
// Used by: Beam_Init() in 'ball_beam.c' calls this at startup. now_us() uses
//          the saved timer handle to read the running counter.
// -----------------------------
void Sonar_Init(TIM_HandleTypeDef *timer)
{
    clock_us = timer; //
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
    if (HAL_TIM_Base_Start(clock_us) != HAL_OK) Error_Handler();
}


// -----------------------------
// Input: void. Ðoc chân ECHO (PB1) và dùng TIM2 de do thoi gian.
// Output: Ðo rong xung ECHO tính bang us (uint32_t), tu 100 us den 24000 us. (Cong thuc: d_cm = t_us/58 -> t_us)
//         ==> Return 0 if ECHO dã cao ngay tu dau || "Timeout" || do rong ngoài khoang (<100 || >24000).
// Operation: Khi ECHO = Low phát xung TRIG khoang 12 µs trên PB0 roi doc PB1 liên tuc.
//           Khi ECHO = High, luu counter vào rise. Khi ECHO = Low, lay <new counter> - <rise>.
//           Hai vòng cho ECHO dùng chung gioi han 30 ms (wait time tu quy dinh), tính tu lúc ket thúc xung TRIG.
// Used by: Beam_Task() in 'ball_beam.c' stores the return value in width.
//          - collect() adds valid widths to the current A, B, or V batch.
//          - update() uses width for calibrated position conversion. 
//          - log_sample() computes raw_mm by rounding [width * 10 / 58] and
//            uses width to determine the echo status.
// -----------------------------
uint32_t Sonar_ReadUs(void)
{   //'start': thoi diem bat dau dem khoang cho , 'rise': phat hien canh len, 'width': khoang thgian giu muc cao
	uint32_t start, rise, width;  
    if (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_SET) return 0U;  //GPIO_PIN_SET nghia là HIGH, GPIO_PIN_RESET nghia là LOW
	// 1. TRIG: phat 1 xung TRIG len PB0 --> wait ~12us --> keo TRIG xuong thap
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_SET);
    start = now_us();
    while ((uint32_t)(now_us() - start) < 12U) {}  //wait
    HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);
	
	// 2. ECHO: gan lai 'start' --> Mark thoi diem wait ECHO
    start = now_us();
    while (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_RESET) {
        if ((uint32_t)(now_us() - start) >= 30000U) return 0U;  // wait ECHO -> HIGH, if t>30us => return 0
    }
    rise = now_us();
    while (HAL_GPIO_ReadPin(ECHO_GPIO_Port, ECHO_Pin) == GPIO_PIN_SET) {
        if ((uint32_t)(now_us() - start) >= 30000U) return 0U;  // wait ECHO -> LOW, if t>30us => return 0
    }
    width = now_us() - rise;  // sau khi có rise => Lay now - rise = dô rông 
    return width >= 100U && width <= 24000U ? width : 0U;  // so sanh span co thuoc (100 -> 24000us?)
}


// -----------------------------
// Input: a và b là do rong ECHO (µs) tai hai moc A và B. 'ball_beam.c' truyen a_us và b_us vào.
// Output: 1 if (A,B) pass condition, else 0 (type: int).
// Operation: <So lon> - <So nho> chênh delta. (a&b) nam trong khoang:
//            100 -> 24000 µs. If hai vach cách nhau 300 mm, delta = 1400 -> 2100 µs.
//            Voi khoang cach khac => nguong cho delta thay doi theo BB_SPAN_MM.
//            Hàm arm() trong 'ball_beam.c' ktra thêm b_us > a_us trc khi chay tu dông.
// Used by: The following Operations in ball_beam.c use the validation result. (Output: 0/1)
//          - collect() prints ready and checks whether to report batch_x_mm.
//          - update() checks the calibration before converting width to x_mm.
//          - arm() checks the pair and also requires b_us > a_us for auto mode.
//          - log_sample() selects the calibrated position or raw echo/status log.
// -----------------------------
int Sonar_PairOK(uint32_t a, uint32_t b) // a = 0mm, b = 300mm
{
    uint32_t delta = a > b ? a - b : b - a;
    return a >= 100U && a <= 24000U && b >= 100U && b <= 24000U &&
           delta * 300U >= BB_SPAN_MM * 1400U &&
           delta * 300U <= BB_SPAN_MM * 2100U;
}


// -----------------------------
// Input: width là span ECHO can chuyen doi (us). a và b là do rong tai 2 moc (µs).
//        Noi goi dã ktra width khác 0 và (a,b) hop le (b >< a).
//        BB_SPAN_MM trong beam_config.h là khoang cách that giua hai vach tâm bóng (mm). (30cm)
// Output: Ball Postion tính tu muc A (0mm) (float, mm). If: Position = A => return 0, Position = B => return BB_SPAN_MM.
// Operation: (width - a) / (b - a) => Vi tri bong tren AB  
//          --> * BB_SPAN_MM. Neu width nam ngoài hai moc, ket qua cung nam ngoài doan AB.
// Used by: update() trong 'ball_beam.c': Ket qua duoc gan x_mm (x_mm = Sonar_PositionMm(width,a_us,b_us);)
// -----------------------------
float Sonar_PositionMm(uint32_t width, uint32_t a, uint32_t b)
{
    return BB_SPAN_MM * ((float)width - (float)a) / ((float)b - (float)a);
}
