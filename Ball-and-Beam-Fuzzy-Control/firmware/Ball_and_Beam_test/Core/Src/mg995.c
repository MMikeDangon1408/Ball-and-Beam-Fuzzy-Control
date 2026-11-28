#include "beam.h"
#include "beam_config.h"
#include <math.h>
static TIM_HandleTypeDef *pwm;  // Handle TIM1. Bien chi dung trong file nay. Servo_Init() nhan va luu dia chi &htim1 qua Beam_Init()
static uint32_t pulse_us;       // Do rong xung lenh da dat, tinh bang us. Hercules: pwm_us
static int active;              // Flag theo doi PWM on/off: 1 khi module da bat kenh PWM, 0 khi da tat. 

//==============================
/* Tong hop cac ham trong file:
- write_pulse(pulse)
- Servo_Init(timer)
- Servo_Off()
- Servo_Level()
- Servo_PulseUs()
- Servo_Jog(direction)
- Servo_Calibrated()
- Servo_CommandRad(theta) */
// Khi Theta > 0, bong lan ve phia sensor, else bong lan xa sensor, Theta == 0 tay servo nam ngang
//==============================

// -----------------------------
// Input: pulse la do rong xung lenh mong muon (long, us).
// Output: void. Cap nhat 'pulse_us' va thanh ghi CCR1 cua TIM1.
// Operation: Gioi han pulse trong BB_JOG_MIN_US den BB_JOG_MAX_US, doi sang
//            uint32_t va ghi CCR1. Bat PWM CH1 neu active == 0 (Neu kenh dang tat). Neu HAL bao
//            loi khi bat PWM, goi Error_Handler().
// Used by: Servo_Level(), Servo_Jog(), and Servo_CommandRad() use this helper
//          to apply their pulse-width commands to TIM1_CH1 on PE9.   ==> VD: write_pulse(1500)
// -----------------------------
static void write_pulse(long pulse)
{
    if (pulse < (long)BB_JOG_MIN_US) pulse = (long)BB_JOG_MIN_US;  // Ca Manual va Auto deu thuoc vung JOG_MIN -> JOG_MAX
    if (pulse > (long)BB_JOG_MAX_US) pulse = (long)BB_JOG_MAX_US;
    pulse_us = (uint32_t)pulse;
	
	//Prescaler(PSC): 167, ARR = 19999, counter up => f_CNT = 168MHz/(PSC+1) = 1MHz => T_PWM = (ARR+1)/f_CNT
	__HAL_TIM_SET_COMPARE(pwm, TIM_CHANNEL_1, pulse_us);  //code --> phan cung: Ghi pulse vao CCR1
	
	//Bat PWM CH1 va ktra Error
    if (!active) {
        if (HAL_TIM_PWM_Start(pwm, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
        active = 1;
    }
}

// -----------------------------
// Input: timer la con tro den handle TIM1 (&htim1) do Beam_Init() truyen vao.
// Output: void. Luu timer vao pwm va dat CCR1 == 0 khi khoi tao.
// Operation: Kiem tra BB_LEVEL_US nam giua hai gioi han xung. Goi
//            Error_Handler() neu cau hinh sai. Lenh PWM dau tien se duoc
//            phat khi write_pulse() duoc goi.
// Used by: Beam_Init() in 'ball_beam.c' calls this at startup. 
// -----------------------------
void Servo_Init(TIM_HandleTypeDef *timer)
{
    pwm = timer;
    if (!(BB_JOG_MIN_US < BB_LEVEL_US && BB_LEVEL_US < BB_JOG_MAX_US))
        Error_Handler();
    __HAL_TIM_SET_COMPARE(pwm, TIM_CHANNEL_1, 0U);
}

// -----------------------------
// Input: void. Dung pwm va active da luu trong file.
// Output: void. Tat PWM CH1. Dat active, pulse_us va CCR1 ve 0.
// Operation: Neu active == 1, goi HAL_TIM_PWM_Stop(). Bao loi neu HAL tra
//            ve khac HAL_OK. Sau do xoa trang thai xung lenh.
// Used by: command() in ball_beam.c handles the X key by stopping PWM.
//          log_sample() subsequently reports pwm_us=0.
// -----------------------------
void Servo_Off(void)
{
    if (active && HAL_TIM_PWM_Stop(pwm, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
    active = 0;
    pulse_us = 0U;
    __HAL_TIM_SET_COMPARE(pwm, TIM_CHANNEL_1, 0U);
}

// -----------------------------
// Input: void. Read BB_LEVEL_US trong beam_config.h.
// Output: void. Dat do rong xung lenh ung voi moc ngang da cau hinh.
// Operation: Goi write_pulse(BB_LEVEL_US). Lan goi nay cung bat PWM neu
//            kenh dang tat.
// Used by: - level() in 'ball_beam.c' handles N, S, and entry into auto mode.
//          - update() calls this when position feedback fails validation in
//            auto mode. 
//          - Servo_CommandRad() uses it as a fallback.
// -----------------------------
void Servo_Level(void) { write_pulse(BB_LEVEL_US); }

// -----------------------------
// Input: void. Doc bien pulse_us cua module servo.
// Output: Do rong xung lenh da dat (uint32_t, us). PWM off tuong ung 0U.
// Operation: Tra ve gia tri da luu sau khi gioi han xung lenh.
// Used by: log_sample() in ball_beam.c prints the return value as pwm_us.
// -----------------------------
uint32_t Servo_PulseUs(void) { return pulse_us; }
// ==> Hàm này viet de goi --> Doc gia tri pulse cho tien thoi: pulse_us = pulse (do rong xung lenh setup)

// -----------------------------
// Input: direction = +1 de tang xung, -1 de giam xung.
// Output: void. Khi PWM dang bat, cap nhat do rong xung lenh.
// Operation: Add [direction * BB_JOG_STEP_US] vao pulse_us. Goi write_pulse()
//            de ap gioi han va ghi CCR1. Lenh jog chi co tac dung khi active == 1.
// Used by: command() in 'ball_beam.c' maps + and - to +1 and -1 in manual mode.
// -----------------------------
void Servo_Jog(int direction)
{
    if (active) write_pulse((long)pulse_us + direction * (long)BB_JOG_STEP_US);
}

// -----------------------------
// Input: void. Read các moc xung và góc trong 'beam_config.h'
// Output: Return 1 neu tat ca dieu kien pass, else returb 0 neu có dieu kien sai. (int).
// Operation: - Kiem tra hai moc xung nam hai phia BB_LEVEL_US va ca hai nam
//              trong gioi han jog. 
//            - Hai bien do goc phai lon hon 0. Thu tu xung theo chieu goc duong va am tuy theo cach lap servo.
// Used by: - arm() in ball_beam.c checks the result before entering P or F.
//          - Servo_CommandRad() checks it before converting an angle to a pulse.
// -----------------------------
int Servo_Calibrated(void)
{
	//pulse_+ < pulse < pulse_- || pulse_- < pulse < pulse_+
    int bracket = (BB_PULSE_POS_US < BB_LEVEL_US && BB_LEVEL_US < BB_PULSE_NEG_US) ||
                  (BB_PULSE_NEG_US < BB_LEVEL_US && BB_LEVEL_US < BB_PULSE_POS_US);
	// Ktra condition, if pass het thi 1, 1 cond fail thi return 0
    return bracket && BB_THETA_POS_DEG > 0.0f && BB_THETA_NEG_DEG > 0.0f &&
           BB_PULSE_POS_US >= BB_JOG_MIN_US && BB_PULSE_POS_US <= BB_JOG_MAX_US &&
           BB_PULSE_NEG_US >= BB_JOG_MIN_US && BB_PULSE_NEG_US <= BB_JOG_MAX_US;
}

// -----------------------------
// Input: theta la goc lenh cua tay servo so voi moc ngang (float, rad).
// Output: void. Phat xung PWM ung voi goc lenh trong gioi han.
// Operation: - Doi rad sang do. Dung dau theta de chon moc xung va bien do
//              goc tuong ung. 
//            - Tinh fraction = |degrees| / max_deg va gioi han
//              fraction o 1. 
//            - Noi suy tu BB_LEVEL_US den endpoint, lam tron ve us va gui qua write_pulse(). 
//              Neu hieu chuan chua dat hoac theta khong huu han, goi Servo_Level() de ve moc ngang.
// Used by: update() in 'ball_beam.c' truyen Theta_cmd tu BDK Fuzzy to this function when automatic mode is active.
// -----------------------------
void Servo_CommandRad(float theta)
{
			/* p_0              = BB_LEVEL_US
		   p_auto (p_nhánh) = endpoint
		   p: write_pulse = do rong xung tinh tu goc yeu cau
		   Theta_deg        = degrees
		   Theta_max        = max_deg
	   	 fraction: ty le nôi suy 
		*/
    float degrees = theta * 57.2957795f;   // rad * 180/pi
	
	// 2 cap so PULSE + THETA: pos(+): ball di chuyen ve phia sensor, neg(-): ball di chuyen xa sensor
    float endpoint = theta >= 0.0f ? (float)BB_PULSE_POS_US : (float)BB_PULSE_NEG_US;
    float max_deg = theta >= 0.0f ? BB_THETA_POS_DEG : BB_THETA_NEG_DEG;
    float fraction;
	
	// If moc A/B chua hop le or Theta == inf/NaN ==> Phat xung moc ngang (0 deg) 
    if (!Servo_Calibrated() || !isfinite(theta)) { Servo_Level(); return; }
	// fabsf() la gtri absolute cua goc_cmd
    fraction = fabsf(degrees) / max_deg;
    if (fraction > 1.0f) fraction = 1.0f;
	// Su dung function write_pulse da viet => Ghi ket qua pulse vao CCR1
		/* VD: Beam ngang (0 deg): p_0 = 1510us
		       Moc nghieng duong: Tay servo lech +4(deg) tai p_nhánh = 1470us (BB_THETA_POS_DEG == 4.0f và BB_PULSE_POS_US == 1470)
		    => muon di chuyen 2 deg => Tim p?
		Cthuc: (p - p_0)/(p_nhánh - p_0) == (abs(Theta_deg))/Theta_max
		    <=> p = p_0 + min(1, (abs(Theta_deg))/Theta_max)*(p_nhánh - p_0)
		*/       
    write_pulse((long)(BB_LEVEL_US + fraction * (endpoint - BB_LEVEL_US) + 0.5f)); // +0.5 de lam tron do rong pulse

}
