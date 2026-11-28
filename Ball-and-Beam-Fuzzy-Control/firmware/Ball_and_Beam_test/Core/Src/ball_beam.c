/*
 * Dieu phoi chuong trinh Ball & Beam.
 * main.c goi Beam_Init() mot lan, sau do goi Beam_Task() trong while (1).
 * hcsr04.c do ECHO va doi vi tri. mg995.c doi goc lenh thanh PWM.
 */
#include "beam.h"
#include "beam_config.h"    // Lay các const configuation da nhap o header lúc build: BB_SPAN_MM, BB_KP, BB_PING_PERIOD_MS, ...
#include "beam_fis_table.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define MANUAL_LOG_PERIOD_MS 500U  // 

// * width dung trong collect() và update(stamp) duoc su dung khac nhau:

static UART_HandleTypeDef *port;
static uint32_t a_us, b_us, width, last_ping, last_valid;  // a_us và b_us giu ECHO tai hai moc. 
                                                           // width là ECHO lan do gan nhat. 
																													 // last_ping là level kích do và last_valid là moc mau tot gan nhat 
static uint32_t last_log_ms;  //last_log_ms dánh dau lúc in status thu?ng gan nhat 
                              // => Giúp giam log khi xem Hercules, nhung van cho firmware lay mãu moi 70ms
static float x_mm, ref_mm, vel_m_s;
static int have_sample, last_position_ok;
static unsigned missed;       // missed count so mau loi liên tiep trong mode Auto.
static char mode = 'I';  /* I = PWM off, M = manual/level, P = PD, F = fuzzy  (Do after RESET, mode bat dau là I) */
static char batch;  // batch luu phím A/B/V dang chay. If batch == 0: luot thu mau ranh --> Ghi mau.
static uint32_t samples[21];  // Array de chua gia tri ECHO phu hop.
static unsigned attempts, good; // attempts count moi lan do trong luot. good count so lan có ECHO hop le.

// -----------------------------
// Input: s la chuoi C can gui. port la handle UART do Beam_Init() luu.
// Output: void. Gui cac ky tu trong s len UART.
// Operation: Lay do dai bang strlen() va goi HAL_UART_Transmit() voi
//            timeout 30 ms.
// Used by: Beam_Init(), command(), start_batch(), collect(), arm(), update(),
//          and log_sample() send messages or telemetry to Hercules.
// -----------------------------
static void say(const char *s)
{
    HAL_UART_Transmit(port, (uint8_t *)s, (uint16_t)strlen(s), 30U);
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
// Ham arm() gan mode = 'P'/'F' (trong command(): case 'P' : case 'F': arm(key); break; )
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
    mode = 'M';   // Chuyen mode Manual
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
	//Khi dang o P or F (Mode Auto), start_batch() de yeu cau Use S before calibration.
    if (automatic()) { say("Use S before calibration.\r\n"); return; }  
    batch = key;
    attempts = good = 0U;
    if (key == 'A') a_us = 0U;
    if (key == 'B') b_us = 0U;
    have_sample = last_position_ok = 0;
    say("Capturing 21 samples. Hold the ball still.\r\n");
}

// -----------------------------
// Input: width (do rong xung ECHO) cua lan thu hien tai + batch la A, B hoac V.
// Output: void. Ket thuc luot bang log thong ke va cap nhat a_us hoac b_us
//               neu dang lay moc A hoac B va du mau hop le.
// Operation: Chen width khac 0 vao mang mau theo thu tu tang dan. Sau 21
//            lan thu, lay trung vi neu good >= 17. In ready theo ket qua
//            Sonar_PairOK(). In batch_x_mm neu du mau va cap moc hop le,
//            sau do dat batch = 0 de tro ve luong do binh thuong.
// Used by: Beam_Task() passes one ECHO measurement per capture attempt.
// -----------------------------
static void collect(void)
{
    char line[150]; //khai bao dung luong bo dem => Lice co 149 ky tu
    unsigned j;
    uint32_t median = 0U;
	//width Beam_Task() nhan tu Sonar_ReadUS() --> BeamTask 
	/*
	Operation: j = so mau hop le
	           Cac mau hop le da thu nam trong array tu samples[0] den samples[good-1U]
	           Gia su thu duoc 3 mau hop le [400, 440, 500], this turn width = 420us => good = 3 va j = bat dau o 3, trc vao while
	           While sap xep cac mau theo thu tu TANG DAN
	*/
    if (width) {
        j = good;
        while (j > 0U && samples[j-1U] > width) {
            samples[j] = samples[j-1U];
            --j;
        }
        samples[j] = width;    // Sau code nay la có array sample sap xep theo thu tu TANG DAN
        ++good; // Tang good len
    }
    if (++attempts < 21U) return; // Neu chua du 21 lan thi return lai Beam_Task() --> Beam_Task() return ra while trong main.c 
    if (good >= 17U) {
			
			/* De tinh meadian: 
			B1: sap xep day theo thu tu TANG DAN (or GIAM DAN)
			B2: neu n la odd => Median la so o vi tri (n+1)/2
			    neu n la even => Median trung binh 2 so o giua: ((n/2)+((n+1)/2))/2
			VD: 17 mau hop le => Lay samples[9], 18 mau hop le => Lay samples[9] + samples[10]
			*/
        median = (samples[(good-1U)/2U] + samples[good/2U]) / 2U;
        if (batch == 'A') a_us = median;
        if (batch == 'B') b_us = median;
    }
		
		// snprintf() tao dòng chu, say() gui sang Hercules
    snprintf(line, sizeof(line),
			// VD: Gui V, hai moc cach nhau 300mm, a_us=600, b_us=2340 va median=1470. Ham Sonar_PositionMm() return 150mm 
		  //                                                  (Hàm Sonar_PairOK de ktra 2 moc A/B hop ly)
		  // Dau samples[0] la min_us, samples[good-1] la max_us (Do array duoc xep theo thu tu TANG DAN)
             "%c good=%u/21 median_us=%lu min_us=%lu max_us=%lu a_us=%lu b_us=%lu ready=%d\r\n",
             batch, good, (unsigned long)median, (unsigned long)(good ? samples[0] : 0),
             (unsigned long)(good ? samples[good-1U] : 0), (unsigned long)a_us,
             (unsigned long)b_us, Sonar_PairOK(a_us,b_us));
    say(line);  // Func say() duoc khai bao trong 'ball_beam.c'
						 
		// Neu so mau hop le >= 17 mau
     if (good >= 17U && Sonar_PairOK(a_us,b_us)) {
        snprintf(line,sizeof(line),"batch_x_mm=%ld\r\n",
                 rounded(Sonar_PositionMm(median,a_us,b_us)));
        say(line);
    }
		// => Sau 2 say(line): V good=19/21 median_us=1470 min_us=1445 max_us=1490 a_us=600 b_us=2340 ready=1
    //                     batch_x_mm=150
    batch = 0;
}
#if BB_HAS_FIS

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
// Input: table la bang cua mot ngo ra FIS. e tinh bang m, de tinh bang m/s.
// Output: Gia tri float noi suy cua ngo ra FIS do.
// Operation: Nhan hai he so BB_FIS_E_SCALE va BB_FIS_DE_SCALE, tim o luoi,
//            roi noi suy theo DE tren hai hang E va noi suy tiep theo E.
// Used by: control_rad() reads the FIS output table or tables in mode F.
// -----------------------------
static float lookup(const float table[][BB_GRID_N], float e, float de)
{
    float u,v,lo,hi;
    unsigned i = grid_index(e*BB_FIS_E_SCALE,BB_E_LOW,BB_E_HIGH,&u);
    unsigned j = grid_index(de*BB_FIS_DE_SCALE,BB_DE_LOW,BB_DE_HIGH,&v);
    lo = table[i][j]*(1.0f-v) + table[i][j+1U]*v;
    hi = table[i+1U][j]*(1.0f-v) + table[i+1U][j+1U]*v;
    return lo*(1.0f-u) + hi*u;
}
#endif

// -----------------------------
// Input: e = r - x (m), de = -vel_m_s (m/s). Dung mode, gain va bang FIS.
// Output: Goc lenh tay servo tinh tu moc mang ngang (float, rad).
// Operation: P dung wp = wd = 1. F hai ngo ra tra bang wp, wd va nhan vao
//            gain trong cong thuc -(Kp*wp*e + Kd*wd*de). F mot ngo ra
//            tra goc lenh truc tiep sau khi nhan BB_DIRECT_RAD_SCALE.
// Used by: update() sends the computed angle to Servo_CommandRad().
// -----------------------------
static float control_rad(float e, float de)
{
    float wp = 1.0f, wd = 1.0f;
#if BB_HAS_FIS
    if (mode == 'F') {
#if BB_FIS_OUTPUTS == 1
        return BB_DIRECT_RAD_SCALE * lookup(bb_table_1,e,de);
#else
        wp = lookup(bb_table_1,e,de);
        wd = lookup(bb_table_2,e,de);
#endif
    }
#endif
    return -(BB_KP*wp*e + BB_KD*wd*de);
}

// -----------------------------
// Input: key la P hoac F. Doc hieu chuan cam bien, servo va mau vi tri.
// Output: void. Vao che do yeu cau neu du dieu kien, hoac bao loi qua UART.
// Operation: Kiem tra cap A/B va b_us > a_us, Servo_Calibrated(), bang FIS
//            va he so dau vao cho F. P va F hai trong so can gain PD.
//            Yeu cau mau vi tri hop le, khong cu qua hai chu ky do. Khi
//            dat, phat xung ngang, dat mode va khoi tao lai van toc.
// Used by: command() calls this when Hercules sends P or F.
// -----------------------------
static void arm(char key)
{
    int needs_pd = key == 'P';
    if (!Sonar_PairOK(a_us,b_us) || b_us <= a_us) {
        say("Need valid A near and B far.\r\n"); return;
    }
    if (!Servo_Calibrated()) { say("Enter servo calibration in beam_config.h.\r\n"); return; }
    if (key == 'F') {
#if BB_HAS_FIS
        if (BB_FIS_E_SCALE == 0 || BB_FIS_DE_SCALE == 0) {
            say("Enter the two FIS input scales.\r\n"); return;
        }
#if BB_FIS_OUTPUTS == 2
        needs_pd = 1;
#else
        if (BB_DIRECT_RAD_SCALE == 0) { say("Enter direct output scale.\r\n"); return; }
#endif
#else
        say("Export your FIS table first.\r\n"); return;
#endif
    }
    if (needs_pd && !(BB_KP > 0 && BB_KD >= 0)) {
        say("Enter PD gains in SI units.\r\n"); return;
    }
    if (!have_sample || !last_position_ok || HAL_GetTick()-last_valid > 2U*BB_PING_PERIOD_MS) {
        say("Need fresh in-range position.\r\n"); return;
    }
    level(); mode = key;
    have_sample = 0; vel_m_s = 0;
    say(key == 'P' ? "RUN PD\r\n" : "RUN FUZZY\r\n");
}

// -----------------------------
// Input: k la mot byte lenh ASCII nhan qua UART.
// Output: void. Dieu phoi che do, servo, diem dat, luot do va thong bao.
// Operation: Doi chu thuong sang chu hoa. 
//            Xu ly X (tat PWM) va S (ve ngang) truoc khi kiem tra batch de co the huy luot do. 
//            Ngoai luot thu, 
//                + A/B/V mo luot do, 
//                + N va +/- chinh tay, 
//                + 1/2/3 doi diem dat, 
//                + P/F xin vao tu dong, 
//                + ? in danh sach lenh.
// Used by: Beam_Task() dispatches each byte received on UART.
// -----------------------------
static void command(uint8_t k)
{
    char key = (char)k;
    if (key >= 'a' && key <= 'z') key = (char)(key-'a'+'A');  // convert chu thuong -> CHU HOA 
    if (key == 'X') {
        Servo_Off(); mode = 'I'; batch = 0;
        say("STOP PWM OFF\r\n"); return;
    }
    if (key == 'S')  { 
			level();  // Goi Servo_Level() de phát xung moc BB_LEVEL_US
			batch = 0; say("STOP LEVEL\r\n"); 
      return; 
		}
		// batch luu A/B/V => Neu dang co 1 lenh => Bo qua cac lenh phia duoi khi dang thu mau
		// VD: dang thu A, ma user send B => if(batch) thoat truoc khi den switch key
		//* TUY NHIEN, neu dang thu A/B/V ma nhan S => Huy luot thu A/B/V roi xu ly X/S truoc
    if (batch) return;  
		
    switch (key) {
    case 'A': case 'B': case 'V': start_batch(key); break;
    case 'N': level(); say("MANUAL LEVEL\r\n"); break;
    case '+': case '-':
        if (mode != 'M') { say("Use N for manual.\r\n"); break; }
        Servo_Jog(key == '+' ? 1 : -1);
        break;
    case 'P': case 'F': arm(key); break;
    case '1': ref_mm = BB_SPAN_MM/3.0f; break;
    case '2': ref_mm = BB_SPAN_MM/2.0f; break;
    case '3': ref_mm = 2.0f*BB_SPAN_MM/3.0f; break;
    case '?': say("A/B/V capture; N level, +/- jog, P/F run, S level stop, X off, 1/2/3 ref\r\n"); break;
    default: break;
    }
}

// -----------------------------
// Input: stamp la moc bat dau lan do (ms). Dung width (us), a_us, b_us,
//        ref_mm va trang thai tu mau truoc.
//        Call tu Beam_Task() -> update(stamp)
// Output: void. Cap nhat x_mm, vel_m_s, co mau hop le va goc lenh neu o P/F.
// Operation: Doi ECHO sang mm, kiem tra mien va tuy chon loai buoc nhay.
//            Mot mau loi o P/F phat xung ngang. Hai mau loi lien tiep,
//            hoac gian doan mau qua hai chu ky khi co mau truoc, ve M.
//            Uoc luong van toc tu hai mau hop le va loc thong thap.
//            Trong P/F, doi sai so mm sang m va dung de = -vel_m_s.
// Used by: Beam_Task() updates feedback outside a capture batch.
// **Sau khi Beam_Task() do dc do rong xung ECHO width, update() doi nó thành position bóng, ktra mau, 
//   uoc luong van toc và, neu dang o P hoac F, tính lenh moi cho servo.
// -----------------------------
static void update(uint32_t stamp)
{
    float previous = x_mm, dt;                // Giu lai x_mm trc khi ghi vi trí moi, de lát nua tính do dich chuyen.
    uint32_t elapsed = stamp-last_valid;      // Khi vua RESET, last_valid default = 0 do la bien static. 
	                                            // Cuoi func update() se cap nhat bien last_valid neu mau hop le 
    int calibrated = Sonar_PairOK(a_us,b_us);
    last_position_ok = 0;
    if (width && calibrated) {
        x_mm = Sonar_PositionMm(width,a_us,b_us);   // Tinh x_mm tu ham Sonar_PositionMm()
        last_position_ok = (x_mm >= 0.0f) && (x_mm <= BB_SPAN_MM);
        if (BB_MAX_BALL_M_S > 0.0f && have_sample &&
            fabsf(x_mm-previous) > BB_MAX_BALL_M_S*elapsed + BB_NOISE_MARGIN_MM)
            last_position_ok = 0;
    }
    if (!last_position_ok) {
        have_sample = 0;
        vel_m_s = 0;
        if (automatic()) {
            Servo_Level();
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
        vel_m_s += dt/(BB_VEL_FILTER_S+dt) * ((x_mm-previous)*0.001f/dt - vel_m_s);
    }
		
    have_sample = 1; 
		missed = 0; 
		last_valid = stamp;
		
    if (automatic()) Servo_CommandRad(control_rad((ref_mm-x_mm)*0.001f,-vel_m_s));
}

// -----------------------------
// Input: stamp tinh bang ms va trang thai mau, diem dat, servo hien tai.
// Output: void. Gui mot dong du lieu len Hercules.
// Operation: Co ECHO va cap moc dat thi in r_mm, x_mm, v_mm_s, ok, pwm_us.
//            Nhanh con lai in echo_us, raw_mm va trang thai loi/calib.
//            ok cho biet mau vi tri dat kiem tra. pwm_us la xung lenh servo.
// Used by: Beam_Task() logs each period in auto mode and less often in I/M.
// -----------------------------
static void log_sample(uint32_t stamp)
{
    char line[145];
	// Cong thuc tinh raw position
	//2*d = c*t_ECHO => d = (c*t_ECHO)/2 (cm) ==> Doi sang mm thi *10  ==> width* 10/58
    long raw = width ? rounded(width*10.0f/58.0f) : -1L;
	// Xuat log neu position, môc A,B pass!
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
}

// Khoi tao Beam
// -----------------------------
// Input: echo_timer = TIM2, pwm_timer = TIM1, uart = handle USART2.
// Output: void. Khoi tao hai module, luu handle UART va nap moc A/B.
// Operation: - Luu port, goi Sonar_Init() va Servo_Init(), 
//            - Doc BB_SAVED_A_US va BB_SAVED_B_US, dat ref_mm o giua AB va khoi tao moc thoi gian do/log. 
//              *Khi khoi dong, mode I va PWM tat.
// Used by: main.c calls this once after initializing the peripherals.
// -----------------------------
void Beam_Init(TIM_HandleTypeDef *echo_timer, TIM_HandleTypeDef *pwm_timer, UART_HandleTypeDef *uart)
	// truyen du lieu tu main.c: &htim2, &htim1, &huart2
{
    port = uart;
    Sonar_Init(echo_timer);
    Servo_Init(pwm_timer);
    a_us = BB_SAVED_A_US; b_us = BB_SAVED_B_US;  // hai moc A/B
    ref_mm = BB_SPAN_MM/2.0f;  // 15cm	
    last_ping = HAL_GetTick(); 
	// HAL_GetTick(): ham dung de lay thgian he thong da troi qua (ms) tu luc STM32 RESET
	//                => lay thoi diem hien tai theo ms và luu vào last_ping
	//                => Dung last_ping de biet da den lan do HC-SR04 lan tiep theo chua
    last_log_ms = last_ping;
    say("Ball and Beam. I=PWM off. Send ? for commands.\r\n");
}

// -----------------------------
// Input: Khong co tham so. Dung UART, HAL_GetTick() va trang thai he.
// Output: void. Xu ly lenh va cap nhat mot lan do khi den ky.
// Operation: Kiem tra mot byte UART truoc. Den ky thi do width. Neu dang
//            thu A/B/V, goi collect() roi tra ve. O luong do binh thuong,
//            goi update() va gui log theo nhip cua mode.
// Used by: main.c calls this continuously inside while (1).
// -----------------------------
void Beam_Task(void)
{
	//  VD: Beam_Init() run: HAL_GetTick() tra 1000 --> Luu vao last_ping --> stamp: Thoi diem hien tai (VD: 1040)
	//      last_ping == 1000, stamp == 1040 --> Chg trinh return cho vong tiep. Neu == 70 --> Luu vao last_ping --> Ðo
    uint8_t k;
    uint32_t stamp;
	// Nhan 1 byte voi cau hinh 8 bit UART (1U), ktra ngay (0U) (* U: Usigned Int)
    if (HAL_UART_Receive(port,&k,1U,0U) == HAL_OK) command(k);  // &k de truyen N/A/B/+/-... 
	
	// xóa flag loi tràn nhan ORE cua USART2 neu co còn bat sau khi Beam_Task() thu doc lenh tu Hercules.
	// *xóa ORE chi xu lý trang thái báo loi. Muon STM32 nhan lai ký tu dã mat thì Hercules phai send lai ký tu dó.
    if (__HAL_UART_GET_FLAG(port,UART_FLAG_ORE)) __HAL_UART_CLEAR_OREFLAG(port);
	
	// stamp thoi diem hien tai => So sanh voi last_ping
    stamp = HAL_GetTick();
    if (stamp-last_ping < BB_PING_PERIOD_MS) return;  //BB_PING_PERIOD_MS = 70ms (t giua 2 lan log)
    last_ping = stamp;
	
// Sonar_ReadUs () thuc hien 1 lan do va tra ket qua ==> Gan so nhan dc vao bien 'width'
    width = Sonar_ReadUs();
    if (batch) { collect(); return; } // If batch != 0 (Tuc dang co lenh A/B/V thi thu mau --> collect() )
    update(stamp);
    /* Keep the full sample log in automatic mode for controller tests. */
		// MANUAL_LOG_PERIOD_MS = 500ms tranh bi do ko send duoc tren Hercules
    if (automatic() || stamp - last_log_ms >= MANUAL_LOG_PERIOD_MS) {  
        last_log_ms = stamp;
        log_sample(stamp);
    }
}
