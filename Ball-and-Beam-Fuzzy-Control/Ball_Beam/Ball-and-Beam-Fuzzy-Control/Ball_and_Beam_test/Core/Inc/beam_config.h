#ifndef BEAM_CONFIG_H
#define BEAM_CONFIG_H

/* Physical distance between ballcentre marks. These widths can also be recorded with A/B. */
#define BB_SPAN_MM            250U
#define BB_SAVED_A_US         360U
#define BB_SAVED_B_US         1752U

/* Bench limits for N/+/-; start narrow. Change only after mechanical checks. */
// Chon 1400->1600us do quanh moc 0: 1500us
#define BB_JOG_MIN_US         1000U  
#define BB_JOG_MAX_US         2000U
#define BB_JOG_STEP_US        10U
#define BB_LEVEL_US           1470U

/* Two measured horn deflections FROM LEVEL (magnitudes in degrees).
 * Positive theta makes the ball roll toward the sensor. Either pulse order is allowed.
 * Zero entries keep automatic operation disabled. */
 /* Used by: Servo_CommandRad() 2 cap góc tay servo
  => Do rong xung de noi suy va gioi han cmd. Mode M dung N/+/- de tim 2 cap nay
	1. Do pwm_us tren Hercules quan sat goc 0
	2. Quan sat goc nghieng min: Ball bat dau chuyen dong ==> Choose lam ket qua cho phep BDK su dung
	*/
#define BB_THETA_POS_DEG      43.5f//35.0f
#define BB_THETA_NEG_DEG      42.0f//35.0f
#define BB_PULSE_POS_US       2000U//1920U
#define BB_PULSE_NEG_US       1010U//1030U

/* PD units: rad/m, rad/(m/s). Physical output = horn angle relative to level. */
#define BB_KP                 3.8f
#define BB_KD                 1.8f
#define BB_VEL_FILTER_S       0.10f  /* initial design choice; reproduce in simulation */
/* Optional inter-sample test. Set from measured speed & stationary noise. */
#define BB_MAX_BALL_M_S       0.0f  /* 0 = disabled */
#define BB_NOISE_MARGIN_MM    0.0f
#define BB_PING_PERIOD_MS     70U

/* Gains applied to e [m], de/dt [m/s] BEFORE sending them to the FIS.
 * Copy the scaling used in Simulink. Zero disables fuzzy mode. */
#define BB_FIS_E_SCALE         (1.0f / 0.048f)
#define BB_FIS_DE_SCALE        (1.0f / 0.109f)
#define BB_DIRECT_RAD_SCALE    (-0.4363323f)  /* -pi/9 rad */
#define BB_FIS_SLEW_RAD_S      1.5f

/* [BU KET] Bu ma sat nghi cua banh xe - chi chay o mode F.
 * Van de: gan dich (|e| ~ 1-2 cm) bo mo chi cho goc nho (~1-2.5 do), khong thang duoc
 *         ma sat nghi -> xe dung yen, de = 0, goc giu nguyen, sai so ton tai mai.
 * Cach bu: goc servo = goc bo mo + goc bu (stuck), trong do goc bu:
 *   1. Xe coi la KET khi |e| > BB_STUCK_DEADBAND_MM, servo da quay toi goc yeu cau
 *      (bo gioi han toc do khong con cat lenh) ma vi tri da loc dich chua qua
 *      BB_STUCK_MOVE_MM trong BB_STUCK_SAMPLES mau lien tiep.
 *   2. Dang ket: goc bu tang dan BB_STUCK_RAMP_DEG_S theo chieu dua xe ve dich,
 *      toi da BB_STUCK_MAX_DEG -> tu tim duoc goc vua du de xe nhuc nhich.
 *   3. Xe bat dau chay: ngung tang, giu lai BB_STUCK_KEEP phan goc bu (ma sat lan
 *      nho hon ma sat nghi nhung van can mot phan goc de xe chay tiep ve dich).
 *   4. Xoa goc bu ve 0 khi |e| <= BB_STUCK_DEADBAND_MM (toi dich), e doi dau (vuot dich),
 *      doi setpoint, vao lai mode F, hoac FAULT.
 * Phim K tren Hercules: bat/tat bu ket luc dang chay de so sanh. BB_STUCK_MAX_DEG = 0: tat han.
 * Log mode F co them stuck_mdeg = goc bu hien tai (mili-do goc tay servo). */
#define BB_STUCK_DEADBAND_MM   4.0f   /* vung dich: ~2 lan bien do nhieu HC-SR04 khi xe dung yen */ // CÁCH XA ÐÍCH BAO NHIÊU?
#define BB_STUCK_MOVE_MM       4.0f   /* vi tri da loc dich hon 4 mm = xe da chay */                // ÐÃ DICH BAO XA TU MÔC STUCK
#define BB_STUCK_SAMPLES       3U     /* 3 mau x BB_PING_PERIOD_MS 70 ms = 0.21 s dung yen moi la ket */
#define BB_STUCK_RAMP_DEG_S    6.0f  /* toc do tang goc bu khi ket: 0.7 do moi mau 70 ms */
#define BB_STUCK_MAX_DEG       16.0f   /* goc bu toi da (do, goc tay servo). 0 = tat bu ket */
#define BB_STUCK_KEEP          0.5f   /* xe vua chay: giu 80% goc bu (0..1) */
#define BB_STUCK_POS_FILTER_S  0.10f  /* hang so thoi gian loc vi tri cho bo nhan biet dung yen */
#define BB_STUCK_KICK_DEG       6.0f   /* cu nhich dau tien (do). 0 = tat nhich */
#define BB_STUCK_KICK_STEP_DEG  2.0f   /* moi lan van ket thi manh them */
#define BB_STUCK_KICK_MAX_DEG   12.0f  /* toi da */
#define BB_STUCK_KICK_SAMPLES   2U     /* do dai: 2 x 70 ms */
#define BB_STUCK_KICK_WAIT      5U     /* cho 5 mau giua cac cu nhich */
#define BB_ROUGH_X_MIN_MM      80.0f   /* mep gan cam bien cua go - 10 mm */
#define BB_ROUGH_X_MAX_MM      120.0f  /* mep xa cua go + 10 mm */
#endif
