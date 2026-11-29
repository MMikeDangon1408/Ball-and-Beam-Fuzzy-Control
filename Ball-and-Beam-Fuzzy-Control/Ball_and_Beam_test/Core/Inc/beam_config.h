#ifndef BEAM_CONFIG_H
#define BEAM_CONFIG_H

/* Physical distance between ballcentre marks. These widths can also be recorded with A/B. */
#define BB_SPAN_MM            250U
#define BB_SAVED_A_US         360U
#define BB_SAVED_B_US         1783U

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
#define BB_THETA_POS_DEG      35.0f
#define BB_THETA_NEG_DEG      35.0f
#define BB_PULSE_POS_US       1920U
#define BB_PULSE_NEG_US       1030U

/* PD units: rad/m, rad/(m/s). Physical output = horn angle relative to level. */
#define BB_KP                 5.8f
#define BB_KD                 1.8f
#define BB_VEL_FILTER_S       0.10f  /* initial design choice; reproduce in simulation */
/* Optional inter-sample test. Set from measured speed & stationary noise. */
#define BB_MAX_BALL_M_S       0.0f  /* 0 = disabled */
#define BB_NOISE_MARGIN_MM    0.0f
#define BB_PING_PERIOD_MS     70U

/* Gains applied to e [m], de/dt [m/s] BEFORE sending them to the FIS.
 * Copy the scaling used in Simulink. Zero disables fuzzy mode. */
#define BB_FIS_E_SCALE         (1.0f / 0.08f)
#define BB_FIS_DE_SCALE        (1.0f / 0.10f)
#define BB_DIRECT_RAD_SCALE    (-0.6981317f)  /* -2*pi/9 rad */
#define BB_FIS_SLEW_RAD_S      0.99f
#endif

#define BB_STICTION_NEG_DEG     27.17f  /* x tang, xe ve B */
#define BB_STICTION_POS_DEG     26.4f  /* x gi?m, xe ve A */
#define BB_STALL_MAX_BOOST_DEG  29.0f  /* tran nhip bù, theo biên dã kiem tra */
#define BB_STALL_WAIT_MS        700U
#define BB_STALL_PROGRESS_MM     2.5f
