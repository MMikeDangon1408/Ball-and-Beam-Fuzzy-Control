/* Host simulation values. Use the measured header in the actual project. */
#ifndef BEAM_CONFIG_H
#define BEAM_CONFIG_H

/* Physical distance between ball-centre marks. These widths can also be recorded with A/B. */
#define BB_SPAN_MM            250U
#define BB_SAVED_A_US         342U
#define BB_SAVED_B_US         1812U

/* Bench limits for N/+/-; start narrow. Change only after mechanical checks. */
#define BB_JOG_MIN_US         1000U
#define BB_JOG_MAX_US         2000U
#define BB_JOG_STEP_US        10U
#define BB_LEVEL_US           1470U

/* Two measured horn deflections FROM LEVEL (magnitudes in degrees).
 * Positive theta makes the ball roll toward the sensor. Either pulse order is allowed.
 * Zero entries keep automatic operation disabled. */
#define BB_THETA_POS_DEG      35.0f
#define BB_THETA_NEG_DEG      35.0f
#define BB_PULSE_POS_US       1920U
#define BB_PULSE_NEG_US       1060U

/* PD units: rad/m, rad/(m/s). Physical output = horn angle relative to level. */
#define BB_KP                 5.0f
#define BB_KD                 0.4f
#define BB_VEL_FILTER_S       0.10f  /* initial design choice; reproduce in simulation */
/* Optional inter-sample test. Set from measured speed & stationary noise. */
#define BB_MAX_BALL_M_S       0.0f  /* 0 = disabled */
#define BB_NOISE_MARGIN_MM    0.0f
#ifndef BB_PING_PERIOD_MS
#define BB_PING_PERIOD_MS     70U
#endif

/* Gains applied to e [m], de/dt [m/s] BEFORE sending them to the FIS.
 * Copy the scaling used in Simulink. Zero disables fuzzy mode. */
#define BB_FIS_E_SCALE        (1.0f / 0.08f)
#define BB_FIS_DE_SCALE       (1.0f / 0.10f)
#ifndef BB_DIRECT_RAD_SCALE
#define BB_DIRECT_RAD_SCALE   (-0.1745329252f)  /* direct FIS output -> signed horn radians */
#endif
#define BB_FIS_SLEW_RAD_S    0.87f
#endif
