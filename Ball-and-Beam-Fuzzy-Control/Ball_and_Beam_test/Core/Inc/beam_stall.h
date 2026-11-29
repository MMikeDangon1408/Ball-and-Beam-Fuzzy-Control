#ifndef BEAM_STALL_H
#define BEAM_STALL_H

#if BB_HAS_FIS
/* G mode uses the measured BB_STICTION_NEG/POS_DEG from beam_config.h. */
#ifndef BB_STALL_PROGRESS_MM
#define BB_STALL_PROGRESS_MM 2.5f
#endif
#ifndef BB_STALL_WAIT_MS
#define BB_STALL_WAIT_MS 700U
#endif
#ifndef BB_STALL_MAX_BOOST_DEG
#define BB_STALL_MAX_BOOST_DEG 32.0f
#endif
#ifndef BB_STALL_ROLL_RATIO
#define BB_STALL_ROLL_RATIO 0.55f
#endif
#ifndef BB_STALL_MAX_PULSES
#define BB_STALL_MAX_PULSES 12U
#endif

typedef enum {
    STALL_TRACK = 'T',
    STALL_KICK = 'B',
    STALL_BRAKE = 'R',
    STALL_HOLD = 'H',
    STALL_STOP = 'L'
} StallPhase;

typedef struct {
    StallPhase phase;
    uint32_t stamp_ms;
    float reference_mm;
    float window_x_mm;
    float pulse_x_mm;
    float best_error_mm;
    float boost_deg;
    unsigned attempts;
    unsigned strikes;
    unsigned misses;
    int launch_pending;
    int hold_confirmed;
    int direction;
    char reason;
} StallGuard;

static const uint32_t launch_wait_ms = 350U;
static const uint32_t stall_pulse_ms = 1400U;
static const uint32_t stall_brake_ms = 210U;
static const float stall_speed_m_s = 0.012f;
static const float stall_rearm_mm = 7.0f;
static const float stall_roll_min_mm = 16.0f;
static const float stall_roll_full_mm = 42.0f;
static const unsigned stall_site_attempts = 3U;

static int stall_configured(void)
{
    return stiction_enabled() && stiction_configured() &&
           isfinite(BB_STALL_PROGRESS_MM) && BB_STALL_PROGRESS_MM > 0.0f &&
           BB_STALL_WAIT_MS >= BB_PING_PERIOD_MS &&
           isfinite(BB_STALL_MAX_BOOST_DEG) && BB_STALL_MAX_BOOST_DEG > 0.0f &&
           isfinite(BB_STALL_ROLL_RATIO) && BB_STALL_ROLL_RATIO >= 0.0f &&
           BB_STALL_ROLL_RATIO < 1.0f && BB_STALL_MAX_PULSES > 0U;
}

static void reset_stall(StallGuard *g, uint32_t stamp, float reference_mm, float x_mm)
{
    g->phase = STALL_TRACK;
    g->stamp_ms = stamp;
    g->reference_mm = reference_mm;
    g->window_x_mm = x_mm;
    g->best_error_mm = fabsf(reference_mm - x_mm);
    g->attempts = 0U;
    g->strikes = 0U;
    g->misses = 0U;
    g->launch_pending = 1;
    g->hold_confirmed = 0;
    g->reason = '-';
}

static void stop_stall(StallGuard *g, char reason)
{
    g->phase = STALL_STOP;
    g->reason = reason;
}

static void interrupt_stall(StallGuard *g, uint32_t stamp, float x_mm)
{
    if (g->phase != STALL_STOP && !(g->phase == STALL_HOLD && g->hold_confirmed)) {
        g->phase = STALL_TRACK;
        g->stamp_ms = stamp;
        g->window_x_mm = x_mm;
    }
}

static float stall_unit(float value)
{
    return fmaxf(0.0f, fminf(1.0f, value));
}

static float stall_track_angle(float fuzzy_rad, float error_mm, float velocity,
                               float raw_velocity, int direction, float *slew)
{
    float forward = fmaxf(direction * velocity, 0.7f * direction * raw_velocity);
    float speed_limit = fminf(0.095f, 0.020f + 1.6f * fmaxf(0, error_mm - 4.0f) * 0.001f);
    float distance_weight, speed_weight;
    float roll_deg = BB_STALL_ROLL_RATIO * stiction_threshold_deg(direction);

    /* Slow a rolling cart before it traverses the target band in one sample. */
    if (forward > speed_limit && BB_STALL_ROLL_RATIO > 0.0f) {
        *slew = BB_STICTION_RELEASE_RAD_S;
        return direction * fminf(6.0f * (forward - speed_limit),
                                 0.65f * stiction_threshold_deg(-direction) *
                                 stiction_rad_per_degree);
    }
    /* A moving cart can use less tilt than it needed to break away.
     * Fade the rolling assistance as the cart nears the reference or speeds up. */
    if (forward <= 0.006f || direction * fuzzy_rad >= 0.0f) return fuzzy_rad;
    distance_weight = stall_unit((error_mm - stall_roll_min_mm) /
                                (stall_roll_full_mm - stall_roll_min_mm));
    speed_weight = stall_unit((speed_limit - forward) / 0.040f);
    return fuzzy_rad - direction * stiction_rad_per_degree * roll_deg *
                       distance_weight * speed_weight;
}

static float stall_angle(StallGuard *g, uint32_t stamp, float reference_mm,
                         float x_mm, float velocity, float raw_velocity,
                         float fuzzy_rad, float *slew)
{
    float error = reference_mm - x_mm;
    float distance = fabsf(error);
    float displacement, progress, threshold, cap, forward;
    int direction = error >= 0.0f ? 1 : -1;
    int quiet = fabsf(velocity) <= stall_speed_m_s && fabsf(raw_velocity) <= 0.025f;
    int moved;

    if (reference_mm != g->reference_mm) {
        if (g->phase == STALL_KICK || g->phase == STALL_BRAKE)
            *slew = BB_STICTION_RELEASE_RAD_S;
        reset_stall(g, stamp, reference_mm, x_mm);
    }

    if (g->phase != STALL_STOP &&
        (!stiction_away_from_edge(reference_mm) ||
         (x_mm < stiction_edge_mm && (direction < 0 || velocity < -0.020f)) ||
         (x_mm > BB_SPAN_MM - stiction_edge_mm && (direction > 0 || velocity > 0.020f))))
        stop_stall(g, 'E');

    /* Unlock the allowance at this spot only after useful net progress.
     * Keep a separate finite budget for the whole move. */
    if (distance <= g->best_error_mm - stall_rearm_mm &&
        g->phase == STALL_TRACK) {
        g->best_error_mm = distance;
        g->strikes = 0U;
        g->misses = 0U;
    }

    if (g->phase == STALL_HOLD) {
        if (distance > BB_STICTION_OUT_MM) {
            if (g->hold_confirmed) {
                reset_stall(g, stamp, reference_mm, x_mm);
                g->launch_pending = 0;
            } else {
                interrupt_stall(g, stamp, x_mm);
            }
        } else if (!g->hold_confirmed) {
            if (distance > BB_STICTION_IN_MM || !quiet) g->stamp_ms = stamp;
            else if (stamp - g->stamp_ms >= hold_confirm_ms) g->hold_confirmed = 1;
        }
    }

    if (g->phase == STALL_KICK) {
        displacement = (x_mm - g->pulse_x_mm) * g->direction;
        moved = (displacement >= 1.2f && (g->direction * velocity >= 0.009f ||
                                          g->direction * raw_velocity >= 0.018f)) ||
                fabsf(displacement) >= 3.0f;
        if (moved || distance <= BB_STICTION_IN_MM || direction != g->direction) {
            g->misses = 0U;
            g->phase = STALL_BRAKE;
            g->stamp_ms = stamp;
        } else if (stamp - g->stamp_ms >= stall_pulse_ms) {
            ++g->misses;
            if (g->strikes >= stall_site_attempts || g->attempts >= BB_STALL_MAX_PULSES) {
                stop_stall(g, 'J');
            } else {
                g->phase = STALL_BRAKE;
                g->stamp_ms = stamp;
            }
        } else {
            return -g->direction * g->boost_deg * stiction_rad_per_degree;
        }
    }

    if (g->phase == STALL_BRAKE) {
        *slew = BB_STICTION_RELEASE_RAD_S;
        forward = fmaxf(g->direction * velocity, 0.8f * g->direction * raw_velocity);
        /* Far from goal, let the ordinary controller take over once it rolls. */
        if (direction == g->direction && distance > 25.0f && forward > 0.022f) {
            interrupt_stall(g, stamp, x_mm);
        } else if (stamp - g->stamp_ms >= stall_brake_ms && quiet) {
            interrupt_stall(g, stamp, x_mm);
        } else {
            return g->direction *
                   fminf(5.0f * fmaxf(forward, 0.0f),
                         0.65f * stiction_threshold_deg(-g->direction) *
                         stiction_rad_per_degree);
        }
    }

    if (g->phase == STALL_TRACK) {
        if (distance <= BB_STICTION_IN_MM && quiet) {
            g->phase = STALL_HOLD;
            g->stamp_ms = stamp;
            g->hold_confirmed = 0;
        } else {
            progress = direction * (x_mm - g->window_x_mm);
            if (progress >= BB_STALL_PROGRESS_MM || !quiet) {
                if (progress >= BB_STALL_PROGRESS_MM) g->launch_pending = 0;
                g->stamp_ms = stamp;
                g->window_x_mm = x_mm;
            }
            threshold = stiction_threshold_deg(direction);
            if (threshold > 0.0f && distance > BB_STICTION_IN_MM && quiet &&
                stamp - g->stamp_ms >= (g->launch_pending ? launch_wait_ms : BB_STALL_WAIT_MS)) {
                cap = fminf(BB_STALL_MAX_BOOST_DEG,
                            direction > 0 ? BB_THETA_NEG_DEG : BB_THETA_POS_DEG);
                if (threshold >= cap) {
                    stop_stall(g, 'A');
                } else if (g->strikes >= stall_site_attempts || g->attempts >= BB_STALL_MAX_PULSES) {
                    stop_stall(g, 'J');
                } else {
                    g->phase = STALL_KICK;
                    g->stamp_ms = stamp;
                    g->pulse_x_mm = x_mm;
                    g->direction = direction;
                    threshold = fminf(cap, threshold + BB_STICTION_MARGIN_DEG);
                    g->boost_deg = threshold + (cap - threshold) *
                                   stall_unit((float)g->misses / (stall_site_attempts - 1U));
                    g->launch_pending = 0;
                    ++g->strikes;
                    ++g->attempts;
                    return -direction * g->boost_deg * stiction_rad_per_degree;
                }
            }
        }
    }

    if (g->phase == STALL_HOLD || g->phase == STALL_STOP) {
        *slew = BB_STICTION_RELEASE_RAD_S;
        return 0.0f;
    }
    return stall_track_angle(fuzzy_rad, distance, velocity, raw_velocity, direction, slew);
}
#endif
#endif
