#ifndef BEAM_STICTION_H
#define BEAM_STICTION_H

/* Set the two positive horn-angle magnitudes in beam_config.h after
 * measuring breakaway in both directions. A zero disables that direction. */
#ifndef BB_STICTION_POS_DEG
#define BB_STICTION_POS_DEG 0.0f
#endif
#ifndef BB_STICTION_NEG_DEG
#define BB_STICTION_NEG_DEG 0.0f
#endif
#ifndef BB_STICTION_MARGIN_DEG
#define BB_STICTION_MARGIN_DEG 1.2f
#endif
#ifndef BB_STICTION_IN_MM
#define BB_STICTION_IN_MM 4.0f
#endif
#ifndef BB_STICTION_OUT_MM
#define BB_STICTION_OUT_MM 7.0f
#endif
#ifndef BB_STICTION_WINDOW_MM
#define BB_STICTION_WINDOW_MM 45.0f
#endif
#ifndef BB_STICTION_RELEASE_RAD_S
#define BB_STICTION_RELEASE_RAD_S 7.5f
#endif

#if BB_HAS_FIS
#include <math.h>
#include <stdint.h>

typedef enum {
    STICTION_TRACK = 'T',
    STICTION_WAIT = 'W',
    STICTION_BOOST = 'B',
    STICTION_BRAKE = 'R',
    STICTION_HOLD = 'H',
    STICTION_LOCK = 'L'
} StictionMode;

typedef struct {
    StictionMode phase;
    uint32_t since_ms;
    float reference_mm;
    float anchor_mm;
    float boost_deg;
    float extra_deg;
    unsigned attempts;
    int direction; /* +1 when x must increase; horn angle has the opposite sign. */
} StictionState;

static const float stiction_rad_per_degree = 0.01745329252f;
static const float stiction_edge_mm = 20.0f;
static const float stiction_quiet_m_s = 0.012f;
static const float stiction_motion_mm = 1.6f;
static const float stiction_brake_gain = 5.0f;  /* horn radians per (m/s) */
static const float stiction_retry_step_deg = 1.5f;
static const float stiction_retry_limit_deg = 3.0f;
static const uint32_t stiction_wait_ms = 350U;
static const uint32_t stiction_brake_ms = 280U;
static const uint32_t stiction_timeout_ms = 1400U;
static const unsigned stiction_max_boosts = 4U;

static int stiction_enabled(void)
{
    return BB_STICTION_POS_DEG > 0.0f || BB_STICTION_NEG_DEG > 0.0f;
}

static int stiction_configured(void)
{
    if (!isfinite(BB_STICTION_POS_DEG) || !isfinite(BB_STICTION_NEG_DEG) ||
        BB_STICTION_POS_DEG < 0.0f || BB_STICTION_NEG_DEG < 0.0f) return 0;
    if (!stiction_enabled()) return 1;
    return isfinite(BB_STICTION_MARGIN_DEG) && BB_STICTION_MARGIN_DEG > 0.0f &&
           isfinite(BB_STICTION_IN_MM) && isfinite(BB_STICTION_OUT_MM) &&
           isfinite(BB_STICTION_WINDOW_MM) && BB_STICTION_IN_MM > 0.0f &&
           BB_STICTION_OUT_MM > BB_STICTION_IN_MM &&
           BB_STICTION_WINDOW_MM > BB_STICTION_OUT_MM &&
           isfinite(BB_STICTION_RELEASE_RAD_S) && BB_STICTION_RELEASE_RAD_S > 0.0f;
}

static void reset_stiction(StictionState *state, float reference_mm)
{
    state->phase = STICTION_TRACK;
    state->reference_mm = reference_mm;
    state->attempts = 0U;
    state->extra_deg = 0.0f;
    state->direction = 0;
}

/* A lost echo already sends the beam to level. Keep the retry budget for
 * this reference, and require fresh stationary samples before another boost. */
static void interrupt_stiction(StictionState *state)
{
    if (state->phase != STICTION_LOCK) state->phase = STICTION_TRACK;
}

static float stiction_threshold_deg(int direction)
{
    return direction > 0 ? BB_STICTION_NEG_DEG : BB_STICTION_POS_DEG;
}

static int stiction_away_from_edge(float x_mm)
{
    return x_mm >= stiction_edge_mm && x_mm <= BB_SPAN_MM - stiction_edge_mm;
}

static float compensate_stiction(StictionState *state, uint32_t stamp,
                                 float reference_mm, float x_mm, float velocity,
                                 float raw_velocity, float fuzzy_rad, float previous_rad,
                                 float *slew)
{
    float error, abs_error, threshold, limit, displacement, forward;
    int direction, in_window, quiet, near_breakaway, moved;

    if (!stiction_enabled()) return fuzzy_rad;
    if (reference_mm != state->reference_mm) {
        if (state->phase == STICTION_BOOST || state->phase == STICTION_BRAKE)
            *slew = BB_STICTION_RELEASE_RAD_S;
        reset_stiction(state, reference_mm);
    }

    error = reference_mm - x_mm;
    abs_error = fabsf(error);
    direction = error >= 0.0f ? 1 : -1;
    in_window = abs_error <= BB_STICTION_WINDOW_MM &&
                stiction_away_from_edge(x_mm) && stiction_away_from_edge(reference_mm);
    quiet = fabsf(velocity) <= stiction_quiet_m_s;
    threshold = stiction_threshold_deg(direction);
    limit = direction > 0 ? BB_THETA_NEG_DEG : BB_THETA_POS_DEG;

    if (state->phase == STICTION_HOLD && abs_error > BB_STICTION_OUT_MM)
        state->phase = STICTION_TRACK;

    if (state->phase == STICTION_BOOST) {
        displacement = (x_mm - state->anchor_mm) * state->direction;
        near_breakaway = -previous_rad * state->direction >=
                         fmaxf(0.0f, threshold - 2.0f) * stiction_rad_per_degree;
        moved = (near_breakaway &&
                ((displacement >= stiction_motion_mm && velocity * state->direction >= 0.006f) ||
                 (displacement >= 0.9f && raw_velocity * state->direction >= 0.018f))) ||
                (fabsf(displacement) >= 3.0f && fabsf(velocity) >= 0.016f);
        if (!stiction_away_from_edge(x_mm)) {
            state->phase = STICTION_LOCK;
        } else if (!in_window || direction != state->direction ||
                   abs_error <= BB_STICTION_IN_MM || moved) {
            state->phase = STICTION_BRAKE;
            state->since_ms = stamp;
        } else if (stamp - state->since_ms >= stiction_timeout_ms) {
            if (state->attempts >= stiction_max_boosts || state->boost_deg >= limit ||
                state->extra_deg >= stiction_retry_limit_deg) {
                state->phase = STICTION_LOCK;
            } else {
                state->extra_deg = fminf(state->extra_deg + stiction_retry_step_deg,
                                         stiction_retry_limit_deg);
                state->phase = STICTION_BRAKE;
                state->since_ms = stamp;
            }
        }
    }

    if (state->phase == STICTION_BRAKE) {
        *slew = BB_STICTION_RELEASE_RAD_S;
        if (!stiction_away_from_edge(x_mm)) {
            state->phase = STICTION_LOCK;
        } else if (quiet && fabsf(raw_velocity) <= 0.022f &&
                   stamp - state->since_ms >= stiction_brake_ms) {
            state->phase = STICTION_TRACK;
        } else {
            /* Brake the motion started by this pulse. The cap stays below
             * the measured static friction threshold of the reverse direction. */
            forward = fmaxf(velocity * state->direction,
                            0.8f * raw_velocity * state->direction);
            return state->direction *
                   fminf(stiction_brake_gain * fmaxf(forward, 0.0f),
                         0.65f * stiction_threshold_deg(-state->direction) *
                         stiction_rad_per_degree);
        }
    }

    if (state->phase == STICTION_WAIT && (!in_window || !quiet ||
        fabsf(x_mm - state->anchor_mm) > 2.5f || direction != state->direction))
        state->phase = STICTION_TRACK;

    if (state->phase == STICTION_TRACK || state->phase == STICTION_WAIT) {
        if (in_window && quiet && fabsf(raw_velocity) <= 0.022f && abs_error <= BB_STICTION_IN_MM) {
            state->phase = STICTION_HOLD;
        } else if (in_window && abs_error > BB_STICTION_IN_MM && quiet && threshold > 0.0f) {
            if (state->phase == STICTION_TRACK) {
                if (direction != state->direction) state->extra_deg = 0.0f;
                state->phase = STICTION_WAIT;
                state->since_ms = stamp;
                state->anchor_mm = x_mm;
                state->direction = direction;
            } else if (stamp - state->since_ms >= stiction_wait_ms) {
                if (threshold >= limit || state->attempts >= stiction_max_boosts) {
                    state->phase = STICTION_LOCK;
                } else {
                    state->phase = STICTION_BOOST;
                    ++state->attempts;
                    state->since_ms = stamp;
                    state->boost_deg = fminf(limit, threshold + BB_STICTION_MARGIN_DEG +
                                                  state->extra_deg);
                }
            } else {
                state->anchor_mm += 0.25f * (x_mm - state->anchor_mm);
            }
        }
    }

    if (state->phase == STICTION_HOLD || state->phase == STICTION_LOCK) {
        *slew = BB_STICTION_RELEASE_RAD_S;
        return 0.0f;
    }
    if (state->phase == STICTION_BOOST)
        return -state->direction * state->boost_deg *
               stiction_rad_per_degree;
    return fuzzy_rad;
}
#endif
#endif
