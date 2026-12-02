/* ===========================================================================
 *  assist.h  --  motor-assistance layer for the physical input path
 * ---------------------------------------------------------------------------
 *  Everything here operates on relative deltas and wall-clock time. None of it
 *  needs to know where the cursor is on screen, which is what makes it
 *  implementable in a HID device at all.
 *
 *  Five independent stages, each separately switchable:
 *
 *    1. gain          scale motion down for finer control
 *    2. 1-Euro filter suppress tremor without adding lag to intentional motion
 *    3. click freeze  discard the hand-jerk that a button press causes
 *    4. debounce      reject involuntary repeat clicks
 *    5. dwell click   click by holding still, for users who cannot press
 *
 *  Tuning is per-user and is not optional -- tremor frequency and amplitude
 *  vary enormously between people and across the day for the same person.
 *  Every parameter is live-adjustable over the command channel so it can be
 *  fitted with the user at the desk rather than by reflashing.
 * ======================================================================== */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <stdlib.h>

/* --- Defaults ------------------------------------------------------------
 *  Starting points, not recommendations. See assist_tuning_notes() below.
 */
#define AST_DEF_GAIN          1.00f
#define AST_DEF_MINCUTOFF     1.20f   /* Hz  */
#define AST_DEF_BETA          0.004f
#define AST_DEF_DCUTOFF       1.00f   /* Hz  */
#define AST_DEF_DEADBAND      1.50f   /* counts */
#define AST_DEF_FREEZE_MS       120
#define AST_DEF_DRAGBREAK      40.0f  /* counts during freeze = real drag */
#define AST_DEF_DEBOUNCE_MS     180
#define AST_DEF_DWELL_MS        900
#define AST_DEF_DWELL_RADIUS   12.0f  /* counts */
#define AST_DWELL_CLICK_MS       45

/* Keep the virtual position away from float32's coarse end. */
#define AST_RECENTER_AT     1000000.0f

/* ===========================================================================
 *  1-Euro filter  (Casiez, Roussel & Vogel, CHI 2012)
 * ---------------------------------------------------------------------------
 *  A fixed low-pass filter forces a choice between two bad options: cut low
 *  enough to kill tremor and the pointer lags noticeably behind intentional
 *  movement; cut high enough to feel responsive and the tremor comes through.
 *
 *  The 1-Euro filter adapts instead. Its cutoff rises with the signal's own
 *  speed:
 *
 *      fc = fc_min + beta * |velocity|
 *
 *  At rest -- which is when tremor dominates and precision matters -- the
 *  cutoff sits at fc_min and smoothing is heavy. During a deliberate sweep the
 *  cutoff climbs and the filter nearly passes the signal through, so the lag
 *  never becomes perceptible. Two parameters, and it beats far more elaborate
 *  schemes on exactly this problem.
 * ======================================================================== */

typedef struct {
    bool  init;
    float x_hat;     /* previous filtered value      */
    float dx_hat;    /* previous filtered derivative  */
} oe_t;

static inline float oe_alpha(float cutoff, float dt)
{
    const float tau = 1.0f / (2.0f * (float)M_PI * cutoff);
    return 1.0f / (1.0f + tau / dt);
}

static inline float oe_filter(oe_t *s, float x, float dt,
                              float mincutoff, float beta, float dcutoff)
{
    if (!s->init) {
        s->init   = true;
        s->x_hat  = x;
        s->dx_hat = 0.0f;
        return x;
    }

    /*  The derivative is itself low-passed at a fixed, low cutoff. Raw
     *  frame-to-frame velocity at 1 kHz is far too noisy to steer the main
     *  cutoff with -- it would make the filter chatter between smoothing
     *  hard and not smoothing at all.
     */
    const float dx     = (x - s->x_hat) / dt;
    const float a_d    = oe_alpha(dcutoff, dt);
    const float dx_hat = a_d * dx + (1.0f - a_d) * s->dx_hat;

    const float cutoff = mincutoff + beta * fabsf(dx_hat);
    const float a      = oe_alpha(cutoff, dt);
    const float x_hat  = a * x + (1.0f - a) * s->x_hat;

    s->x_hat  = x_hat;
    s->dx_hat = dx_hat;
    return x_hat;
}

/* ===========================================================================
 *  Assistance state
 * ======================================================================== */

typedef struct {
    /* ---- tuning ---- */
    bool     enabled;
    float    gain;
    float    mincutoff, beta, dcutoff;
    float    deadband;
    bool     freeze_enabled;
    uint32_t freeze_ms;
    float    drag_break;
    bool     debounce_enabled;
    uint32_t debounce_ms;
    bool     dwell_enabled;
    uint32_t dwell_ms;
    float    dwell_radius;
    uint8_t  dwell_button;

    /* ---- filter ---- */
    oe_t     fx, fy;
    float    raw_x, raw_y;        /* integrated, post-gain virtual position  */
    float    hold_x, hold_y;      /* deadband anchor                         */
    int32_t  issued_x, issued_y;  /* counts already handed downstream        */

    /* ---- click freeze ---- */
    int64_t  freeze_until_us;
    float    freeze_motion;

    /* ---- debounce ---- */
    int64_t  last_release_us[3];
    uint8_t  suppressed_mask;

    /* ---- edge detect ---- */
    uint8_t  prev_btn;        /* post-debounce, for the freeze stage */
    uint8_t  prev_raw_btn;    /* pre-debounce,  for the debounce stage */

    /* ---- dwell ---- */
    float    dwell_travel;
    int64_t  dwell_t0_us;
    bool     dwell_armed;
    uint8_t  dwell_held;
    int64_t  dwell_release_us;

    /* ---- stats ---- */
    uint32_t n_freezes, n_debounced, n_dwell_clicks;
} assist_t;

static inline void assist_init(assist_t *a)
{
    memset(a, 0, sizeof(*a));
    a->enabled          = true;
    a->gain             = AST_DEF_GAIN;
    a->mincutoff        = AST_DEF_MINCUTOFF;
    a->beta             = AST_DEF_BETA;
    a->dcutoff          = AST_DEF_DCUTOFF;
    a->deadband         = AST_DEF_DEADBAND;
    a->freeze_enabled   = true;
    a->freeze_ms        = AST_DEF_FREEZE_MS;
    a->drag_break       = AST_DEF_DRAGBREAK;
    a->debounce_enabled = true;
    a->debounce_ms      = AST_DEF_DEBOUNCE_MS;
    a->dwell_enabled    = false;
    a->dwell_armed      = true;
    a->dwell_ms         = AST_DEF_DWELL_MS;
    a->dwell_radius     = AST_DEF_DWELL_RADIUS;
    a->dwell_button     = 1;          /* left */
}

/*  float32 has ~1-count resolution by 8e6, so a long session would quietly
 *  start losing sub-count motion. Shifting the virtual origin keeps the
 *  working numbers small; everything that references it moves together, so
 *  the output is bit-identical across the shift.
 */
static inline void assist_recenter(assist_t *a)
{
    if (fabsf(a->raw_x) > AST_RECENTER_AT) {
        const float off = a->raw_x;
        a->raw_x -= off;  a->fx.x_hat -= off;  a->hold_x -= off;
        a->issued_x -= (int32_t)lroundf(off);
    }
    if (fabsf(a->raw_y) > AST_RECENTER_AT) {
        const float off = a->raw_y;
        a->raw_y -= off;  a->fy.x_hat -= off;  a->hold_y -= off;
        a->issued_y -= (int32_t)lroundf(off);
    }
}

/* ===========================================================================
 *  assist_process  --  one 1 kHz tick
 * ---------------------------------------------------------------------------
 *  in_*      raw physical deltas accumulated since the previous tick
 *  io_btn    in: buttons as reported by Board A;  out: buttons to send
 *  out_*     deltas to hand to the emit accumulator
 * ======================================================================== */
static inline void assist_process(assist_t *a,
                                  int32_t in_x, int32_t in_y, int32_t in_w,
                                  uint8_t *io_btn,
                                  int32_t *out_x, int32_t *out_y, int32_t *out_w,
                                  int64_t now_us, float dt)
{
    *out_w = in_w;   /* the wheel is a detented control; nothing to smooth */

    if (!a->enabled) {
        *out_x = in_x;
        *out_y = in_y;
        return;
    }

    /* ---- 1. gain --------------------------------------------------------
     *  Applied to the float position, not to the integer deltas, so values
     *  below 1.0 do not quantise fine movement away to nothing.
     */
    a->raw_x += (float)in_x * a->gain;
    a->raw_y += (float)in_y * a->gain;

    /* ---- 2. tremor filter ---------------------------------------------- */
    const float fx = oe_filter(&a->fx, a->raw_x, dt, a->mincutoff, a->beta, a->dcutoff);
    const float fy = oe_filter(&a->fy, a->raw_y, dt, a->mincutoff, a->beta, a->dcutoff);

    /* ---- 2b. deadband ---------------------------------------------------
     *  Filtering alone cannot finish this job. HID deltas are whole counts,
     *  so a residual oscillation of even half a count still rounds to a
     *  stream of +-1s -- the pointer visibly shivers while the hand is "still".
     *  Attenuating further is not the answer either: the cutoff needed to
     *  crush a 1-count wobble also crushes real slow movement.
     *
     *  A hysteresis band fixes it directly. Output is pinned until the
     *  filtered position escapes the band, and the anchor is then dragged
     *  along its edge rather than snapped to the new position, so movement
     *  stays continuous instead of jumping by a deadband every time it
     *  resumes. At rest the emitted delta is exactly zero.
     *
     *  Cost: positioning finer than `deadband` counts is no longer possible.
     *  For a user whose tremor is wider than that, the trade is clearly worth
     *  it; set XN 0 to disable.
     */
    if (a->deadband > 0.0f) {
        const float ex = fx - a->hold_x;
        const float ey = fy - a->hold_y;
        const float d  = sqrtf(ex * ex + ey * ey);
        if (d > a->deadband) {
            const float k = (d - a->deadband) / d;
            a->hold_x += ex * k;
            a->hold_y += ey * k;
        }
    } else {
        a->hold_x = fx;
        a->hold_y = fy;
    }

    const int32_t want_x = (int32_t)lroundf(a->hold_x);
    const int32_t want_y = (int32_t)lroundf(a->hold_y);

    int32_t dx = want_x - a->issued_x;
    int32_t dy = want_y - a->issued_y;
    a->issued_x = want_x;
    a->issued_y = want_y;

    /* ---- 3. debounce ----------------------------------------------------
     *  A tremor can bounce a finger on a switch, producing a second press the
     *  user never intended. Suppress a press that arrives too soon after the
     *  same button's release -- and remember it, so the matching release is
     *  suppressed too and the PC never sees an unbalanced pair.
     */
    uint8_t btn = *io_btn;

    const uint8_t raw_edge = (uint8_t)(btn ^ a->prev_raw_btn);

    if (a->debounce_enabled) {
        for (uint8_t i = 0; i < 3; i++) {
            const uint8_t m = (uint8_t)(1u << i);
            if (!(raw_edge & m)) continue;        /* edges only */

            if (btn & m) {
                /*  Rising edge. Suppress only if it lands inside the refractory
                 *  window after a genuine release. last_release_us starts at 0
                 *  and a fresh boot is never inside the window, so the first
                 *  press of a session always gets through.
                 */
                if (a->last_release_us[i] != 0 &&
                    now_us - a->last_release_us[i] < (int64_t)a->debounce_ms * 1000) {
                    a->suppressed_mask |= m;
                    a->n_debounced++;
                }
            } else {
                /*  Falling edge. A suppressed press must have its release
                 *  swallowed too, or the PC sees an unbalanced pair -- and the
                 *  bounce must not refresh the timer, or a rapid chatter would
                 *  keep extending its own refractory window.
                 */
                if (a->suppressed_mask & m) a->suppressed_mask &= (uint8_t)~m;
                else                        a->last_release_us[i] = now_us;
            }
        }
        btn &= (uint8_t)~a->suppressed_mask;
    }
    a->prev_raw_btn = (uint8_t)(*io_btn);

    /* ---- 4. click freeze ------------------------------------------------
     *  Pressing a switch takes force, and force moves the hand. For a user
     *  with limited fine control the cursor can travel far enough during the
     *  press to leave the target entirely -- the classic "I had it, then I
     *  clicked" failure.
     *
     *  So: on a button edge, discard motion briefly. Discard, not defer --
     *  this movement is an artefact of the click and replaying it later would
     *  just move the cursor somewhere the user never asked for.
     *
     *  The escape hatch matters as much as the freeze: sustained movement
     *  during the window means a drag, not a jerk, so the freeze lifts and
     *  the drag proceeds normally.
     */
    const uint8_t edge = (uint8_t)(btn ^ a->prev_btn);
    a->prev_btn = btn;

    if (a->freeze_enabled && edge) {
        a->freeze_until_us = now_us + (int64_t)a->freeze_ms * 1000;
        a->freeze_motion   = 0.0f;
        a->n_freezes++;
    }

    if (a->freeze_until_us > now_us) {
        a->freeze_motion += (float)(abs((int)dx) + abs((int)dy));
        if (a->freeze_motion > a->drag_break) {
            a->freeze_until_us = 0;          /* genuine drag; let it through */
        } else {
            dx = 0;
            dy = 0;                          /* discarded, not carried */
        }
    }

    /* ---- 5. dwell click -------------------------------------------------
     *  Hold still inside a radius for long enough and a click is issued. For
     *  users who can position a pointer but cannot reliably operate a switch,
     *  this is the difference between a usable machine and an unusable one.
     *
     *  Re-arming requires leaving the radius, which is what stops a parked
     *  cursor from emitting a click every dwell_ms forever.
     */
    if (a->dwell_enabled) {
        /*  Arm on entry. Without this the first dwell of a session never
         *  fires, because arming otherwise requires having left the radius
         *  first -- and a cursor that is already at rest never has.
         */
        if (a->dwell_t0_us == 0) {
            a->dwell_t0_us = now_us;
            a->dwell_armed = true;
        }

        a->dwell_travel += (float)(abs((int)dx) + abs((int)dy));

        if (a->dwell_travel > a->dwell_radius) {
            a->dwell_travel = 0.0f;
            a->dwell_t0_us  = now_us;
            a->dwell_armed  = true;
        } else if (a->dwell_armed &&
                   now_us - a->dwell_t0_us > (int64_t)a->dwell_ms * 1000) {
            a->dwell_armed      = false;
            a->dwell_held       = a->dwell_button;
            a->dwell_release_us = now_us + AST_DWELL_CLICK_MS * 1000;
            a->n_dwell_clicks++;
        }

        if (a->dwell_held) {
            if (now_us >= a->dwell_release_us) a->dwell_held = 0;
            else                               btn |= a->dwell_held;
        }
    }

    assist_recenter(a);

    *io_btn = btn;
    *out_x  = dx;
    *out_y  = dy;
}
