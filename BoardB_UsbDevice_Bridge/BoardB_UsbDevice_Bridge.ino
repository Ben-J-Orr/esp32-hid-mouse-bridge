/* ===========================================================================
 *  BoardB_UsbDevice_Bridge.ino   --   ESP32-S3, USB DEVICE side
 * ---------------------------------------------------------------------------
 *  Two jobs:
 *
 *    - HID bridge: receives ml_packet_t frames from Board A over UART1 and
 *      re-emits them to the target PC on a fixed 1 kHz cadence.
 *
 *    - Scripted automation engine: executes a queued macro program -- cubic
 *      Bezier cursor paths with a minimum-jerk velocity profile, plus button
 *      and wheel events -- driven by a test harness over the debug UART.
 *
 *  ---- Concurrency policy (read this before changing it) ------------------
 *
 *  Exactly one source drives the cursor at any instant.
 *
 *    idle    -> physical input from Board A passes through
 *    running -> the script drives; physical input is measured and DISCARDED
 *
 *  Physical motion during a run is treated as a fault. Past
 *  AUTO_CONTAMINATION_COUNTS the run aborts, the remaining queue is dropped,
 *  any script-held buttons are released, and the harness is told. This is a
 *  deliberate choice and it is the correct one for a test rig -- see the long
 *  comment above check_contamination() for why blending the two streams would
 *  silently invalidate your results instead of protecting them.
 *
 *  The abort doubles as a clutch: bump the mouse and the script yields to you.
 *
 *  ---- Toolchain ----------------------------------------------------------
 *  arduino-esp32 core 3.x. Board settings:
 *      Tools > USB Mode          : "USB-OTG (TinyUSB)"
 *      Tools > USB CDC On Boot   : Disabled
 *
 *  Native USB port (GPIO19/20) -> target PC.
 *  UART-bridge port            -> host running the test harness (115200 8N1).
 * ======================================================================== */

#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <ctype.h>
#include "esp_random.h"

#include <Preferences.h>

#include "USB.h"
#include "USBHIDMouse.h"

#include "mouse_link.h"
#include "assist.h"

/* --- Identity ------------------------------------------------------------
 *  0x303A is Espressif's vendor ID; 0x82xx is their range for user products.
 *  A custom device needs an identity, not someone else's.
 */
#define ML_USB_VID       0x303A
#define ML_USB_PID       0x8201
#define ML_USB_MANUF     "Open Input Lab"
#define ML_USB_PRODUCT   "HID Mouse Bridge"
#define ML_USB_SERIAL    "MB-0001"

/* --- Automation tuning --------------------------------------------------- */

/*  Fitts's law duration model:  MT = a + b * log2(D/W + 1)
 *
 *  Movement time grows logarithmically with distance, not linearly -- a 1000px
 *  move is nowhere near ten times a 100px move. Defaults give ~190 ms for
 *  100px and ~680 ms for 500px, which is a realistic pointing pace.
 */
#define AUTO_FITTS_A_MS        80.0f
#define AUTO_FITTS_B_MS       120.0f
#define AUTO_TARGET_W_PX       16.0f
#define AUTO_MIN_MS            40
#define AUTO_MAX_MS          4000

/*  Lateral bow of the Bezier path, as a fraction of travel distance. Humans
 *  do not move in straight lines, but more importantly for testing, a curved
 *  path sweeps a different set of pixels than a straight one -- it exercises
 *  hover states, tooltip timers and drag thresholds that a teleporting cursor
 *  jumps straight over. 0 gives a straight path.
 */
#define AUTO_BOW_FRACTION      0.08f

/*  Physical motion (sum of |dx|+|dy|) tolerated during a run before it is
 *  ruled contaminated. A few counts is sensor noise from a mouse sitting on
 *  a desk; a deliberate nudge is tens to hundreds.
 */
#define AUTO_CONTAMINATION_COUNTS  8

#define AUTO_QUEUE_LEN            32
#define AUTO_CLICK_DWELL_MS       45   /* press-to-release hold */

USBHIDMouse Mouse;

/*  Motor-assistance layer. Applies to the physical passthrough path only --
 *  a running script is not a hand and has no tremor to filter.
 */
static assist_t g_assist;

/* Timestamp of the previous tick, so the filter can use real elapsed time. */
static int64_t  g_last_tick_us = 0;

/* ===========================================================================
 *  State
 * ======================================================================== */

/*  Output accumulators, shared by both sources but written by only one at a
 *  time. int32_t because a tick's worth of motion can exceed 8-bit range;
 *  clamping to HID's -127..127 happens at emit time.
 */
static int32_t  g_acc_x = 0, g_acc_y = 0, g_acc_w = 0;

/* What the PC currently believes about the buttons. */
static uint8_t  g_sent_buttons = 0;

/* Physical side, staged between ticks. */
static int32_t  g_phys_x = 0, g_phys_y = 0, g_phys_w = 0;
static uint8_t  g_phys_buttons = 0;
static bool     g_phys_btn_edge = false;
static uint32_t g_contamination = 0;

/* Buttons the script itself is holding, tracked so an abort can release
 * exactly those and not clobber the physical state. */
static uint8_t  g_script_buttons = 0;

/* Link framing. */
static uint8_t  g_rx[sizeof(ml_packet_t)];
static uint8_t  g_rx_len   = 0;
static uint32_t g_crc_errs = 0;
static uint32_t g_frames   = 0;

/* ===========================================================================
 *  Command queue
 * ======================================================================== */

/* ===========================================================================
 *  Macro profiles
 * ---------------------------------------------------------------------------
 *  A profile is a list of timed relative steps. Each step delivers its offset
 *  linearly across its duration, and steps run back to back, so a multi-step
 *  profile traces a continuous path at a controlled speed.
 *
 *  Linear, not the Bezier path used by 'M'. Two reasons, both about
 *  reproducibility: the Bezier's lateral bow is deliberately randomised, and
 *  its min-jerk profile decelerates to zero at each endpoint -- which would
 *  make a multi-step path stutter at every step boundary. A macro should
 *  replay identically every time and move smoothly across its own joints.
 *
 *  Built-in profiles are `static const`, so on ESP32 they live in .rodata --
 *  genuinely in flash, costing no RAM, and memory-mapped so they can be read
 *  by ordinary dereference. The PROGMEM/pgm_read_* dance is an AVR
 *  workaround and is neither needed nor useful here.
 * ======================================================================== */

typedef struct {
    uint32_t dur_ms;   /* time to spread this step over */
    int16_t  dx, dy;   /* relative offset for the step  */
} macro_step_t;

typedef struct {
    const char         *name;
    const macro_step_t *steps;
    uint16_t            n;
} macro_profile_t;

/* Trace a 300x300 box. Exercises hover and drag regions on all four edges. */
static const macro_step_t MP_SQUARE[] = {
    { 300,  300,    0 },
    { 300,    0,  300 },
    { 300, -300,    0 },
    { 300,    0, -300 },
};

/* Slow horizontal sweep. For tooltip and hover-delay timing. */
static const macro_step_t MP_SWEEP[] = {
    { 900,  800,   0 },
    { 400,    0,   0 },      /* dwell at the far end */
    { 900, -800,   0 },
};

/* Decreasing zigzag settling to rest. For motion-triggered UI and for
 * checking that a hover target survives an approach that overshoots. */
static const macro_step_t MP_SETTLE[] = {
    { 180,  240, -120 },
    { 160, -160,   80 },
    { 140,  100,  -50 },
    { 120,  -60,   30 },
    { 100,   30,  -15 },
    { 300,    0,    0 },
};

/* Small square, for fine-grained drag-threshold work. */
static const macro_step_t MP_NUDGE[] = {
    { 120,  40,   0 },
    { 120,   0,  40 },
    { 120, -40,   0 },
    { 120,   0, -40 },
};

/*  User profile, defined over the command channel and persisted in NVS.
 *  Held in RAM while in use; NVS is the backing store across reboots.
 */
#define MP_USER_MAX  64
static macro_step_t g_user_steps[MP_USER_MAX];
static uint16_t     g_user_n     = 0;
static uint16_t     g_user_fill  = 0;   /* steps appended so far while defining */
static bool         g_user_defining = false;

static Preferences  g_prefs;

static const macro_profile_t MP_TABLE[] = {
    { "square", MP_SQUARE, (uint16_t)(sizeof(MP_SQUARE) / sizeof(MP_SQUARE[0])) },
    { "sweep",  MP_SWEEP,  (uint16_t)(sizeof(MP_SWEEP)  / sizeof(MP_SWEEP[0]))  },
    { "settle", MP_SETTLE, (uint16_t)(sizeof(MP_SETTLE) / sizeof(MP_SETTLE[0])) },
    { "nudge",  MP_NUDGE,  (uint16_t)(sizeof(MP_NUDGE)  / sizeof(MP_NUDGE[0]))  },
};
#define MP_TABLE_N  (sizeof(MP_TABLE) / sizeof(MP_TABLE[0]))

/* Filled in on demand so the user profile can be played by name like any
 * other; kept separate from the const table because its contents change. */
static macro_profile_t g_user_profile = { "user", g_user_steps, 0 };

#define MP_NVS_NS   "macro"
#define MP_NVS_KEY  "user"

static bool user_profile_save(void)
{
    if (!g_prefs.begin(MP_NVS_NS, false)) return false;
    const size_t bytes = (size_t)g_user_n * sizeof(macro_step_t);
    const size_t w = g_prefs.putBytes(MP_NVS_KEY, g_user_steps, bytes);
    g_prefs.end();
    return w == bytes;
}

static void user_profile_load(void)
{
    if (!g_prefs.begin(MP_NVS_NS, true)) return;
    const size_t bytes = g_prefs.getBytesLength(MP_NVS_KEY);

    /*  Reject anything that is not a whole number of steps or does not fit.
     *  NVS contents outlive firmware versions -- a struct layout change would
     *  otherwise be read back as garbage and played as motion.
     */
    if (bytes > 0 && bytes <= sizeof(g_user_steps) &&
        (bytes % sizeof(macro_step_t)) == 0) {
        g_prefs.getBytes(MP_NVS_KEY, g_user_steps, bytes);
        g_user_n = (uint16_t)(bytes / sizeof(macro_step_t));
    }
    g_prefs.end();
}

static const macro_profile_t *profile_find(const char *name)
{
    for (size_t i = 0; i < MP_TABLE_N; i++) {
        if (strcasecmp(name, MP_TABLE[i].name) == 0) return &MP_TABLE[i];
    }
    if (strcasecmp(name, "user") == 0 && g_user_n > 0) {
        g_user_profile.n = g_user_n;
        return &g_user_profile;
    }
    return NULL;
}

typedef enum {
    CMD_MOVE,      /* a = dx, b = dy, dur = travel time                */
    CMD_STEP,      /* a = dx, b = dy, dur = time; linear, for profiles */
    CMD_PRESS,     /* a = button mask                                  */
    CMD_RELEASE,   /* a = button mask                                  */
    CMD_WHEEL,     /* a = detents                                      */
    CMD_DELAY      /* dur = milliseconds                               */
} cmd_kind_t;

typedef struct {
    cmd_kind_t kind;
    int32_t    a, b;
    uint32_t   dur_ms;
} cmd_t;

static cmd_t   g_q[AUTO_QUEUE_LEN];
static uint8_t g_qhead = 0, g_qtail = 0, g_qcount = 0;

static bool queue_push(cmd_kind_t k, int32_t a, int32_t b, uint32_t dur_ms)
{
    if (g_qcount >= AUTO_QUEUE_LEN) return false;
    g_q[g_qtail].kind   = k;
    g_q[g_qtail].a      = a;
    g_q[g_qtail].b      = b;
    g_q[g_qtail].dur_ms = dur_ms;
    g_qtail = (uint8_t)((g_qtail + 1) % AUTO_QUEUE_LEN);
    g_qcount++;
    return true;
}

static void queue_clear(void)
{
    g_qhead = g_qtail = g_qcount = 0;
}

/* ===========================================================================
 *  Scripted motion engine
 * ======================================================================== */

static bool     g_cur_active   = false;
static cmd_t    g_cur;
static int64_t  g_cur_start_us = 0;
static int64_t  g_cur_dur_us   = 0;

/*  Bezier control points, in a local frame with P0 fixed at the origin and
 *  P3 at the relative target. We never know the cursor's absolute screen
 *  position -- HID deltas are relative -- so every move is planned in its own
 *  frame starting at zero.
 */
static float    g_p1x, g_p1y, g_p2x, g_p2y, g_p3x, g_p3y;

/*  Profile playback. Steps are pulled one at a time rather than expanded into
 *  the command queue, so a profile may be longer than the queue is deep.
 */
static const macro_profile_t *g_play   = NULL;
static uint16_t                g_play_i = 0;

/*  Set by abort_script() so the run's end is reported once, as !ABORT, and
 *  not followed by a !DONE that would make the terminal state ambiguous for
 *  a harness parsing the stream.
 */
static bool                    g_aborted = false;

/*  Cumulative integer counts the script has already handed to the accumulator.
 *  Each tick emits (rounded position so far) - (counts already issued), which
 *  is self-correcting: rounding error cannot accumulate, and the final tick
 *  lands exactly on the requested total.
 */
static int32_t  g_issued_x = 0, g_issued_y = 0;

static inline float frand_signed(void)
{
    return ((float)(esp_random() >> 8) / (float)(1 << 23)) - 1.0f;  /* -1..+1 */
}

/*  Cubic Bezier with P0 = 0. */
static inline float bezier(float p1, float p2, float p3, float s)
{
    const float m = 1.0f - s;
    return 3.0f * m * m * s * p1
         + 3.0f * m * s * s * p2
         +        s * s * s * p3;
}

/*  Minimum-jerk position profile (Flash & Hogan, 1985): the trajectory a
 *  human arm actually follows in a point-to-point reach.
 *
 *      s(t) = 10t^3 - 15t^4 + 6t^5
 *
 *  Velocity and acceleration are both zero at t=0 and t=1, so motion eases in
 *  and out rather than starting and stopping instantaneously. That is the
 *  acceleration/inertia behaviour you want, and it comes from one polynomial
 *  rather than a pile of hand-tuned special cases.
 */
static inline float min_jerk(float t)
{
    return t * t * t * (10.0f + t * (-15.0f + 6.0f * t));
}

static uint32_t estimate_duration_ms(float dist_px)
{
    if (dist_px < 1.0f) return AUTO_MIN_MS;
    float mt = AUTO_FITTS_A_MS
             + AUTO_FITTS_B_MS * log2f(dist_px / AUTO_TARGET_W_PX + 1.0f);
    if (mt < (float)AUTO_MIN_MS) mt = (float)AUTO_MIN_MS;
    if (mt > (float)AUTO_MAX_MS) mt = (float)AUTO_MAX_MS;
    return (uint32_t)mt;
}

static void plan_move(int32_t tx, int32_t ty, uint32_t dur_ms)
{
    g_p3x = (float)tx;
    g_p3y = (float)ty;

    const float len = sqrtf(g_p3x * g_p3x + g_p3y * g_p3y);

    if (len < 1.0f) {
        /* Degenerate: no direction to bow along. Straight line. */
        g_p1x = g_p3x * 0.33f;  g_p1y = g_p3y * 0.33f;
        g_p2x = g_p3x * 0.66f;  g_p2y = g_p3y * 0.66f;
    } else {
        /* Unit vector along the path, and its perpendicular. */
        const float ux = g_p3x / len, uy = g_p3y / len;
        const float px = -uy,         py = ux;

        /*  Both control points are pushed off-axis, the second less than the
         *  first, which produces a gentle asymmetric arc rather than a
         *  symmetric bulge. Sign is randomised so repeated moves between the
         *  same two points do not trace an identical path -- which for
         *  testing means repeated runs sweep slightly different pixels.
         */
        const float bow = len * AUTO_BOW_FRACTION * frand_signed();

        g_p1x = g_p3x * 0.30f + px * bow;
        g_p1y = g_p3y * 0.30f + py * bow;
        g_p2x = g_p3x * 0.65f + px * bow * 0.45f;
        g_p2y = g_p3y * 0.65f + py * bow * 0.45f;
    }

    g_issued_x = 0;
    g_issued_y = 0;
    g_cur_dur_us = (int64_t)(dur_ms ? dur_ms : estimate_duration_ms(len)) * 1000;
}

static void start_next_command(int64_t now_us)
{
    if (g_qcount == 0) {
        /*  Queue drained. If a profile is playing, take its next step.
         *  Explicit commands therefore always run ahead of profile steps,
         *  which is what you want if the harness interjects mid-playback.
         */
        if (g_play && g_play_i < g_play->n) {
            const macro_step_t *st = &g_play->steps[g_play_i++];
            g_cur.kind   = CMD_STEP;
            g_cur.a      = st->dx;
            g_cur.b      = st->dy;
            g_cur.dur_ms = st->dur_ms;

            g_cur_active   = true;
            g_cur_start_us = now_us;
            g_cur_dur_us   = (int64_t)st->dur_ms * 1000;
            g_issued_x = g_issued_y = 0;

            if (g_play_i >= g_play->n) g_play = NULL;  /* last step */
            return;
        }
        return;
    }

    g_cur   = g_q[g_qhead];
    g_qhead = (uint8_t)((g_qhead + 1) % AUTO_QUEUE_LEN);
    g_qcount--;

    g_cur_active   = true;
    g_cur_start_us = now_us;
    g_cur_dur_us   = (int64_t)g_cur.dur_ms * 1000;

    switch (g_cur.kind) {

    case CMD_MOVE:
        plan_move(g_cur.a, g_cur.b, g_cur.dur_ms);
        break;

    case CMD_STEP:
        g_issued_x = g_issued_y = 0;
        break;

    case CMD_PRESS:
        g_script_buttons |= (uint8_t)g_cur.a;
        break;

    case CMD_RELEASE:
        g_script_buttons &= (uint8_t)~g_cur.a;
        break;

    case CMD_WHEEL:
        /*  Handed over whole. Clamp-with-carry in emit_report() drains it at
         *  up to 127 detents per tick, which no real scroll ever exceeds.
         */
        g_acc_w += g_cur.a;
        break;

    case CMD_DELAY:
        break;
    }
}

/*  Advance the active MOVE by one tick. */
static void tick_move(int64_t now_us)
{
    float t = (g_cur_dur_us > 0)
            ? (float)(now_us - g_cur_start_us) / (float)g_cur_dur_us
            : 1.0f;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;

    /*  Path shape and speed along it are separate concerns: the Bezier is
     *  evaluated at the min-jerk-warped parameter, not at raw time. Feeding
     *  raw t here would trace the same curve at a robotic constant pace.
     */
    const float s = min_jerk(t);

    const int32_t want_x = (int32_t)lroundf(bezier(g_p1x, g_p2x, g_p3x, s));
    const int32_t want_y = (int32_t)lroundf(bezier(g_p1y, g_p2y, g_p3y, s));

    g_acc_x   += want_x - g_issued_x;
    g_acc_y   += want_y - g_issued_y;
    g_issued_x = want_x;
    g_issued_y = want_y;
}

/*  Advance the active CMD_STEP by one tick.
 *
 *  Same self-correcting form as tick_move(): emit (rounded position so far)
 *  minus (counts already issued), so rounding error cannot accumulate and the
 *  final tick lands exactly on the step's stated offset.
 */
static void tick_step(int64_t now_us)
{
    float t = (g_cur_dur_us > 0)
            ? (float)(now_us - g_cur_start_us) / (float)g_cur_dur_us
            : 1.0f;
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;

    const int32_t want_x = (int32_t)lroundf((float)g_cur.a * t);
    const int32_t want_y = (int32_t)lroundf((float)g_cur.b * t);

    g_acc_x   += want_x - g_issued_x;
    g_acc_y   += want_y - g_issued_y;
    g_issued_x = want_x;
    g_issued_y = want_y;
}

static void abort_script(const char *reason)
{
    /*  Release anything the script was holding. Aborting mid-drag without
     *  this leaves the target PC with a button stuck down forever.
     */
    if (g_script_buttons) {
        Mouse.release(g_script_buttons);
        g_sent_buttons &= (uint8_t)~g_script_buttons;
        g_script_buttons = 0;
    }

    /*  Drop the whole queue, not just the current command. A macro is a
     *  sequence with preconditions -- resuming at step 7 when step 6 did not
     *  complete produces a result that looks like a test outcome but is not
     *  one. Fail the run and let the harness decide.
     */
    g_aborted = true;
    const uint8_t dropped = g_qcount;
    const uint16_t left   = g_play ? (uint16_t)(g_play->n - g_play_i) : 0;
    g_play   = NULL;
    g_play_i = 0;
    queue_clear();
    g_cur_active = false;
    g_issued_x = g_issued_y = 0;

    Serial.printf("!ABORT %s dropped=%u steps_left=%u contamination=%lu\n",
                  reason, dropped, left, (unsigned long)g_contamination);
}

static inline bool script_running(void)
{
    return g_cur_active || g_qcount > 0 || g_play != NULL;
}

/* ===========================================================================
 *  Link receive
 * ======================================================================== */

static void link_poll(void)
{
    while (Serial1.available()) {
        uint8_t b = (uint8_t)Serial1.read();

        if (g_rx_len == 0) {
            if (b == ML_SYNC0) g_rx[g_rx_len++] = b;
            continue;
        }

        if (g_rx_len == 1) {
            if (b == ML_SYNC1) {
                g_rx[g_rx_len++] = b;
            } else if (b == ML_SYNC0) {
                /* hold: this byte may be the real frame start */
            } else {
                g_rx_len = 0;
            }
            continue;
        }

        g_rx[g_rx_len++] = b;
        if (g_rx_len < sizeof(ml_packet_t)) continue;
        g_rx_len = 0;

        ml_packet_t pkt;
        memcpy(&pkt, g_rx, sizeof(pkt));

        if (ml_crc(&pkt) != pkt.crc) {
            /* A steady stream of these means the boards disagree about
             * ML_BAUD or ML_PROTO_VER, not line noise. */
            g_crc_errs++;
            continue;
        }
        g_frames++;

        g_phys_x += pkt.dx;
        g_phys_y += pkt.dy;
        g_phys_w += pkt.wheel;

        if (pkt.buttons != g_phys_buttons) {
            g_phys_buttons  = pkt.buttons;
            g_phys_btn_edge = true;
        }

        /* Magnitude, not net displacement: a shake that returns to where it
         * started is still contamination. */
        g_contamination += (uint32_t)(abs((int)pkt.dx) + abs((int)pkt.dy));
    }
}

/* ===========================================================================
 *  Contamination policy
 * ---------------------------------------------------------------------------
 *  Why physical input aborts the run instead of being blended into it.
 *
 *  Blending -- vector-adding the operator's deltas to the script's -- sounds
 *  protective, but for a test rig it is the failure mode, not the fix:
 *
 *    - The script's whole contract is "the pointer travelled exactly here."
 *      Add an uncontrolled second term and it lands somewhere else. The click
 *      at the end of the path hits a different widget, and the run still
 *      reports pass or fail as though nothing happened.
 *
 *    - That corrupted result is indistinguishable from a real one after the
 *      fact. There is no artefact in the log saying the input was polluted.
 *      A test suite that cannot tell a valid run from an invalid one is worse
 *      than no test suite, because you will act on its output.
 *
 *    - Smoothness is not a test property. "The cursor does not visibly fight
 *      itself" matters when a person is watching a pointer they believe they
 *      control. A headless CI rig has no opinion about jitter.
 *
 *  So: detect, abort, report, and let the harness re-run the case cleanly.
 *  That is what every mature UI automation stack does with external input,
 *  and it is the behaviour that makes the results trustworthy.
 * ======================================================================== */
static void check_contamination(void)
{
    if (!script_running()) return;

    if (g_contamination >= AUTO_CONTAMINATION_COUNTS) {
        abort_script("physical-motion");
    } else if (g_phys_btn_edge && g_phys_buttons != 0) {
        abort_script("physical-button");
    }
}

/* ===========================================================================
 *  Report emission
 * ======================================================================== */

/*  Take as much as one HID report can carry, leave the rest behind.
 *
 *  Plain saturation would discard the excess and lose distance precisely when
 *  motion is fastest. Subtracting only what was actually sent preserves total
 *  displacement exactly -- which matters more here than in a pure bridge,
 *  because a scripted path that arrives short lands on the wrong widget.
 */
static int8_t take_clamped(int32_t *acc)
{
    int32_t v = *acc;
    if (v >  127) v =  127;
    if (v < -127) v = -127;
    *acc -= v;
    return (int8_t)v;
}

static void emit_report(int64_t now_us)
{
    check_contamination();

    uint8_t want_buttons;

    if (script_running()) {
        /* ---- Script drives ------------------------------------------- */
        if (!g_cur_active) {
            start_next_command(now_us);
        }

        if (g_cur_active) {
            if      (g_cur.kind == CMD_MOVE) tick_move(now_us);
            else if (g_cur.kind == CMD_STEP) tick_step(now_us);
            if (now_us - g_cur_start_us >= g_cur_dur_us) {
                g_cur_active = false;      /* next command starts next tick */
            }
        }

        want_buttons = g_script_buttons;

        /*  Physical input is discarded, not queued. Holding it back to
         *  replay later would apply the operator's nudge at an arbitrary
         *  point after the run -- surprising, and no more correct.
         */
        g_phys_x = g_phys_y = g_phys_w = 0;

    } else {
        /* ---- Passthrough, through the assistance layer ---------------- */
        int32_t ax = 0, ay = 0, aw = 0;
        uint8_t abtn = g_phys_buttons;

        /*  Real elapsed time, not the nominal 1 ms. The 1-Euro filter's
         *  cutoff maths is dt-dependent, so feeding it a constant while the
         *  loop occasionally runs long would quietly mistune it. Clamped to
         *  keep one stalled tick from producing a nonsense velocity.
         */
        float dt = (float)(now_us - g_last_tick_us) * 1e-6f;
        if (dt < 0.0002f) dt = 0.0002f;
        if (dt > 0.0200f) dt = 0.0200f;

        assist_process(&g_assist,
                       g_phys_x, g_phys_y, g_phys_w,
                       &abtn, &ax, &ay, &aw,
                       now_us, dt);

        g_acc_x += ax;
        g_acc_y += ay;
        g_acc_w += aw;
        g_phys_x = g_phys_y = g_phys_w = 0;

        want_buttons    = abtn;
        g_contamination = 0;    /* fresh budget for the next run */
    }
    g_last_tick_us = now_us;
    g_phys_btn_edge = false;

    /*  Button transitions. press()/release() each send their own zero-motion
     *  report, so a tick with a button change produces two reports. Legal and
     *  unremarkable -- real mice send button-only reports constantly. If you
     *  ever need strictly one report per tick, drop USBHIDMouse for USBHID
     *  with your own descriptor.
     */
    uint8_t changed = want_buttons ^ g_sent_buttons;
    if (changed) {
        uint8_t released = changed & ~want_buttons;
        uint8_t pressed  = changed &  want_buttons;
        if (released) Mouse.release(released);   /* release before press */
        if (pressed)  Mouse.press(pressed);
        g_sent_buttons = want_buttons;
    }

    int8_t dx = take_clamped(&g_acc_x);
    int8_t dy = take_clamped(&g_acc_y);
    int8_t dw = take_clamped(&g_acc_w);

    /* An empty report conveys nothing; suppressing it keeps the bus and the
     * host's input stack idle when nothing is happening. */
    if (dx || dy || dw) {
        Mouse.move(dx, dy, dw, 0);
    }
}

/* ===========================================================================
 *  Harness command channel  (Serial / UART0, 115200 8N1)
 * ---------------------------------------------------------------------------
 *    M <dx> <dy> [ms]   move relative; omit ms for a Fitts-law estimate
 *    P <mask>           press   (1=L 2=R 4=M)
 *    U <mask>           release
 *    C <mask>           click = press + dwell + release
 *    W <detents>        wheel
 *    D <ms>             delay
 *    A                  abort and clear the queue
 *    ?                  status
 *
 *  Replies: "+OK <n>" queued, "-ERR <why>", "!ABORT ...", "!DONE".
 *  Example run:  M 420 -160 \n C 1 \n D 250 \n M -420 160
 * ======================================================================== */

static char    g_cmdbuf[96];
static uint8_t g_cmdlen = 0;

static void execute_line(char *line)
{
    while (*line == ' ' || *line == '\t') line++;
    if (*line == '\0') return;

    const char op = (char)toupper((unsigned char)*line);
    char *args = line + 1;

    long a = 0, b = 0, c = 0;
    const int n = sscanf(args, "%ld %ld %ld", &a, &b, &c);

    switch (op) {

    case 'M':
        if (n < 2) { Serial.println("-ERR usage: M <dx> <dy> [ms]"); return; }
        if (!queue_push(CMD_MOVE, (int32_t)a, (int32_t)b,
                        (n >= 3) ? (uint32_t)c : 0)) {
            Serial.println("-ERR queue full");
            return;
        }
        break;

    case 'P':
        if (n < 1) { Serial.println("-ERR usage: P <mask>"); return; }
        queue_push(CMD_PRESS, (int32_t)(a & 0x07), 0, 1);
        break;

    case 'U':
        if (n < 1) { Serial.println("-ERR usage: U <mask>"); return; }
        queue_push(CMD_RELEASE, (int32_t)(a & 0x07), 0, 1);
        break;

    case 'C':
        /* Decomposed at parse time so the runner stays a flat state machine. */
        if (n < 1) { Serial.println("-ERR usage: C <mask>"); return; }
        if (g_qcount + 3 > AUTO_QUEUE_LEN) { Serial.println("-ERR queue full"); return; }
        queue_push(CMD_PRESS,   (int32_t)(a & 0x07), 0, 1);
        queue_push(CMD_DELAY,   0, 0, AUTO_CLICK_DWELL_MS);
        queue_push(CMD_RELEASE, (int32_t)(a & 0x07), 0, 1);
        break;

    case 'W':
        if (n < 1) { Serial.println("-ERR usage: W <detents>"); return; }
        queue_push(CMD_WHEEL, (int32_t)a, 0, 1);
        break;

    case 'D':
        if (n < 1) { Serial.println("-ERR usage: D <ms>"); return; }
        queue_push(CMD_DELAY, 0, 0, (uint32_t)a);
        break;

    case 'A':
        abort_script("harness-request");
        return;

    /*  Profile playback and definition.
     *    R  <name>            play a profile (square|sweep|settle|nudge|user)
     *    RL                   list profiles
     *    RD                   begin defining the user profile (clears it)
     *    RS <ms> <dx> <dy>    append a step while defining
     *    RW                   finish and persist to NVS
     */
    case 'R': {
        const char sub = (char)toupper((unsigned char)*args);

        if (sub == 'L') {
            for (size_t i = 0; i < MP_TABLE_N; i++) {
                Serial.printf("+PROFILE %s steps=%u\n",
                              MP_TABLE[i].name, MP_TABLE[i].n);
            }
            Serial.printf("+PROFILE user steps=%u%s\n",
                          g_user_n, g_user_n ? "" : " (empty)");
            return;
        }

        if (sub == 'D') {
            g_user_defining = true;
            g_user_fill     = 0;
            Serial.printf("+OK defining max=%d\n", MP_USER_MAX);
            return;
        }

        if (sub == 'S') {
            if (!g_user_defining) { Serial.println("-ERR not defining; send RD first"); return; }
            if (g_user_fill >= MP_USER_MAX) { Serial.println("-ERR profile full"); return; }
            long ms = 0, sx = 0, sy = 0;
            if (sscanf(args + 1, "%ld %ld %ld", &ms, &sx, &sy) < 3) {
                Serial.println("-ERR usage: RS <ms> <dx> <dy>");
                return;
            }
            if (ms < 1 || ms > 60000)            { Serial.println("-ERR duration out of range"); return; }
            if (sx < -32000 || sx > 32000 ||
                sy < -32000 || sy > 32000)       { Serial.println("-ERR offset out of range"); return; }
            g_user_steps[g_user_fill].dur_ms = (uint32_t)ms;
            g_user_steps[g_user_fill].dx     = (int16_t)sx;
            g_user_steps[g_user_fill].dy     = (int16_t)sy;
            g_user_fill++;
            Serial.printf("+OK %u\n", g_user_fill);
            return;
        }

        if (sub == 'W') {
            if (!g_user_defining) { Serial.println("-ERR not defining"); return; }
            g_user_defining = false;
            g_user_n        = g_user_fill;
            Serial.println(user_profile_save() ? "+OK saved" : "-ERR nvs write failed");
            return;
        }

        /* Bare "R <name>": play it. */
        {
            char nm[24];
            if (sscanf(args, "%23s", nm) != 1) { Serial.println("-ERR usage: R <name>"); return; }

            /*  Refuse to start on top of a run in progress. Silently merging
             *  two profiles would produce a path neither of them describes.
             */
            if (script_running()) { Serial.println("-ERR busy; send A to abort"); return; }

            const macro_profile_t *pf = profile_find(nm);
            if (!pf)        { Serial.println("-ERR no such profile"); return; }
            if (pf->n == 0) { Serial.println("-ERR profile empty"); return; }

            g_play          = pf;
            g_play_i        = 0;
            g_contamination = 0;
            g_aborted       = false;
            Serial.printf("+OK play %s steps=%u\n", pf->name, pf->n);
            return;
        }
    }

    /*  Assistance tuning. Integer arguments with fixed scaling, because
     *  scanf's float support is not reliably linked in on this core.
     *    XE <0|1>                       enable/bypass the whole layer
     *    XG <gain x1000>                1000 = unity; try 600 for fine work
     *    XF <mincutoff x1000> <beta x1e6>
     *    XN <deadband counts>           0 disables
     *    XZ <0|1> <freeze_ms>           click freeze
     *    XB <0|1> <debounce_ms>         repeat-click rejection
     *    XD <0|1> <dwell_ms> <radius>   dwell click
     */
    case 'X': {
        const char sub = (char)toupper((unsigned char)*args);
        char *sargs = args + 1;
        long p = 0, q = 0, r = 0;
        const int sn = sscanf(sargs, "%ld %ld %ld", &p, &q, &r);

        switch (sub) {
        case 'E':
            if (sn < 1) { Serial.println("-ERR usage: XE <0|1>"); return; }
            g_assist.enabled = (p != 0);
            break;
        case 'G':
            if (sn < 1) { Serial.println("-ERR usage: XG <gain x1000>"); return; }
            if (p < 50 || p > 4000) { Serial.println("-ERR gain out of range"); return; }
            g_assist.gain = (float)p / 1000.0f;
            break;
        case 'F':
            if (sn < 2) { Serial.println("-ERR usage: XF <mincut x1000> <beta x1e6>"); return; }
            if (p < 100 || p > 20000) { Serial.println("-ERR mincutoff out of range"); return; }
            g_assist.mincutoff = (float)p / 1000.0f;
            g_assist.beta      = (float)q / 1000000.0f;
            break;
        case 'N':
            if (sn < 1) { Serial.println("-ERR usage: XN <deadband counts>"); return; }
            if (p < 0 || p > 50) { Serial.println("-ERR deadband out of range"); return; }
            g_assist.deadband = (float)p;
            break;
        case 'Z':
            if (sn < 1) { Serial.println("-ERR usage: XZ <0|1> [ms]"); return; }
            g_assist.freeze_enabled = (p != 0);
            if (sn >= 2) g_assist.freeze_ms = (uint32_t)q;
            break;
        case 'B':
            if (sn < 1) { Serial.println("-ERR usage: XB <0|1> [ms]"); return; }
            g_assist.debounce_enabled = (p != 0);
            if (sn >= 2) g_assist.debounce_ms = (uint32_t)q;
            break;
        case 'D':
            if (sn < 1) { Serial.println("-ERR usage: XD <0|1> [ms] [radius]"); return; }
            g_assist.dwell_enabled = (p != 0);
            if (sn >= 2) g_assist.dwell_ms     = (uint32_t)q;
            if (sn >= 3) g_assist.dwell_radius = (float)r;
            break;
        case '\0':
        case '?':
            Serial.printf("+ASSIST en=%d gain=%.3f mincut=%.3f beta=%.6f "
                          "dead=%.1f freeze=%d/%lums debounce=%d/%lums dwell=%d/%lums/r%.0f "
                          "| freezes=%lu debounced=%lu dwellclicks=%lu\n",
                          g_assist.enabled ? 1 : 0,
                          g_assist.gain, g_assist.mincutoff, g_assist.beta,
                          g_assist.deadband,
                          g_assist.freeze_enabled ? 1 : 0, (unsigned long)g_assist.freeze_ms,
                          g_assist.debounce_enabled ? 1 : 0, (unsigned long)g_assist.debounce_ms,
                          g_assist.dwell_enabled ? 1 : 0, (unsigned long)g_assist.dwell_ms,
                          g_assist.dwell_radius,
                          (unsigned long)g_assist.n_freezes,
                          (unsigned long)g_assist.n_debounced,
                          (unsigned long)g_assist.n_dwell_clicks);
            return;
        default:
            Serial.println("-ERR unknown assist subcommand");
            return;
        }
        Serial.println("+OK");
        return;
    }

    case '?':
        Serial.printf("+STATUS run=%d queue=%u frames=%lu crc_err=%lu "
                      "contam=%lu resid=(%ld,%ld) play=%s %u/%u\n",
                      script_running() ? 1 : 0, g_qcount,
                      (unsigned long)g_frames, (unsigned long)g_crc_errs,
                      (unsigned long)g_contamination,
                      (long)g_acc_x, (long)g_acc_y,
                      g_play ? g_play->name : "-",
                      g_play ? g_play_i : 0,
                      g_play ? g_play->n : 0);
        return;

    default:
        Serial.println("-ERR unknown opcode");
        return;
    }

    /* Reset the contamination budget when a run is first queued. */
    if (g_qcount > 0 && !g_cur_active) { g_contamination = 0; g_aborted = false; }

    Serial.printf("+OK %u\n", g_qcount);
}

static void command_poll(void)
{
    while (Serial.available()) {
        char ch = (char)Serial.read();

        if (ch == '\r') continue;

        if (ch == '\n') {
            g_cmdbuf[g_cmdlen] = '\0';
            if (g_cmdlen) execute_line(g_cmdbuf);
            g_cmdlen = 0;
            continue;
        }

        if (g_cmdlen < sizeof(g_cmdbuf) - 1) {
            g_cmdbuf[g_cmdlen++] = ch;
        } else {
            g_cmdlen = 0;                       /* overlong line: discard */
            Serial.println("-ERR line too long");
        }
    }
}

/* ===========================================================================
 *  setup / loop
 * ======================================================================== */

static const int64_t ML_TICK_US  = 1000;        /* 1 kHz */
static int64_t       g_next_tick    = 0;

void setup(void)
{
    Serial.begin(115200);                       /* harness command channel */

    /* setRxBufferSize() must precede begin(). 1024 bytes is ~146 frames. */
    Serial1.setRxBufferSize(1152);  /* 128 frames of slack at 9 bytes each */
    Serial1.begin(ML_BAUD, SERIAL_8N1, ML_PIN_RX, ML_PIN_TX);

    USB.VID(ML_USB_VID);
    USB.PID(ML_USB_PID);
    USB.manufacturerName(ML_USB_MANUF);
    USB.productName(ML_USB_PRODUCT);
    USB.serialNumber(ML_USB_SERIAL);
    USB.usbVersion(0x0200);
    USB.usbPower(100);

    Mouse.begin();                              /* register HID interface... */
    USB.begin();                                /* ...then enumerate         */

    assist_init(&g_assist);
    user_profile_load();

    g_last_tick_us = esp_timer_get_time();
    g_next_tick    = g_last_tick_us + ML_TICK_US;

    Serial.printf("+READY board-b bridge+automation+assist profiles=%u user=%u\n",
                  (unsigned)MP_TABLE_N, g_user_n);
}

void loop(void)
{
    /*  Tight poll, no delay. arduino-esp32 leaves core 1's idle task out of
     *  the task watchdog precisely so loop() may spin. Move this engine to
     *  core 0 or into your own task and you must feed the watchdog yourself.
     */
    link_poll();
    command_poll();

    const int64_t now = esp_timer_get_time();
    if (now < g_next_tick) return;

    /* Advance by exactly one period; rebasing to `now` lets scheduling jitter
     * accumulate into drift off the 1 kHz grid. */
    g_next_tick += ML_TICK_US;

    /* Unless we fell badly behind. Catching up would fire a burst of
     * back-to-back reports, which is visibly worse than skipping the gap. */
    if (now - g_next_tick > ML_TICK_US * 4) {
        g_next_tick = now + ML_TICK_US;
    }

    const bool was_running = script_running();
    emit_report(now);
    if (was_running && !script_running() && !g_aborted) {
        Serial.println("!DONE");
    }
}
