/*
 * Brave Fencer Musashi: right-stick camera with L2/R2 zoom.
 *
 * Backs the default-off package "brave-fencer-musashi.enhancement.camera".
 * With the package off nothing here runs and the camera is the original one.
 *
 * Where it works. The game lets the player turn the camera only in the town
 * areas whose camera handler runs an "8-direction step" function: each frame
 * it reads the pad, moves a direction index (camera +0xA0, 0..7) one step on
 * L2 (bit 0) or R2 (bit 1), and sets the camera's yaw target (+0x22) to
 * (index + 1) * 0x200. Areas without it ignore L2/R2 or use them to toggle the
 * zoom. This plugin wraps exactly that function, so it runs only where and
 * when the game itself would honour L2/R2: the condition is the game's own.
 * Everywhere else the stick and L2/R2 keep their normal function.
 *
 * The function sits at one of nine addresses, by overlay (all area overlays
 * load at one slot, 0x80128158). Each wrap is guarded by the function's first
 * four words, which no other code binary holds at these addresses, and checks
 * seven more words of the function before it acts.
 *
 * Camera record (0x80126948 for the field camera; the wrap uses a0):
 *   +0x14 distance target (+0x10 eases toward it by 1/4 per frame),
 *   +0x18 pitch, +0x1A yaw, +0x20 pitch target, +0x22 yaw target
 *   (12-bit angles, 0x1000 = 360 degrees), +0x2A/+0x30 reference (look-at)
 *   offset Y and its target (negative is up). The area's follow function,
 *   which runs right after the step, turns +0x1A toward +0x22, eases the rest,
 *   then builds the view from them.
 *
 * Right stick: orbit only. X turns the view (right = right) at a speed that
 * follows the deflection, up to 180 degrees per second; Y tilts it, up = look
 * up (lower camera), unless "invert vertical" is on, up to 90 degrees per
 * second. The tilt changes nothing else. A 15 % radial dead zone, a 1.5 power
 * response curve and a short ramp on the speed keep moves fine and smooth.
 * After release the camera stays where it was left.
 *
 * Tilt range 0xE4 (20 degrees down) to 0x3A0 (82). The game's GTE projection
 * distance H is 500 for a 240-line screen, so the top screen edge looks 13.5
 * degrees above the view axis; at 20 degrees it still looks 6.5 degrees below
 * the horizon. At 82 degrees view and look-at point stay 167 units apart at
 * the town distance, so camera-relative movement keeps its heading.
 *
 * L2/R2: zoom. L2 moves the camera in, R2 out, while held (exponential: about
 * 1.3 s from far to near, with the same short ramp as the stick, so a tap is
 * a small step); the distance holds on release. The plugin reads L2/R2 from
 * the player's own pad words, the ones the game's step reads. It registers
 * no pad transform: at this framework pin a transform, even one that passes
 * the pad through, makes the runtime present a plain digital pad in place of
 * the DualShock in digital mode, which stops the game's controller set-up
 * exchange. Analog trigger values have no other source, so the zoom speed
 * does not follow the trigger. Range: from the near limit to 1.5 times the
 * town distance.
 *   Near limit 280: the game drops a model's polygons that come too close to
 *   the camera; at 20 degrees Musashi is whole at 270 and loses his body at
 *   240 (vanilla build, record written). Closer than the town distance the
 *   look-at rises, up to 60 units at the near limit (60 * u^2, u the share of
 *   the way from town distance to near limit), so a close camera frames him
 *   over the shoulder rather than at his feet.
 *   Far limit 1.5x (1800 in the village) draws cleanly from 30 degrees up; at
 *   20 degrees that far out the camera leaves the square and the part-list
 *   renderer's per-object draw distance leaves black beyond it.
 *
 * The game's own L2/R2 camera step is suppressed in these places while the
 * package is on: the wrap clears L2/R2 in the player's held and pressed pad
 * words (0x80126B58 +0xAA/+0xAC) for the duration of the step and puts them
 * back after, so every other reader of the pad sees them unchanged (a scan of
 * the ten town overlays and the resident blob found no other L2/R2 reader).
 *
 * Persistence. The camera record in guest memory is the truth; what the
 * plugin keeps on the host is only a finer copy of what it last wrote there.
 * Yaw, pitch, distance and look-at are kept while the record holds what the
 * plugin last wrote, also across a pause (a gap only restarts the motion).
 * After a savestate load a yaw at rest between the game's eight directions
 * is the stick's and is kept too.
 * When the record differs (an area set-up or a scene wrote the camera), and
 * after every savestate load (the host copy is dropped then), the plugin
 * starts again from the record: if the record's look-at matches what the
 * zoom formula would give for its distance against the town values of the
 * overlay (0x4B0 and 0; SC04_015 0x3B6 and -0x50, its own step address), it
 * is a zoom of the plugin's and is kept; otherwise the record is the game's
 * own camera and becomes the base.
 *
 * The right stick is local input, and the plugin's own state is host-side.
 * In the guest it writes the camera record, and the two pad words for the
 * length of the step. With no local input (no device; netplay and rollback,
 * where the framework gives centred sticks) the wrap runs the game's step
 * untouched, L2/R2 included.
 */
#include "mod_plugins.h"
#include "cpu_state.h"
#include "func_override.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define CAM_DISTANCE_TARGET 0x14u
#define CAM_PITCH 0x18u
#define CAM_YAW 0x1Au
#define CAM_PITCH_TARGET 0x20u
#define CAM_YAW_TARGET 0x22u
#define CAM_REF_Y 0x2Au
#define CAM_REF_Y_TARGET 0x30u

#define PLAYER_PAD_HELD 0x80126C02u    /* player actor 0x80126B58 + 0xAA */
#define PLAYER_PAD_PRESSED 0x80126C04u /* player actor 0x80126B58 + 0xAC */
#define PAD_L2 0x0001u
#define PAD_R2 0x0002u

#define ANGLE_ONE 4096.0
#define STEP_YAW 0x200 /* one direction step: 45 degrees */
#define PITCH_MIN 0xE4
#define PITCH_MAX 0x3A0

#define NEAR_MIN 280.0  /* below this the near plane cuts Musashi */
#define FAR_FACTOR 1.5  /* times the town distance */
#define LIFT_MAX 60.0   /* look-at raised this much at the near limit */
#define ZOOM_SPEED 1.4  /* ln(distance) per second while L2 or R2 is held */
#define TOWN_DISTANCE 0x4B0
#define SC04_015_STEP 0x8017DBECu
#define SC04_015_DISTANCE 0x3B6
#define SC04_015_REF (-0x50)
#define NONE INT32_MIN

#define DEAD_ZONE 0.15
#define CURVE 1.5
#define YAW_SPEED (ANGLE_ONE / 2.0)   /* 180 degrees per second */
#define PITCH_SPEED (ANGLE_ONE / 4.0) /* 90 degrees per second */
#define RAMP_UP_S 0.10
#define RAMP_DOWN_S 0.06
#define VBLANK_HZ 59.94
#define RESET_GAP 30u     /* vblanks without a step call: restart the motion */

/* The step function's first four words (the override's residency guard). */
static const uint32_t k_guard[4] = {
    0x27BDFFC8u, /* addiu sp,sp,-0x38 */
    0xAFB1001Cu, /* sw s1,0x1c(sp) */
    0x00808821u, /* move s1,a0 */
    0xAFB5002Cu, /* sw s5,0x2c(sp) */
};

/* More of the same function, checked before the wrap acts. */
static const struct {
    uint32_t offset, word;
} k_body[] = {
    {0x18u, 0x3C108012u},  /* lui s0,0x8012 (player actor, high) */
    {0x1Cu, 0x26106B58u},  /* addiu s0,s0,0x6b58 (player actor, low) */
    {0x34u, 0x0C0521FDu},  /* jal 0x801487F4 (pad held) */
    {0x40u, 0x0C052200u},  /* jal 0x80148800 (pad pressed) */
    {0x48u, 0x2403005Bu},  /* li v1,0x5b (turn speed) */
    {0x60u, 0x24100555u},  /* li s0,0x555 (step limit) */
    {0x114u, 0xA6220022u}, /* sh v0,0x22(s1) (yaw target) */
};

typedef struct {
    int live;           /* the step has run since the last reset */
    uint32_t cam;       /* camera record of the last call */
    uint32_t last_vb;   /* vblank count at the last call */
    int engaged;        /* the stick owns the yaw */
    double yaw;         /* stick yaw, 0..4096 */
    uint16_t yaw_written;
    double yaw_rate;    /* angle units per second, ramped */
    double pitch_rate;
    double pitch;       /* stick pitch (fractional) */
    int pitch_written;  /* last pitch target written, -1 = none */
    double zoom_rate;   /* ln(distance) per second, ramped */
    double dist;        /* zoom distance (fractional) */
    double dist_base;   /* the town distance */
    int ref_base;       /* the town look-at offset Y */
    int32_t dist_written; /* last distance target written, NONE = none */
    int32_t ref_written;  /* last look-at offset written, NONE = none */
} BfmCamState;

static BfmCamState s_cam;
static volatile uint32_t s_vblanks = 1;
static int s_invert_y;

static void bfm_camera_vblank(void) { s_vblanks++; }

static void bfm_camera_reset(void) {
    memset(&s_cam, 0, sizeof s_cam);
    s_cam.pitch_written = -1;
    s_cam.dist_written = NONE;
    s_cam.ref_written = NONE;
}

/* After a gap (a pause, a menu) only the motion starts again; what the
 * plugin wrote stays valid while the record still holds it. The stick keeps
 * the yaw it set: if it let go, the game's step would ease the yaw back to
 * the nearest 45-degree direction. A yaw the game writes itself still hands
 * the camera back (bfm_camera_step). */
static void bfm_camera_restart_motion(void) {
    s_cam.yaw_rate = 0.0;
    s_cam.pitch_rate = 0.0;
    s_cam.zoom_rate = 0.0;
}

/* After a reset (a savestate load, another camera record) the record is the
 * truth. A yaw at rest (yaw = yaw target) between the game's own directions
 * can only be the stick's, because the game's targets are (index + 1) *
 * 0x200: the stick keeps it, or the game's step would ease it back to that
 * direction. */
static void bfm_camera_adopt_yaw(uint32_t cam, uint32_t dirp) {
    const uint16_t yaw = psx_mod_read_half(cam + CAM_YAW) & 0xFFFu;
    const uint16_t target = psx_mod_read_half(cam + CAM_YAW_TARGET) & 0xFFFu;
    const uint16_t game = (uint16_t)(((psx_mod_read_byte(dirp) + 1u) & 7u) * STEP_YAW);
    if (yaw != target || yaw == game) return;
    s_cam.engaged = 1;
    s_cam.yaw = (double)yaw;
    s_cam.yaw_written = yaw;
}

static int bfm_camera_body_ok(uint32_t site) {
    for (unsigned i = 0; i < sizeof k_body / sizeof k_body[0]; ++i)
        if (psx_mod_read_word(site + k_body[i].offset) != k_body[i].word) return 0;
    return 1;
}

/* Stick byte (0..255, centre 128) pair to a deflection with a radial dead
 * zone and the response curve; each component in -1..1. */
static void bfm_camera_deflection(uint8_t sx, uint8_t sy, double* out_x, double* out_y) {
    double x = ((double)sx - 128.0) / 127.0;
    double y = ((double)sy - 128.0) / 127.0;
    if (x > 1.0) x = 1.0;
    if (x < -1.0) x = -1.0;
    if (y > 1.0) y = 1.0;
    if (y < -1.0) y = -1.0;
    const double m = sqrt(x * x + y * y);
    *out_x = *out_y = 0.0;
    if (m <= DEAD_ZONE) return;
    const double n = ((m > 1.0 ? 1.0 : m) - DEAD_ZONE) / (1.0 - DEAD_ZONE);
    const double scale = pow(n, CURVE) / m;
    *out_x = x * scale;
    *out_y = y * scale;
}

static double bfm_camera_ramp(double rate, double target, double dt) {
    const double tau = fabs(target) > fabs(rate) ? RAMP_UP_S : RAMP_DOWN_S;
    const double k = 1.0 - exp(-dt / tau);
    const double next = rate + (target - rate) * k;
    return fabs(next) < 1.0e-3 * (fabs(rate) + 1.0) && target == 0.0 ? 0.0 : next;
}

static uint16_t bfm_wrap_angle(double a) {
    long v = lround(a);
    return (uint16_t)(v & 0xFFF);
}

static void bfm_camera_yaw(uint32_t cam, uint32_t dirp, double x, double dt) {
    BfmCamState* s = &s_cam;
    s->yaw_rate = bfm_camera_ramp(s->yaw_rate, x * YAW_SPEED, dt);
    if (fabs(s->yaw_rate) < 1.0 && x == 0.0) s->yaw_rate = 0.0;
    if (!s->engaged) {
        if (x == 0.0) {
            s->yaw_rate = 0.0;
            return;
        }
        s->engaged = 1;
        s->yaw = (double)(psx_mod_read_half(cam + CAM_YAW) & 0xFFF);
    }
    s->yaw = fmod(s->yaw + s->yaw_rate * dt, ANGLE_ONE);
    if (s->yaw < 0.0) s->yaw += ANGLE_ONE;
    const uint16_t yaw = bfm_wrap_angle(s->yaw);
    psx_mod_write_half(cam + CAM_YAW, yaw);
    psx_mod_write_half(cam + CAM_YAW_TARGET, yaw);
    s->yaw_written = yaw;
    /* Direction index of the nearest step, for the game's own bookkeeping. */
    const long step = lround(s->yaw / STEP_YAW);
    psx_mod_write_byte(dirp, (uint8_t)((step - 1) & 7));
    psx_mod_counter_add("bfm.camera.yaw", 1);
}

/* Tilt only: the stick changes the pitch and nothing else. */
static void bfm_camera_pitch(uint32_t cam, double y, double dt) {
    BfmCamState* s = &s_cam;
    const int target = (int16_t)psx_mod_read_half(cam + CAM_PITCH_TARGET);
    if (target != s->pitch_written) {
        /* First call, lost state, or the game wrote: start from the record. */
        s->pitch = (double)target;
        s->pitch_written = -1;
    }
    /* Stick up is y < 0. A lower pitch lowers the camera, so the view looks
     * up: not inverted, stick up lowers the pitch. */
    const double dir = s_invert_y ? -1.0 : 1.0;
    s->pitch_rate = bfm_camera_ramp(s->pitch_rate, y * dir * PITCH_SPEED, dt);
    if (fabs(s->pitch_rate) < 1.0 && y == 0.0) s->pitch_rate = 0.0;
    if (s->pitch_rate == 0.0) return;
    const double lo = s->pitch < PITCH_MIN ? s->pitch : PITCH_MIN;
    const double hi = s->pitch > PITCH_MAX ? s->pitch : PITCH_MAX;
    double p = s->pitch + s->pitch_rate * dt;
    if (p < lo) p = lo;
    if (p > hi) p = hi;
    s->pitch = p;
    const int pitch = (int)lround(p);
    psx_mod_write_half(cam + CAM_PITCH_TARGET, (uint16_t)pitch);
    psx_mod_write_half(cam + CAM_PITCH, (uint16_t)pitch);
    s->pitch_written = pitch;
    psx_mod_counter_add("bfm.camera.pitch", 1);
}

static double bfm_camera_near(double base) { return base < NEAR_MIN ? base : NEAR_MIN; }

/* Look-at lift for a distance: 0 at and beyond the town distance, LIFT_MAX
 * at the near limit, growing with the square of the way in. */
static int bfm_camera_lift(double dist, double base) {
    const double near = bfm_camera_near(base);
    if (base <= near || dist >= base) return 0;
    double u = (base - dist) / (base - near);
    if (u > 1.0) u = 1.0;
    return (int)lround(LIFT_MAX * u * u);
}

/* Start again from the record (header comment, "Persistence"). */
static void bfm_camera_rebase_zoom(uint32_t site, int32_t dist, int ref) {
    BfmCamState* s = &s_cam;
    const double town = site == SC04_015_STEP ? SC04_015_DISTANCE : TOWN_DISTANCE;
    const int town_ref = site == SC04_015_STEP ? SC04_015_REF : 0;
    const double d = (double)dist;
    if (d >= bfm_camera_near(town) && d <= FAR_FACTOR * town &&
        ref == town_ref - bfm_camera_lift(d, town)) {
        s->dist_base = town;
        s->ref_base = town_ref;
    } else {
        s->dist_base = d;
        s->ref_base = ref;
    }
    s->dist = d;
    s->dist_written = NONE;
    s->ref_written = NONE;
}

/* Zoom: z is -1 (in, L2), 0 or 1 (out, R2). */
static void bfm_camera_zoom(uint32_t cam, uint32_t site, double z, double dt) {
    BfmCamState* s = &s_cam;
    const int32_t dist = (int32_t)psx_mod_read_word(cam + CAM_DISTANCE_TARGET);
    const int ref = (int16_t)psx_mod_read_half(cam + CAM_REF_Y_TARGET);
    if (dist != s->dist_written || ref != s->ref_written)
        bfm_camera_rebase_zoom(site, dist, ref);
    s->zoom_rate = bfm_camera_ramp(s->zoom_rate, z * ZOOM_SPEED, dt);
    if (fabs(s->zoom_rate) < 1.0e-3 && z == 0.0) s->zoom_rate = 0.0;
    if (s->zoom_rate == 0.0 || s->dist_base <= 0.0) return;
    const double near = bfm_camera_near(s->dist_base);
    const double far = FAR_FACTOR * s->dist_base;
    double d = s->dist * exp(s->zoom_rate * dt);
    if (d < near) d = near;
    if (d > far) d = far;
    s->dist = d;
    const int32_t di = (int32_t)lround(d);
    const int r = s->ref_base - bfm_camera_lift((double)di, s->dist_base);
    psx_mod_write_word(cam + CAM_DISTANCE_TARGET, (uint32_t)di);
    psx_mod_write_half(cam + CAM_REF_Y_TARGET, (uint16_t)r);
    psx_mod_write_half(cam + CAM_REF_Y, (uint16_t)r);
    s->dist_written = di;
    s->ref_written = r;
    psx_mod_counter_add("bfm.camera.zoom", 1);
}

/* The step itself, with L2/R2 hidden from it (header comment). */
static void bfm_camera_run_step_without_l2r2(CPUState* cpu, uint16_t* held_out) {
    const uint16_t held = psx_mod_read_half(PLAYER_PAD_HELD);
    const uint16_t pressed = psx_mod_read_half(PLAYER_PAD_PRESSED);
    *held_out = held;
    const uint16_t mask = (uint16_t)~(PAD_L2 | PAD_R2);
    if ((held | pressed) & (PAD_L2 | PAD_R2)) {
        psx_mod_write_half(PLAYER_PAD_HELD, held & mask);
        psx_mod_write_half(PLAYER_PAD_PRESSED, pressed & mask);
        func_override_call_original(cpu);
        psx_mod_write_half(PLAYER_PAD_HELD, held);
        psx_mod_write_half(PLAYER_PAD_PRESSED, pressed);
        psx_mod_counter_add("bfm.camera.l2r2_hidden", 1);
    } else {
        func_override_call_original(cpu);
    }
}

static int bfm_camera_step(CPUState* cpu, uint32_t site) {
    if (!bfm_camera_body_ok(site)) {
        psx_mod_counter_add("bfm.camera.body_mismatch", 1);
        return 0;
    }
    const uint32_t cam = cpu->gpr[4];
    const uint32_t dirp = cpu->gpr[5];
    BfmCamState* s = &s_cam;

    const uint32_t now = s_vblanks;
    const uint32_t gap = now - s->last_vb;
    if (!s->live || cam != s->cam) {
        bfm_camera_reset();
        s->live = 1;
        s->cam = cam;
        bfm_camera_adopt_yaw(cam, dirp);
    } else if (gap > RESET_GAP) {
        bfm_camera_restart_motion();
    }
    s->last_vb = now;
    const double dt = (double)(gap == 0 ? 1u : gap > 4u ? 4u : gap) / VBLANK_HZ;

    /* A write to the yaw that is not ours (a scene, an area set-up) hands
     * the camera back to the game. */
    if (s->engaged && (psx_mod_read_half(cam + CAM_YAW) & 0xFFF) != s->yaw_written) {
        s->engaged = 0;
        s->yaw_rate = 0.0;
    }

    uint8_t sticks[4] = {0x80, 0x80, 0x80, 0x80};
    const int local = psx_mod_read_local_pad_sticks(0, sticks);
    if (!local) {
        /* No local input: the game's own step, with its L2/R2. */
        bfm_camera_restart_motion();
        s->engaged = 0;
        func_override_call_original(cpu);
        return 1;
    }
    uint16_t held = 0;
    bfm_camera_run_step_without_l2r2(cpu, &held);

    double x, y;
    bfm_camera_deflection(sticks[2], sticks[3], &x, &y);
    const double z = ((held & PAD_R2) ? 1.0 : 0.0) - ((held & PAD_L2) ? 1.0 : 0.0);
    bfm_camera_yaw(cam, dirp, x, dt);
    bfm_camera_pitch(cam, y, dt);
    bfm_camera_zoom(cam, site, z, dt);
    return 1;
}

#define BFM_CAMERA_SITE(name, address) \
    static int name(CPUState* cpu) { return bfm_camera_step(cpu, address); }
/* By overlay: ov_SC03_124; ov_SC04_015; ov_SC04_018 and ov_SC04_019;
 * ov_SC05_017; ov_SC03_001 (Grillin' Village); ov_SC04_020; ov_SC03_125;
 * ov_SC05_018; ov_SC03_002 (village approach). */
BFM_CAMERA_SITE(bfm_camera_site_0, 0x8017DBC4u)
BFM_CAMERA_SITE(bfm_camera_site_1, SC04_015_STEP)
BFM_CAMERA_SITE(bfm_camera_site_2, 0x8017E26Cu)
BFM_CAMERA_SITE(bfm_camera_site_3, 0x8017E284u)
BFM_CAMERA_SITE(bfm_camera_site_4, 0x8017EA58u)
BFM_CAMERA_SITE(bfm_camera_site_5, 0x8017EA7Cu)
BFM_CAMERA_SITE(bfm_camera_site_6, 0x8017EAA4u)
BFM_CAMERA_SITE(bfm_camera_site_7, 0x801800E0u)
BFM_CAMERA_SITE(bfm_camera_site_8, 0x80180AC0u)

static const struct {
    uint32_t address;
    PSXModFunctionOverrideFn fn;
} k_sites[] = {
    {0x8017DBC4u, bfm_camera_site_0}, {SC04_015_STEP, bfm_camera_site_1},
    {0x8017E26Cu, bfm_camera_site_2}, {0x8017E284u, bfm_camera_site_3},
    {0x8017EA58u, bfm_camera_site_4}, {0x8017EA7Cu, bfm_camera_site_5},
    {0x8017EAA4u, bfm_camera_site_6}, {0x801800E0u, bfm_camera_site_7},
    {0x80180AC0u, bfm_camera_site_8},
};

static void bfm_camera_read_options(void) {
    char invert[8] = "";
    (void)psx_mod_current_option_value("invert_vertical", invert, sizeof invert);
    s_invert_y = strcmp(invert, "true") == 0;
}

static void bfm_camera_activate(void) {
    bfm_camera_reset();
    bfm_camera_read_options();
    fprintf(stdout, "brave-fencer-musashi: right-stick camera, L2/R2 zoom (invert vertical: %s)\n",
            s_invert_y ? "yes" : "no");
}

static int bfm_camera_option_changed(const char* option_id, const char* value) {
    if (strcmp(option_id, "invert_vertical") != 0) return 0;
    s_invert_y = value && strcmp(value, "true") == 0;
    return 1;
}

PSX_MOD_CONSTRUCTOR(bfm_register_camera_plugin) {
    (void)psx_mod_register_activation_plugin("bfm.camera", bfm_camera_activate);
    (void)psx_mod_register_session_reset_plugin("bfm.camera", bfm_camera_reset);
    (void)psx_mod_register_savestate_plugin("bfm.camera", bfm_camera_reset);
    (void)psx_mod_register_vblank_plugin("bfm.camera", bfm_camera_vblank);
    (void)psx_mod_register_option_changed_plugin("bfm.camera", bfm_camera_option_changed);
    unsigned failed = 0;
    for (unsigned i = 0; i < sizeof k_sites / sizeof k_sites[0]; ++i)
        if (!psx_mod_register_function_override("bfm.camera:step", k_sites[i].address,
                                                k_sites[i].fn, k_guard, 4, FO_CREDIT_SELF))
            ++failed;
    if (failed)
        fprintf(stderr, "brave-fencer-musashi: %u camera hooks not registered\n", failed);
}
