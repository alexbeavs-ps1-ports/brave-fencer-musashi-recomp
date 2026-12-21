/*
 * Brave Fencer Musashi widescreen (Hor+).
 *
 * psxrecomp keeps widescreen out of the generic Settings: a title opts in
 * through its own mod catalog. This plugin backs the default-off package
 * "brave-fencer-musashi.enhancement.widescreen" and selects the view before
 * the game window opens. With the package off nothing here runs and the
 * game keeps its original 4:3 picture.
 *
 * The rest of the widening is per-game config in game.toml [widescreen] and
 * the plugin pieces below: an entry hook on the object visibility test,
 * guarded instruction hooks on every area overlay's terrain screen-X rejects,
 * a wrap of the map-tile overlays' terrain footprint function, a VBlank pass
 * that docks the HUD, and a world-scene predicate that keeps a paused field
 * wide. Each is identity while the display aspect is 4:3: the live widescreen
 * margin is then 0.
 */
#include "mod_plugins.h"
#include "cpu_state.h"
#include "func_override.h"

#include <stdio.h>
#include <string.h>

/*
 * 0x80021174: the game's screen-window visibility test for an object (map
 * blocks, props, actors). a0 packs the object's half-window, X in the low
 * halfword and Y in the high one (0x7FFF7FFF = always visible); a1 points at
 * the object's reference point. The function projects the point (RTPS, the
 * projection centre is screen X 0) and returns 1 when -X < SX <= X and
 * -Y < SY <= Y. Its three callers (0x8001F180, 0x8001FE34, 0x8002232C) pass
 * the object's own window from obj+0x28 and skip the whole object on 0.
 *
 * On a wide view the visible screen reaches m native pixels further on each
 * side, so the X half-window grows by m. The Y half-window, the projection
 * and the game's own flag test stay as they are. m is 0 at 4:3.
 */
#define BFM_VISIBLE_TEST 0x80021174u
#define BFM_ALWAYS_VISIBLE 0x7FFF7FFFu

static void bfm_visible_test_entry(CPUState* cpu, uint32_t address) {
    (void)address;
    const int32_t margin = psx_mod_widescreen_x_margin();
    const uint32_t window = cpu->gpr[4];
    if (margin <= 0) return;
    if (window == BFM_ALWAYS_VISIBLE) {
        psx_mod_counter_add("bfm.widescreen.visible_test_always", 1);
        return;
    }
    const int32_t half_x = (int16_t)(window & 0xFFFFu);
    if (half_x <= 0) return;
    int32_t wide_x = half_x + margin;
    if (wide_x > 0x7FFF) wide_x = 0x7FFF;
    cpu->gpr[4] = (window & 0xFFFF0000u) | (uint32_t)wide_x;
    psx_mod_counter_add("bfm.widescreen.visible_test_widened", 1);
}

/*
 * The terrain footprint (map-tile overlays, not in the main EXE; in the
 * Chapter 1 forest 0x8017C294, called by the renderer 0x8017C974): the
 * terrain renderer asks it for the ground footprint of the
 * view. a0 points at the view's screen rectangle, signed halfwords
 * {x, y, w, h} = {-160, -120, 320, 240} at 0x801DA9A0; the function casts
 * the four corners onto the ground and returns the footprint's world
 * rectangle, and the renderer walks only the map cells inside it. A wide
 * view needs the footprint of the wide screen.
 *
 * The override wraps the original: it widens x and w by m pixels per side,
 * runs the original function, and puts the game's values back before it
 * returns, so no guest state changes outside the call (snapshots wait until
 * the override has returned). The residency guard declines the call when
 * another overlay holds other code at this address.
 */
/* The same function sits at one of six addresses, by overlay family (map-tile
 * overlays only; the other terrain renderers walk every map part and need no
 * footprint). At each address only these overlays hold this prologue: ov_SC01_077
 * and ov_SC03_030 at 0x8017C294; SC01_080, SC02_004, SC03_007, SC03_012,
 * SC03_023, SC07_010 at 0x8017BEBC; SC02_000, SC02_003 at 0x8017CE58; SC02_005
 * at 0x8017C8B0; SC03_003, SC03_126, SC04_021, SC05_019 at 0x8017C014; SC03_028
 * at 0x8017D8B8. */
static const uint32_t k_footprints[6] = {
    0x8017C294u, 0x8017BEBCu, 0x8017CE58u, 0x8017C8B0u, 0x8017C014u, 0x8017D8B8u,
};
static const uint32_t k_footprint_words[3] = {
    0x27BDFEC8u, /* addiu sp,sp,-0x138 */
    0xAFBE0130u, /* sw fp,0x130(sp) */
    0x00C0F021u, /* move fp,a2 */
};

static int bfm_footprint_wrap(CPUState* cpu) {
    const int32_t margin = psx_mod_widescreen_x_margin();
    if (margin <= 0) return 0;
    const uint32_t rect = cpu->gpr[4];
    const uint16_t x = psx_mod_read_half(rect);
    const uint16_t w = psx_mod_read_half(rect + 4u);
    const int32_t sx = (int16_t)x, sw = (int16_t)w;
    if (sw <= 0 || sx != -(sw / 2)) return 0;
    int32_t wide_w = sw + 2 * margin;
    if (wide_w > 0x7FFE) wide_w = 0x7FFE;
    psx_mod_write_half(rect, (uint16_t)(int16_t)(-(wide_w / 2)));
    psx_mod_write_half(rect + 4u, (uint16_t)wide_w);
    func_override_call_original(cpu);
    psx_mod_write_half(rect, x);
    psx_mod_write_half(rect + 4u, w);
    psx_mod_counter_add("bfm.widescreen.footprint_widened", 1);
    return 1;
}

/*
 * The field HUD (HP/BP gauge and digits bottom left; money, Fusion, day and
 * the portrait bottom right) is persistent GPU packets in two fixed slot
 * arrays in main RAM, one per display buffer: 80 slots of 0x14 bytes from
 * 0x800A4F48 and from 0x800A5588 (rects 0x60/0x64 and 8x8 sprites 0x74;
 * screen X is centred on 0, the 4:3 picture spans -160..160). Story scenes
 * park the HUD 55 pixels down and outwards, just past the 4:3 edges, which a
 * wide view would show. Each VBlank the plugin marks every HUD rect/sprite in
 * those arrays as left-edge HUD (X < 0) or right-edge HUD (X >= 0); the
 * native-wide compositor then moves it by the live reveal to the wide
 * picture's edge. The HUD keeps its shape and docks to the wide corners, and
 * a parked HUD stays past the edge at every aspect. The tags change no guest
 * state and are inert at 4:3.
 */
#define BFM_HUD_SLOT_SIZE 0x14u
#define BFM_HUD_SLOTS 80u
static const uint32_t k_hud_arrays[2] = {0x800A4F48u, 0x800A5588u};

static void bfm_tag_hud(void) {
    if (psx_mod_widescreen_view_x_margin() <= 0) return;
    for (unsigned a = 0; a < 2; ++a) {
        for (uint32_t i = 0; i < BFM_HUD_SLOTS; ++i) {
            const uint32_t packet = k_hud_arrays[a] + i * BFM_HUD_SLOT_SIZE;
            const uint32_t words = psx_mod_read_word(packet) >> 24;
            const uint32_t op = psx_mod_read_word(packet + 4u) >> 24;
            if (words < 3u || words > 4u || op < 0x60u || op > 0x7Fu) continue;
            const int32_t x = (int16_t)psx_mod_read_half(packet + 8u);
            if (x < -1024 || x > 1023) continue;
            psx_mod_tag_hud_primitive(packet, x < 0 ? -1 : 1);
        }
    }
}

/*
 * Terrain screen-X rejects in the area overlays. Every area overlay's terrain
 * renderer (map-tile, part-list and light variants; 140 of the 218 code
 * binaries) projects a block's or polygon's corners and drops it when its
 * rightmost X is left of the screen (slti ...,-0xA0) or its leftmost X is right
 * of it (slti ...,0xA1). The overlays share one load slot, so one address holds
 * different code in different areas: an address-only site would also change
 * unrelated compares (slti v0,v1,8 and the like) in other areas. Each hook is
 * therefore keyed by its full instruction word (the runtime checks it against
 * the registration and live RAM), and a consumer hook also checks the slti word
 * before it.
 *
 * slti rt==rs (rt = rs < imm): before it runs, rs moves by the margin toward
 * the screen (+m for the left bound, -m for the right one); the slti then
 * overwrites it, so nothing else sees the change.
 * slti rt!=rs, consumed by the next branch: before the branch, rt becomes
 * rs < imm - m (left) or rs < imm + m (right).
 */
typedef struct {
    uint32_t hook, hook_word, slti, slti_word;
} BfmCullSite;
#include "bfm_widescreen_cull_sites.h"

static const BfmCullSite* bfm_cull_site(uint32_t hook, uint32_t word) {
    uint32_t lo = 0, hi = BFM_CULL_SITE_COUNT;
    while (lo < hi) {
        const uint32_t mid = (lo + hi) / 2u;
        const BfmCullSite* s = &k_cull_sites[mid];
        if (s->hook < hook || (s->hook == hook && s->hook_word < word)) lo = mid + 1u;
        else hi = mid;
    }
    if (lo < BFM_CULL_SITE_COUNT && k_cull_sites[lo].hook == hook &&
        k_cull_sites[lo].hook_word == word) return &k_cull_sites[lo];
    return NULL;
}

static void bfm_cull_hook(CPUState* cpu, uint32_t address) {
    const int32_t margin = psx_mod_widescreen_x_margin();
    if (margin <= 0) return;
    const BfmCullSite* s = bfm_cull_site(address, psx_mod_read_word(address));
    if (!s) return;
    const uint32_t rs = (s->slti_word >> 21) & 31u, rt = (s->slti_word >> 16) & 31u;
    const int32_t imm = (int16_t)(s->slti_word & 0xFFFFu);
    if (s->hook == s->slti) {
        if (rs != rt || rs == 0) return;
        cpu->gpr[rs] = (uint32_t)((int32_t)cpu->gpr[rs] + (imm < 0 ? margin : -margin));
    } else {
        if (s->hook != s->slti + 4u || rt == 0 ||
            psx_mod_read_word(s->slti) != s->slti_word) return;
        const int32_t bound = imm < 0 ? imm - margin : imm + margin;
        cpu->gpr[rt] = (int32_t)cpu->gpr[rs] < bound ? 1u : 0u;
    }
    psx_mod_counter_add("bfm.widescreen.cull_widened", 1);
}

/*
 * Pause. Opening a field menu (CONFIG on START, the item menus) sets the
 * active-menu byte 0x800B9A13 and freezes the frame: the game re-links the
 * previous frame's ordering table each frame and draws the menu over it, with
 * no GTE projection. The GTE classifier then calls the frame 2D and presents
 * it 4:3. While the game is in the field (game mode 0x800B99DE = 11) with a
 * menu open, the frozen world is the one the player just saw, so the frame
 * stays wide; the menu keeps its native proportions in the middle.
 */
#define BFM_GAME_MODE 0x800B99DEu
#define BFM_GAME_MODE_FIELD 11u
#define BFM_ACTIVE_MENU 0x800B9A13u

static int bfm_paused_field(void) {
    return psx_mod_read_half(BFM_GAME_MODE) == BFM_GAME_MODE_FIELD &&
           psx_mod_read_byte(BFM_ACTIVE_MENU) != 0;
}

static void bfm_widescreen_activate(void) {
    char aspect[16] = "";
    (void)psx_mod_current_option_value("aspect", aspect, sizeof aspect);

    if (strcmp(aspect, "fit") == 0) {
        /* Fit to window: follow every resize from 4:3 with no upper limit.
         * The adaptive aspect replaces the fixed one once the window
         * exists, so no fixed aspect is set here. */
        (void)psx_mod_set_adaptive_display_aspect(0, 0);
    } else {
        (void)psx_mod_set_fixed_display_aspect(16, 9);
    }
    psx_mod_set_world_scene_predicate(bfm_paused_field);
    fprintf(stdout, "brave-fencer-musashi: widescreen %s\n",
            aspect[0] ? aspect : "16:9");
}

PSX_MOD_CONSTRUCTOR(bfm_register_widescreen_plugin) {
    (void)psx_mod_register_activation_plugin("bfm.widescreen",
                                             bfm_widescreen_activate);
    (void)psx_mod_register_function_entry_plugin(
        "bfm.widescreen", BFM_VISIBLE_TEST, bfm_visible_test_entry);
    (void)psx_mod_register_vblank_plugin("bfm.widescreen", bfm_tag_hud);
    for (unsigned i = 0; i < sizeof k_footprints / sizeof k_footprints[0]; ++i)
        (void)psx_mod_register_function_override(
            "bfm.widescreen:footprint", k_footprints[i], bfm_footprint_wrap,
            k_footprint_words, 3, FO_CREDIT_SELF);
    /* One registration per address and plugin id: the second word at an
     * address goes under the package's second plugin id. */
    unsigned failed = 0;
    for (uint32_t i = 0; i < BFM_CULL_SITE_COUNT; ++i) {
        const BfmCullSite* s = &k_cull_sites[i];
        const int alt = i > 0 && k_cull_sites[i - 1].hook == s->hook;
        if (!psx_mod_register_instruction_plugin(alt ? "bfm.widescreen.alt" : "bfm.widescreen",
                                                 s->hook, s->hook_word, bfm_cull_hook))
            ++failed;
    }
    if (failed)
        fprintf(stderr, "brave-fencer-musashi: %u cull hooks not registered\n", failed);
}
