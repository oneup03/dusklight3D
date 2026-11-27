#include "dusk/stereo.h"

#include "dusk/logging.h"
#include "dusk/settings.h"

#include "JSystem/J2DGraph/J2DOrthoGraph.h"
#include "SSystem/SComponent/c_counter.h"
#include "d/d_com_inf_game.h"
#include "d/d_msg_object.h"
#include "d/actor/d_a_alink.h"
#include "d/actor/d_a_player.h"
#include "f_op/f_op_camera_mng.h"
#include "m_Do/m_Do_graphic.h"
#include "m_Do/m_Do_mtx.h"
#include "mtx.h"

#include <aurora/gfx.hpp>
#include <dolphin/gx/GXAurora.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <utility>
#include <vector>

namespace dusk::stereo {

namespace {

constexpr int kMaxCameras = 1; // TP uses a single camera slot (mCameraInfo[1]).

struct SavedCameraState {
    bool valid;
    f32 projM02;          // projMtx[0][2]
    f32 viewM03;          // viewMtx[0][3] (camera X translation in view space)
    f32 viewNoTransM03;   // viewMtxNoTrans[0][3] (defensively saved)
    Mtx invViewMtx;       // full save: derived from viewMtx, must restore exactly
    Mtx44 projViewMtx;    // full save: derived from projMtx * viewMtx
    cXyz lookatEye;       // world-space camera position
    cXyz lookatCenter;    // world-space camera target
};

SavedCameraState s_saved[kMaxCameras]{};

// Tracks which eye the painter most recently pushed. Used by
// refraction_skew_correction_x.
AuroraEye s_current_eye = AURORA_EYE_LEFT;

// True only between push_eye_offset and pop_eye_offset. s_current_eye alone
// cannot answer "is this the first eye?", because it keeps whatever the last
// push set and the eye loop is only part of the frame -- the actor and bg draw
// phases run BEFORE it, with s_current_eye still reading RIGHT from the
// previous frame. Code there runs exactly once per frame and so must always be
// allowed to advance its state.
bool s_in_eye_loop = false;

// True only between push_single_pass and pop_single_pass. Deliberately a
// separate flag from s_in_eye_loop: the single-pass painter runs once, so every
// "is this the first / is there another eye" question must answer as it does
// outside the loop, while every per-eye helper must answer 0.
bool s_single_pass = false;

// What push_single_pass tagged, for pop_single_pass to undo. Kept apart from
// s_saved so center_camera_eye keeps falling through to the live (= centre)
// camera in single-pass.
struct SinglePassSavedCamera {
    bool valid;
    f32 projM02;
};
SinglePassSavedCamera s_single_pass_saved[kMaxCameras]{};

// The separation / convergence the tag encodes this frame -- what Aurora turns
// into the world shift (a = separation, b = -separation * convergence).
// stereo_shift_for_world_pos derives from these rather than re-reading the
// settings, so an anchored 2D element agrees with the world by construction;
// 0 separation means "not tagged", i.e. no world shift either.
f32 s_single_pass_separation = 0.0f;
f32 s_single_pass_convergence = 0.0f;

// Null-safe wrapper for dMsgObject_isTalkNowCheck(). The inline ultimately
// derefs dMsgObject_c::mpRenProc, which is NULL between scenes (set by
// _delete before dComIfGp_setMsgObjectClass(NULL)) and during the brief
// window inside dMsgObject_Create between setMsgObjectClass(obj) and
// obj->_create() that allocates mpRenProc. Production call sites (timer /
// meter / NPC actors) only run after the msg object is fully constructed,
// but stereo queries run from the camera/draw paths which are alive on
// title-screen and scene-transition frames where mMsgObjectClass is NULL.
bool is_text_box_active() {
    if (dComIfGp_getMsgObjectClass() == nullptr) {
        return false;
    }
    return dMsgObject_isTalkNowCheck();
}

// Smoothed close-up convergence multiplier (0..1). closeup_scale_tick() snaps
// this down instantly when the close-up predicate becomes true (so comfort
// kicks in immediately when you draw a bow or open a textbox) and eases it
// back up toward 1.0 with an exponential roll-off when the predicate releases.
// Read by effective_convergence().
//
// Under the OLD world-unit parameterization this scaled the stored separation
// AND the convergence together -- which, once expanded, left the projection
// shear completely unchanged (the two occurrences of the scale cancelled) and
// only shrank the view-space eye baseline. In other words it was ALWAYS a
// convergence pull-in wearing a separation's clothes. Clip space makes that
// explicit: separation is left alone and this multiplies convergence only,
// which reproduces the old on-screen disparity frame-for-frame (both forms are
// exactly linear in this scale) while finally saying what it does.
f32 s_smoothed_closeup_scale = 1.0f;

// Exit roll-off time constant. ~1.5s gives a slow, unhurried expansion so
// the screen plane doesn't jump back out the instant a textbox closes or a
// weapon is stowed. Combined with the per-frame dt (~1/60s) via
// kAssumedFrameDt below.
//
// Deliberately an exponential ease on the scale, i.e. on CONVERGENCE, and not
// the reciprocal-convergence ease the depth-buffer-driven auto-convergence
// literature calls for. That advice exists because a control loop solving
// conv_target = z_near * (1 + 2*target/separation) has a target that itself
// races toward zero as an object approaches, and a plain lerp on convergence
// then lunges over the last stretch. This is not that: it is a two-state
// comfort predicate with a FIXED endpoint, and in clip space the visible
// disparity d = separation * (convergence/z - 1) is exactly LINEAR in
// convergence -- so an exponential ease here is an exponential ease on the
// quantity the eye actually tracks. Smoothing 1/convergence instead would
// crawl at first and lunge at the end, which is the failure that advice is
// trying to prevent.
constexpr f32 kCloseupExitTimeConstSec = 1.5f;
constexpr f32 kAssumedFrameDt = 1.0f / 60.0f;

// ---------------------------------------------------------------------------
// One-time legacy-config conversion constants.
//
// These calibrate the exact algebraic conversion from the old
// eye-separation-in-world-units form to clip space:
//
//     shear_old = (sep_wu / 2) * projMtx[0][0] / convergence
//               = sep_wu / (2 * convergence * tan_half_h)
//     shear_new = separation
//  => separation = sep_wu / (2 * conv_wu * tan_half_h_ref)
//
// so the conversion needs the tan(half HORIZONTAL FoV) the old sliders were
// tuned at. C_MTXPerspective takes a VERTICAL fovy plus an aspect and builds
// m[0][0] = cot(fovy/2)/aspect, so tan_half_h = tan(fovy/2) * aspect and both
// halves of that need an anchor.
//
// 60 degrees is TP's de-facto default gameplay Fovy -- not a named engine
// constant (FoV is set per camera-style / per-scene throughout d_camera.cpp)
// but by far the most common fallback (initial camera state, most dialogue and
// idle camera resets, most event-camera defaults). 16:9 is the aspect this
// widescreen port is tuned and played at; the live aspect varies with the
// window, which is precisely one of the hidden dependencies clip space removes
// (an ultrawide window used to silently weaken the 3D effect).
// ---------------------------------------------------------------------------
constexpr f32 kLegacyReferenceFovDeg = 60.0f;
constexpr f32 kLegacyReferenceAspect = 16.0f / 9.0f;
constexpr f32 kDegToRad = 0.017453292519943295f;

// ---------------------------------------------------------------------------
// Auto-convergence (depth-buffer-driven).
//
// Goal: keep the NEAREST significant on-screen object's pop-out under a comfort
// budget without the player chasing the convergence slider, and without the
// background silently flattening when the pull-in engages.
//
// That last clause is free here and is the reason this is worth building now
// rather than under the old parameterization. In world-unit separation,
// pulling convergence toward the player also grew every FAR object's disparity
// (background disparity was sep/conv), so the background visibly popped exactly
// when near-object protection kicked in -- the fix was to co-scale separation
// by conv_target/conv_manual and hand the caller a `depth_scale` to apply. In
// clip space, background disparity IS `separation` and convergence does not
// touch it, so there is nothing to lock: no co-scaling, no depth_scale, and the
// loop reduces to a single closed form.
//
// Depth comes from Aurora's existing depth-peek snapshot (the same rate-limited
// GPU->CPU readback GXPeekZ uses, which TP already drives from d_drawlist's
// occlusion checks): a CPU-side grid at the logical GC framebuffer size, valued
// in GX Z24 with 0 at the near plane and 0x00FFFFFF at the far plane. It is
// captured on the frame's LAST render pass, which is safe here only because
// J2D draws with depth writes disabled (J2DGrafContext's
// GXSetZMode(GX_FALSE, GX_LEQUAL, GX_FALSE)) -- so the grid holds the 3D scene
// and never the HUD. If 2D drawing ever starts writing depth, this loop starts
// seeing the HUD at the near plane and will slam convergence to its floor.
// ---------------------------------------------------------------------------

// Region of interest: the middle 85% x 90% of the frame. Trimming the border
// excludes HUD-hugging edge geometry and the slivers of near wall/floor that
// clip the frame edge when the camera is tight to a surface -- neither is what
// the player is looking at, and both would otherwise dominate a "nearest"
// query.
constexpr f32 kAutoConvRoiX0 = 0.075f;
constexpr f32 kAutoConvRoiX1 = 0.925f;
constexpr f32 kAutoConvRoiY0 = 0.05f;
constexpr f32 kAutoConvRoiY1 = 0.95f;

// Block-min grid over that ROI. 48x32 blocks of roughly 11x12 source texels
// each; the reduction reads every texel in the ROI (~220k) once per LANDED
// snapshot, which the generation check below limits to <=30Hz.
constexpr u32 kAutoConvCols = 48;
constexpr u32 kAutoConvRows = 32;

// Index into the sorted block minima taken as "nearest". Deliberately a low
// PERCENTILE and not a literal min: one stray texel (a particle, a muzzle
// flash, a sliver of geometry) would otherwise read as "an object is 2cm away"
// and slam convergence to the floor. At 1536 blocks this is index 30, so a real
// object has to cover roughly 2% of the ROI to move the estimate -- i.e. "the
// nearest object that actually covers pixels".
constexpr u32 kAutoConvPercentileIndex = (kAutoConvCols * kAutoConvRows) / 50;

// Temporal median window over the raw per-snapshot estimate. A second,
// independent outlier filter in TIME rather than space: it catches the
// single-snapshot spikes the spatial percentile alone won't (a projectile
// crossing the camera, one frame of a loading/teleport transition).
constexpr int kAutoConvMedianWindow = 5;

// Asymmetric EMA rates on the median. Perceptually these are not
// interchangeable: something suddenly getting closer must pull convergence in
// QUICKLY (that is the entire comfort case), while something receding should
// relax SLOWLY, or convergence chases every small recession and the whole
// scene reads as swimmy.
constexpr f32 kAutoConvEmaNear = 0.20f;
constexpr f32 kAutoConvEmaFar = 0.05f;

// RELATIVE deadband on that EMA, not an absolute-unit one: a fixed threshold in
// world units is simultaneously too twitchy up close and too sluggish at range.
constexpr f32 kAutoConvDeadband = 0.005f;

// Rates on the 1/convergence smoother. Same asymmetry argument as the EMA
// rates above, one stage further down the loop -- see the note at the smoothing
// site -- but a much wider ratio, because this is the stage the viewer actually
// watches: cut in, ease out.
//
// Not user-tunable. These are a property of what reads as comfortable rather
// than a preference, and exposing them meant one slider silently driving BOTH
// directions, which is not a thing anyone can tune by feel. Large steps don't
// depend on the pull-in rate anyway -- kAutoConvCutRatio snaps those outright.
constexpr f32 kAutoConvPullInRate = 0.14f;
constexpr f32 kAutoConvReleaseRate = 0.04f;

// --- camera-cut detection ---------------------------------------------------
// Fires when a raw sample reads this many times NEARER than the smoothed
// estimate. Expressed as a ratio rather than as |z - ema| / ema, because that
// relative difference is 1 - z/ema on approach and so can never exceed 1 no
// matter how close the object gets: any threshold at or above 1 built on it
// would fire only for recession, the one direction with nothing to protect
// against.
constexpr f32 kAutoConvCutRatio = 2.5f;

// Consecutive raw samples past that ratio before a cut is declared. A near
// statistic sensitive enough to be useful will legitimately halve when an
// object enters one patch, so one sample is not a cut -- but snapshots land at
// <=30Hz and the readback already trails the GPU, so every confirmation is real
// time spent at the wrong convergence. Two rejects a single-snapshot spike
// without adding a visible stall.
constexpr int kAutoConvCutFrames = 2;

// Snap target: median of the last few RAW samples. Not the full median window,
// which at the moment a cut is confirmed still holds mostly pre-cut values and
// would carry the jump only part of the way; not a single raw sample either,
// which would put the whole shot at the mercy of one frame.
constexpr int kAutoConvCutMedianWindow = 3;

// Absolute floor on the auto pull-in, in world units, combined with a
// near-plane-derived one. One convergence slider step.
constexpr f32 kAutoConvMinConvergence = 25.0f;
constexpr f32 kAutoConvNearPlaneMultiple = 2.0f;

// Scratch grid for the block-min reduction. Sized once; never reallocated.
std::vector<u32> s_autoconv_grid;

// Raw per-snapshot nearest-depth estimates, for the temporal median.
std::array<f32, kAutoConvMedianWindow> s_autoconv_history{};
int s_autoconv_history_count = 0;
int s_autoconv_history_pos = 0;

// Smoothed nearest-object depth in world units. <= 0 means "no estimate yet".
f32 s_autoconv_z_ema = 0.0f;

// Consecutive raw samples that have cleared kAutoConvCutRatio on approach.
int s_autoconv_cut_run = 0;

// Smoothed 1/convergence. See auto_convergence_tick for why the smoothing runs
// in reciprocal space HERE but not in closeup_scale_tick.
f32 s_autoconv_inv_convergence = 0.0f;

// Convergence the loop is currently publishing, and whether it has anything
// worth publishing. When false the whole feature is transparent and
// effective_convergence() falls through to the manual/close-up value.
f32 s_autoconv_convergence = 0.0f;
bool s_autoconv_engaged = false;

// Generation of the last depth snapshot actually reduced, so a frame that sees
// no new data does no work.
uint64_t s_autoconv_generation = 0;

// Sticky diagnostic: set when the loop wanted depth but the snapshot machinery
// never produced any. Surfaced in the ImGui overlay so "auto-convergence does
// nothing" is distinguishable from "auto-convergence has nothing to do".
bool s_autoconv_depth_available = false;

AuroraStereoMode current_mode() {
    return static_cast<AuroraStereoMode>(static_cast<int>(getSettings().game.stereoMode.getValue()));
}

bool should_reduce_separation_for_closeups();

// The user's manual convergence after the predicate-driven close-up pull-in.
// This is the CEILING both automatic adjustments respect: the close-up scale
// never exceeds 1.0 and auto-convergence never targets above this, so between
// them the screen plane only ever moves CLOSER than what the user asked for.
// That keeps both features reading as protection rather than "the slider
// doesn't work".
f32 closeup_convergence() {
    return getSettings().game.stereoConvergence.getValue() * s_smoothed_closeup_scale;
}

// The convergence the rest of the pipeline should use this frame. Cheap: the
// depth-driven loop resolves once per frame in auto_convergence_tick() and
// parks its answer, so every call site inside a frame agrees by construction
// and the reduction can't accidentally run per-actor.
//
// Centralized so push_eye_offset, current_eye_offset_x and
// screen_parallax_x_for_world_pos agree.
f32 effective_convergence() {
    if (s_autoconv_engaged) {
        return s_autoconv_convergence;
    }
    return closeup_convergence();
}

// GX Z24 -> view-space distance in world units.
//
// Aurora normalizes both its forward and reversed-Z configurations to the same
// Z24 convention (0 near, 0x00FFFFFF far), and that normalized value is exactly
// the forward device depth t, which relates to distance by
//     t = [F/(F-n)] * (1 - n/depth)   =>   depth = n*F / (F - t*(F-n))
// for a C_MTXPerspective-built projection. Note this is a hyperbola: t is
// tightly packed near the camera, which is precisely where this loop needs
// resolution, so a 24-bit depth value is far more than enough here.
f32 z24_to_view_depth(u32 z24, f32 nearZ, f32 farZ) {
    const f32 t = static_cast<f32>(z24) * (1.0f / 16777215.0f);
    const f32 denom = farZ - t * (farZ - nearZ);
    if (denom <= 0.0001f) {
        return farZ;
    }
    return nearZ * farZ / denom;
}

// Median of the most recent `count` raw nearest-depth samples. s_autoconv_-
// history_pos points at the NEXT write slot, so the newest sample is behind it.
f32 recent_raw_median(int count) {
    count = std::min(count, s_autoconv_history_count);
    if (count <= 0) {
        return 0.0f;
    }
    std::array<f32, kAutoConvMedianWindow> recent{};
    for (int i = 0; i < count; ++i) {
        const int idx =
            (s_autoconv_history_pos - 1 - i + 2 * kAutoConvMedianWindow) % kAutoConvMedianWindow;
        recent[i] = s_autoconv_history[idx];
    }
    std::sort(recent.begin(), recent.begin() + count);
    return recent[count / 2];
}

void auto_convergence_reset() {
    s_autoconv_history_count = 0;
    s_autoconv_history_pos = 0;
    s_autoconv_z_ema = 0.0f;
    s_autoconv_cut_run = 0;
    s_autoconv_inv_convergence = 0.0f;
    s_autoconv_convergence = 0.0f;
    s_autoconv_engaged = false;
    s_autoconv_generation = 0;
    s_autoconv_depth_available = false;
}

// Live tan(half horizontal FoV), read straight off the projection matrix
// rather than recomputed from fovy + aspect. C_MTXPerspective sets
// m[0][0] = cot(fovy/2) / aspect, which is exactly 1 / tan_half_h, so this
// tracks whatever the engine actually built -- including any per-scene aspect
// or FoV handling we don't model. Returns 0 if the projection is degenerate or
// there is no camera.
f32 current_tan_half_h() {
    const camera_process_class* camera = dComIfGp_getCamera(0);
    if (camera == nullptr) {
        return 0.0f;
    }
    const f32 p00 = camera->view.projMtx[0][0];
    if (p00 <= 0.0001f) {
        return 0.0f;
    }
    return 1.0f / p00;
}

// True when something close to the camera dominates the frame and full
// stereo depth would be uncomfortable: first-person aim modes (bow,
// slingshot, clawshot, dominion rod, hookshot) and any open dialog/message
// box. We use the same pull-in for both since both want the same "bring the
// screen plane to the near subject" treatment.
//
// Whole-frame approach: J3D's deferred render uses cached pointers to the
// camera matrix, so flipping matrices mid-frame for a single actor has no
// effect on what actually ends up on-screen. The scale must be set before
// push_eye_offset for the eye loop.
bool should_reduce_separation_for_closeups() {
    // Predicates kept narrow + safe (avoiding the msg-object internals that
    // deref nullable jmessage_tReference / jmessage_tRenderingProcessor
    // pointers between messages):
    //  - dMsgObject_isTalkNowCheck: the universal "any text box is currently
    //    showing" check (msg-object status != 1 = idle). Catches NPC dialog,
    //    Midna whispers, narrator strings like the "it's a monster!" reaction
    //    when wolf Link enters town -- none of which set mItemInfo.mMesgStatus,
    //    so dComIfGp_getMesgStatus() returns 0 for them (the field is never
    //    written anywhere in the codebase).
    //  - isPauseFlag: pause menu / inventory / map / collection.
    //  - mSight.getDrawFlg + checkBowAnime: any aim mode (FP bow/slingshot/
    //    clawshot/dominion rod, plus third-person boomerang/whistle target-
    //    lock). User wants ALL of these to use the close-up pull-in.
    //  - Talk / item-get / treasure procs catch the *full* close-up sequences
    //    -- the item-get animation runs for ~2s before the text box appears,
    //    and Midna-by-Z runs through PROC_TALK before the message screen does.
    //    Using the proc enum gets the whole arc, not just the text-box.
    if (is_text_box_active() || dComIfGp_isPauseFlag()) {
        return true;
    }
    daPy_py_c* player = dComIfGp_getLinkPlayer();
    if (player == nullptr) {
        return false;
    }
    daAlink_c* alink = static_cast<daAlink_c*>(player);
    // mSight.getDrawFlg covers bow/slingshot/clawshot/hookshot FP aim AND
    // the dominion-rod over-the-shoulder aim. We keep them all under the
    // close-up pull-in per the user's preference.
    if (alink->mSight.getDrawFlg() || alink->checkBowAnime()) {
        return true;
    }
    switch (alink->mProcID) {
    case daAlink_c::PROC_TALK:                 // NPC + Midna-by-Z
    case daAlink_c::PROC_GET_ITEM:             // bug / heart piece / etc pickup
    case daAlink_c::PROC_LOOK_UP_TO_GET_ITEM:  // sky-held item pickup
    case daAlink_c::PROC_OPEN_TREASURE:        // chest opening
    // Horse-call leaf: picking it up (one-shot anim) and sustained blow
    // (held-button loop) both zoom on Link's hands/face.
    case daAlink_c::PROC_GRASS_WHISTLE_GET:
    case daAlink_c::PROC_GRASS_WHISTLE_WAIT:
    // Wolf howling: free howl (target / enemy alert) and Howling Stone
    // scripted demo (note-matching minigame) both frame on Link's head.
    case daAlink_c::PROC_WOLF_HOWL:
    case daAlink_c::PROC_WOLF_HOWL_DEMO:
    // NOTE: PROC_WOLF_SERVICE_WAIT (0xEE) was previously listed here on the
    // belief it was a "wolf analogue to PROC_TALK" for scripted-scene camera
    // lead-ins. That was wrong: its only real entry point (procWolfWait's
    // idle countdown, d_a_alink_wolf.inc) is wolf's ORDINARY stand-still
    // idle state -- the timer is quartered for wolf, so it fires after only
    // ~3s of no input. Including it here collapsed the stereo depth every
    // time you idled as wolf (user-reported "3D snaps ~3s after I stop
    // moving"). The genuine wolf scripted scenes it was meant to catch run
    // through PROC_TALK (already handled) or open a text box (caught by
    // is_text_box_active()), so dropping this case loses no real close-up
    // framing. Do NOT re-add it.
    // FP clawshot/hookshot stays in SUBJECT throughout the aim + chain-
    // extension phases. mSight is on during aim (caught above) but flips
    // off when the chain is firing; PROC_HOOKSHOT_SUBJECT keeps closeup
    // active for that brief firing phase too. Third-person clawshot (Z-
    // target lock-on) starts in PROC_HOOKSHOT_MOVE without ever passing
    // through SUBJECT, so it correctly stays at full stereo depth.
    case daAlink_c::PROC_HOOKSHOT_SUBJECT:
        return true;
    default:
        return false;
    }
}

f32 closeup_scale_target() {
    // Auto-convergence supersedes the predicate pull-in rather than stacking
    // with it. Both answer the same question -- "something close to the camera
    // needs the screen plane brought in" -- but on different evidence and
    // different timescales: this one snaps in the frame a predicate fires and
    // eases out over kCloseupExitTimeConstSec, while the loop runs a depth EMA
    // into a reciprocal smoother. With both live, convergence had two
    // independent drivers and they visibly bounded against each other as a text
    // box opened and closed, which is the failure mode two smoothers on one
    // visible quantity always produce however smooth each is alone.
    //
    // The loop doesn't need the help: a dialog box or a first-person aim pose
    // IS near geometry filling the ROI, so the depth statistic already sees it
    // -- and it sees it at the actual distance rather than at a fixed fraction
    // of the manual convergence. So when the loop is on, leave the ceiling
    // where the user put it and let the loop do the whole job. When it's off,
    // this is the only driver and keeps its old behaviour exactly.
    if (getSettings().game.stereoAutoConvergence.getValue()) {
        return 1.0f;
    }
    if (should_reduce_separation_for_closeups()) {
        return getSettings().game.stereoFpSeparationScale.getValue();
    }
    return 1.0f;
}

} // namespace

bool is_close_up_focus_active() {
    return should_reduce_separation_for_closeups();
}

f32 current_separation() {
    if (current_mode() == AURORA_STEREO_OFF) {
        return 0.0f;
    }
    const f32 separation = getSettings().game.stereoSeparation.getValue();
    return (separation > 0.0f) ? separation : 0.0f;
}

f32 current_eye_offset_x() {
    // Single-pass never translates the view: both eyes share the centre
    // camera, and the eye offset exists only as the convergence term of the
    // stereo shift Aurora applies after the fact.
    if (s_single_pass) {
        return 0.0f;
    }
    const f32 separation = current_separation();
    if (separation <= 0.0f) {
        return 0.0f;
    }
    const f32 convergence = effective_convergence();
    if (convergence <= 0.0001f) {
        return 0.0f;
    }
    const f32 tanHalfH = current_tan_half_h();
    if (tanHalfH <= 0.0f) {
        return 0.0f;
    }
    // Derived (see the clip-space note at the top of stereo.h): half of the
    // total eye baseline 2 * separation * tan_half_h * convergence. Moves with
    // FoV and with the close-up convergence pull-in -- never cache this.
    const f32 sign = (s_current_eye == AURORA_EYE_LEFT) ? -1.0f : 1.0f;
    return sign * separation * tanHalfH * convergence;
}

f32 current_projection_shear_x() {
    // The single-pass camera projection carries the RIGHT eye's shear, but as
    // a tag Aurora strips before rendering both eyes; a consumer copying it
    // into a texgen would bake one eye's correction into a draw both replay.
    if (s_single_pass) {
        return 0.0f;
    }
    const f32 separation = current_separation();
    if (separation <= 0.0f) {
        return 0.0f;
    }
    // Must match push_eye_offset's projShift term exactly. Convergence and FoV
    // both drop out: the shear IS the knob.
    const f32 sign = (s_current_eye == AURORA_EYE_LEFT) ? -1.0f : 1.0f;
    return -sign * separation;
}

bool active() {
    return current_mode() != AURORA_STEREO_OFF;
}

bool is_first_eye_of_frame() {
    // Outside the eye loop there is no second eye to be distinct from, so the
    // answer is yes -- that code path runs once per frame either way. The same
    // holds inside a single-pass painter run: it is the frame's only one.
    return !active() || s_single_pass || !s_in_eye_loop || s_current_eye == AURORA_EYE_LEFT;
}

bool is_last_eye_of_frame() {
    // Mirror image of is_first_eye_of_frame. Single-pass is both first and
    // last; aurora_get_active_eye() can't answer this there, since it reads
    // LEFT for the whole of a replay frame.
    return !active() || s_single_pass || !s_in_eye_loop || s_current_eye == AURORA_EYE_RIGHT;
}

bool in_eye_loop() {
    // s_in_eye_loop is only ever set by push_eye_offset, so this is false in
    // single-pass by construction. See the header for why that is the answer.
    return s_in_eye_loop;
}

bool single_pass() {
    return s_single_pass;
}

bool should_advance_draw_state() {
    // Same predicate as is_first_eye_of_frame, kept separate because the intent
    // differs: that one asks "which eye is this?", this one states the policy
    // "per-frame state advances on exactly one eye". See the header note.
    return is_first_eye_of_frame();
}

void migrate_legacy_config() {
    auto& separation = getSettings().game.stereoSeparation;
    auto& legacy = getSettings().game.stereoEyeSeparation;
    auto& convergence = getSettings().game.stereoConvergence;

    // Fire only when the new key is absent from the saved profile while the old
    // one is present. Both conditions matter: the first keeps an already-
    // converted profile untouched, the second keeps a fresh install on the new
    // default instead of round-tripping it through a conversion.
    if (separation.getLayer() != config::ConfigVarLayer::Default ||
        legacy.getLayer() == config::ConfigVarLayer::Default) {
        return;
    }

    const f32 legacySeparationWu = legacy.getValue();
    const f32 convergenceWu = convergence.getValue();
    if (legacySeparationWu <= 0.0f || convergenceWu <= 0.0001f) {
        return;
    }

    // separation = sep_wu / (2 * conv_wu * tan_half_h_ref). Exact, not
    // approximate: it reproduces the user's existing image pixel-for-pixel at
    // their saved convergence and reference FoV.
    const f32 tanHalfHRef =
        std::tan(kLegacyReferenceFovDeg * kDegToRad * 0.5f) * kLegacyReferenceAspect;
    const f32 converted = legacySeparationWu / (2.0f * convergenceWu * tanHalfHRef);
    const f32 clamped = std::clamp(converted, 0.0f, 0.15f);

    separation.setValue(clamped);
    DuskLog.info(
        "Stereo: converted legacy eye separation {:.1f} world units @ convergence {:.1f} to "
        "clip-space separation {:.4f} ({:.1f}% of screen width at infinity)",
        legacySeparationWu, convergenceWu, clamped, clamped * 100.0f);

    // The HUD-depth slider's sign convention flipped at the same time (positive
    // now means BEHIND the screen plane, so the comfortable setting is a
    // positive number instead of a negative one). Negating here preserves the
    // user's existing HUD placement exactly rather than mirroring it.
    //
    // Safe to piggyback on this gate: it fires only for a profile that predates
    // the clip-space migration, which is definitionally a profile written under
    // the old HUD convention too. A profile saved in the narrow window between
    // the two changes keeps its old sign and has to be re-picked by hand -- not
    // worth a second version key to catch.
    auto& hudDepth = getSettings().game.stereoHudDepth;
    if (hudDepth.getLayer() != config::ConfigVarLayer::Default && hudDepth.getValue() != 0.0f) {
        const f32 flipped = -hudDepth.getValue();
        hudDepth.setValue(flipped);
        DuskLog.info("Stereo: flipped legacy HUD depth {:.0f} to {:.0f} for the reversed sign "
                     "convention (positive is now behind the screen plane)",
            -flipped, flipped);
    }
}

void apply_config_from_settings() {
    // stereoHudDepth slider value -20..20 maps to UV-space horizontal parallax
    // -0.02..0.02 (i.e. up to 2% of screen width). Positive = HUD pops in
    // front of the screen plane.
    const f32 hudDepthUv = getSettings().game.stereoHudDepth.getValue() * 0.001f;

    // Aurora's GX-layer texgen corrections (the Ordon river's PTTEXMTX[0]
    // reflection fix in command_processor.cpp) consume eyeSeparation as a
    // WORLD-UNIT eye baseline, matching the camera translate push_eye_offset
    // performs. Under clip space that baseline is derived rather than stored,
    // so it must be recomputed from the live FoV and the live close-up-scaled
    // convergence every frame -- which is why cAPIGph_Painter calls this once
    // per frame and not just on UI changes.
    const f32 separation = current_separation();
    const f32 convergence = effective_convergence();
    const f32 tanHalfH = current_tan_half_h();
    const f32 eyeBaseline = 2.0f * separation * tanHalfH * convergence;

    // Ghost / crosstalk reduction is a stereo-only correction: forced to its
    // exact no-ops when the mode is Off so the mono present path stays
    // bit-identical (same contract as refractionAmplitudeScale).
    const bool stereoOn = current_mode() != AURORA_STEREO_OFF;
    const f32 ghostContrast =
        stereoOn ? std::clamp(getSettings().game.stereoGhostContrast.getValue(), 0.5f, 1.0f) : 1.0f;
    const f32 ghostBlackFloor =
        stereoOn ? std::clamp(getSettings().game.stereoGhostBlackFloor.getValue(), 0.0f, 0.25f)
                 : 0.0f;

    const AuroraStereoConfig cfg{
        .mode = current_mode(),
        .eyeSeparation = eyeBaseline,
        .convergence = convergence,
        .hudDepth = hudDepthUv,
        .refractionAmplitudeScale = std::clamp(
            getSettings().game.stereoRefractionScale.getValue(), 0.0f, 1.0f),
        .ghostContrast = ghostContrast,
        .ghostBlackFloor = ghostBlackFloor,
        // Display settings rather than part of the compose pass, so they are
        // NOT forced to no-ops with the levers above: aurora only reads them
        // while weaving, and only a live LeiaSR weaver can apply them anyway.
        // Clamped to the UI's ranges so a hand-edited profile can't push the
        // panel somewhere the tuner can't bring it back from.
        .srCrosstalkMode = static_cast<AuroraSrCrosstalkMode>(
            getSettings().game.stereoSrCrosstalkMode.getValue()),
        .srCrosstalkStrength =
            std::clamp(getSettings().game.stereoSrCrosstalkStrength.getValue(), 0.0f, 3.0f),
        .srWeaveContrast =
            std::clamp(getSettings().game.stereoSrWeaveContrast.getValue(), 0.5f, 1.0f),
        // Aurora latches this at the NEXT frame boundary (and only with a mode
        // other than Off), so it takes effect one frame late. The game side
        // follows the latch -- cAPIGph_Painter picks its path from
        // aurora_stereo_single_pass_active(), not from this setting -- so the
        // two never disagree about which kind of frame is being recorded.
        .singlePass = getSettings().game.stereoSinglePass.getValue(),
    };
    aurora_set_stereo_config(&cfg);
}

cXyz center_camera_eye(int camera_index) {
    if (camera_index >= 0 && camera_index < kMaxCameras && s_saved[camera_index].valid) {
        return s_saved[camera_index].lookatEye;
    }
    const camera_process_class* camera = dComIfGp_getCamera(camera_index);
    if (camera == nullptr) {
        return cXyz(0.0f, 0.0f, 0.0f);
    }
    return camera->view.lookat.eye;
}

void push_eye_offset(AuroraEye eye) {
    s_current_eye = eye;
    s_in_eye_loop = true;
    const f32 separation = current_separation();
    if (separation <= 0.0f) {
        return;
    }
    const f32 convergence = effective_convergence();
    if (convergence <= 0.0001f) {
        return;
    }
    const f32 sign = (eye == AURORA_EYE_LEFT) ? -1.0f : 1.0f;

    for (int i = 0; i < kMaxCameras; ++i) {
        camera_process_class* camera = dComIfGp_getCamera(i);
        if (camera == nullptr) {
            s_saved[i].valid = false;
            continue;
        }
        auto& view = camera->view;

        // tan(half horizontal FoV) from the live projection. Guard on
        // separation (above) and on this rather than on projMtx[0][0]
        // directly -- a zero separation is the "user turned 3D depth off"
        // case and must short-circuit before anything divides.
        const f32 p00 = view.projMtx[0][0];
        if (p00 <= 0.0001f) {
            s_saved[i].valid = false;
            continue;
        }
        const f32 tanHalfH = 1.0f / p00;

        // Derived view-space eye offset. Unlike the old parameterization this
        // is NOT a stored setting -- it tracks FoV and convergence so that
        // zero parallax stays at `convergence` while `separation` (and hence
        // background disparity) is held fixed.
        const f32 eyeOffsetX = sign * separation * tanHalfH * convergence;

        // Save originals so pop_eye_offset can restore exactly. We snapshot the
        // full invViewMtx and projViewMtx because they're recomputed below and a
        // bit-exact restore matters for any downstream consumer (water/reflection
        // sampling, audio camera, terrain checks, etc).
        s_saved[i].projM02 = view.projMtx[0][2];
        s_saved[i].viewM03 = view.viewMtx[0][3];
        s_saved[i].viewNoTransM03 = view.viewMtxNoTrans[0][3];
        MTXCopy(view.invViewMtx, s_saved[i].invViewMtx);
        MTXCopy(view.projViewMtx, s_saved[i].projViewMtx);
        s_saved[i].lookatEye = view.lookat.eye;
        s_saved[i].lookatCenter = view.lookat.center;
        s_saved[i].valid = true;

        // Camera's world-space "right" axis. The view matrix's first row maps
        // world -> view X, so (viewMtx[0][0..2]) is exactly the camera's right
        // axis expressed in world coords. Computed before we touch viewMtx so
        // it reflects the unshifted camera orientation.
        const f32 rightX = view.viewMtx[0][0];
        const f32 rightY = view.viewMtx[0][1];
        const f32 rightZ = view.viewMtx[0][2];

        // (1) Translate the camera laterally in view space. The view matrix
        //     maps world -> view; subtracting eyeOffsetX from view[0][3] moves
        //     all world points by -eyeOffsetX in view X, which is equivalent
        //     to the camera moving by +eyeOffsetX in its own X axis. This is
        //     what gives depth-correct parallax: closer objects shift more in
        //     screen space than farther ones.
        view.viewMtx[0][3] -= eyeOffsetX;
        // viewMtxNoTrans is rotation-only (used for skybox etc) and stays at
        // zero translation -- skybox tracks rotation but never translates.

        // (2) Shear the projection. Under the clip-space parameterization the
        //     shear IS the separation knob: it carries no FoV term and no
        //     convergence term, and is what fixes total background disparity
        //     at `separation` * screen width regardless of what the camera or
        //     the convergence slider do.
        //
        //     Equivalently (and this is what makes it interchangeable with the
        //     old form): -eyeOffsetX * projMtx[0][0] / convergence, with
        //     eyeOffsetX as derived above, collapses to exactly -sign *
        //     separation because tan_half_h * projMtx[0][0] == 1 and the
        //     convergence factors cancel.
        //
        //     SIGN: LEFT eye gets +separation, RIGHT gets -separation. This is
        //     the PROJECTION SHEAR convention and is independent of the
        //     screen-space compositor convention used by
        //     screen_parallax_x_for_world_pos / hud_ortho_shift_x, which comes
        //     out the other way round. It also matches 3Dmigoto, which stores
        //     the left eye's separation negated in its params texture (a cheap
        //     external cross-check). Verify by putting an object nearer than
        //     convergence on screen: it must show CROSSED disparity.
        const f32 projShift = -sign * separation;
        view.projMtx[0][2] += projShift;

        // (3) Refresh derived matrices. Several effects -- water/reflection
        //     sampling, indirect texture coord generation, terrain checks --
        //     read view.invViewMtx or view.projViewMtx instead of viewMtx,
        //     so they'd otherwise sample the unshifted camera and decouple
        //     from the geometry's depth parallax.
        cMtx_inverse(view.viewMtx, view.invViewMtx);
        cMtx_concatProjView(view.projMtx, view.viewMtx, view.projViewMtx);

        // (4) Shift the world-space camera position and target along the
        //     camera's right axis. Water reflections, env lighting and audio
        //     read view.lookat.eye / .center directly to build mirrored
        //     cameras or position-relative effects -- if they see the
        //     unshifted camera the reflection's eye is decoupled from the
        //     geometry's eye, producing the "split in opposite directions"
        //     artifact on reflective surfaces.
        view.lookat.eye.x += eyeOffsetX * rightX;
        view.lookat.eye.y += eyeOffsetX * rightY;
        view.lookat.eye.z += eyeOffsetX * rightZ;
        view.lookat.center.x += eyeOffsetX * rightX;
        view.lookat.center.y += eyeOffsetX * rightY;
        view.lookat.center.z += eyeOffsetX * rightZ;
    }
}

void push_single_pass() {
    s_single_pass = true;
    // Leave the eye state reading RIGHT, exactly as the two-pass loop leaves it
    // after its last eye. In a replay frame the right eye is still the one the
    // frame ends on -- Aurora takes the depth snapshot auto-convergence reads
    // from the RIGHT eye's depth buffer, as in two-pass -- and anything reading
    // s_current_eye outside the painter (between frames, in the actor draw
    // phase) then sees the same value whichever path the last frame took.
    // Nothing inside the bracket may key off it: every per-eye helper returns
    // early on s_single_pass instead.
    s_current_eye = AURORA_EYE_RIGHT;
    s_single_pass_separation = 0.0f;
    s_single_pass_convergence = 0.0f;
    for (auto& saved : s_single_pass_saved) {
        saved.valid = false;
    }

    // Same early-outs as push_eye_offset, and for the same reason: no tag
    // means Aurora sees a plain projection, applies no world shift, and both
    // eyes render identically -- which is what two-pass produces in exactly
    // these cases too.
    const f32 separation = current_separation();
    if (separation <= 0.0f) {
        return;
    }
    const f32 convergence = effective_convergence();
    if (convergence <= 0.0001f) {
        return;
    }

    bool tagged = false;
    for (int i = 0; i < kMaxCameras; ++i) {
        camera_process_class* camera = dComIfGp_getCamera(i);
        if (camera == nullptr) {
            continue;
        }
        auto& view = camera->view;
        if (view.projMtx[0][0] <= 0.0001f) {
            continue;
        }

        // Tag the projection with the RIGHT eye's shear, -sign * separation
        // with sign = +1 -- the very delta push_eye_offset(RIGHT) adds. A
        // perspective GXSetProjection whose [0][2] is non-zero is how Aurora
        // recognises the camera in a replay frame: it takes
        //     wScale = -[0][2] = separation,  offset = -wScale * convergence
        // (convergence from the config apply_config_from_settings pushed this
        // frame, i.e. this same effective_convergence()) and renders with the
        // term zeroed, giving each eye clip.x += eye * separation * (clip.w -
        // convergence) -- the two-pass translate + shear exactly.
        //
        // That is the ONLY camera state touched. viewMtx, invViewMtx,
        // projViewMtx and lookat stay at the centre camera on purpose: CPU-side
        // consumers (mDoLib_project, culling, reflections, audio) must see one
        // camera, because there is only one painter run to serve both eyes.
        // Note projViewMtx is deliberately NOT recomputed from the tagged
        // projMtx, so it does not carry the tag either.
        //
        // ASSUMES the untagged [0][2] is 0, which C_MTXPerspective guarantees
        // for every camera this port builds (setWideZoomProjection is a no-op
        // on PC). Aurora reads the whole term as the tag.
        s_single_pass_saved[i].projM02 = view.projMtx[0][2];
        s_single_pass_saved[i].valid = true;
        view.projMtx[0][2] += -separation;
        tagged = true;
    }

    if (tagged) {
        s_single_pass_separation = separation;
        s_single_pass_convergence = convergence;
    }
}

void pop_single_pass() {
    for (int i = 0; i < kMaxCameras; ++i) {
        if (!s_single_pass_saved[i].valid) {
            continue;
        }
        camera_process_class* camera = dComIfGp_getCamera(i);
        if (camera != nullptr) {
            camera->view.projMtx[0][2] = s_single_pass_saved[i].projM02;
        }
        s_single_pass_saved[i].valid = false;
    }
    s_single_pass_separation = 0.0f;
    s_single_pass_convergence = 0.0f;
    s_single_pass = false;
    // s_current_eye intentionally stays RIGHT -- see push_single_pass.
}

ScopedStereoShift::ScopedStereoShift(f32 offset) {
    if (!s_single_pass) {
        return;
    }
    GXGetStereoShift(&m_savedWScale, &m_savedOffset);
    // wScale 0: every element this is used for is 2D, drawn orthographically
    // (clip.w == 1), so the whole shift is the constant term.
    GXSetStereoShift(0.0f, offset);
    m_active = true;
}

ScopedStereoShift::~ScopedStereoShift() {
    if (m_active) {
        GXSetStereoShift(m_savedWScale, m_savedOffset);
    }
}

f32 refraction_skew_correction_x(f32 srt_z_view) {
    // One eye's skew baked into a particle both eyes replay would be wrong for
    // the other; per-eye texgen correction in single-pass is a renderer job.
    if (s_single_pass) {
        return 0.0f;
    }
    const f32 separation = current_separation();
    if (separation <= 0.0f) {
        return 0.0f;
    }
    const f32 tanHalfH = current_tan_half_h();
    if (tanHalfH <= 0.0f) {
        return 0.0f;
    }
    // -eyeOffsetX * srt_z_view / convergence with the derived eyeOffsetX; the
    // convergence factors cancel (see the header note). Deliberately computed
    // from separation directly rather than via current_eye_offset_x() so a
    // degenerate convergence can't zero this while the shear it compensates is
    // still being applied.
    const f32 sign = (s_current_eye == AURORA_EYE_LEFT) ? -1.0f : 1.0f;
    return -sign * separation * tanHalfH * srt_z_view;
}

namespace {

// hud_ortho_shift_x's math for an explicit eye, so hud_stereo_shift can ask it
// for the RIGHT eye in single-pass without the sign convention living in two
// places. eye_sign: -1 = left, +1 = right (matches current_eye_offset_x).
f32 hud_ortho_shift_x_for_eye(f32 eye_sign) {
    if (!active()) {
        return 0.0f;
    }
    const f32 hudDepth = getSettings().game.stereoHudDepth.getValue();
    if (hudDepth == 0.0f) {
        return 0.0f;
    }
    const f32 viewport_width = mDoGph_gInf_c::getWidthF();
    // 1 slider unit = 0.1% of viewport width per eye. Increasing the ortho's
    // left bound shifts the rendered content LEFT on screen.
    //
    // The leading negation is the slider's sign convention, and it is the ONLY
    // place that convention lives: every consumer -- the two J2D setOrtho sites
    // and the world-anchored 2D elements that re-add this value to cancel it --
    // goes through this function, so they stay consistent by construction.
    // POSITIVE hudDepth now pushes the HUD BEHIND the screen plane (into the
    // screen), which is the direction people actually want, so the comfortable
    // setting is a positive number rather than a negative one.
    const f32 shift_pixels = hudDepth * 0.001f * viewport_width;
    return -eye_sign * shift_pixels;
}

} // namespace

f32 hud_ortho_shift_x() {
    // Single-pass shares the ortho bounds between the eyes; the HUD depth goes
    // through hud_stereo_shift there instead.
    if (s_single_pass) {
        return 0.0f;
    }
    // Eye sign: -1 = left, +1 = right (matches current_eye_offset_x convention).
    const f32 eye_sign = (s_current_eye == AURORA_EYE_RIGHT) ? 1.0f : -1.0f;
    return hud_ortho_shift_x_for_eye(eye_sign);
}

f32 hud_stereo_shift() {
    if (!s_single_pass) {
        return 0.0f;
    }
    // Derivation. C_MTXOrtho maps x to NDC as 2/(r-l) * x - (r+l)/(r-l), so
    // adding the same s to BOTH bounds (which is what the two-pass setOrtho
    // sites do with s = hud_ortho_shift_x()) leaves the scale alone and moves
    // every vertex by
    //     dNDC = -2 s / (r - l),
    // and at those sites r - l is the width argument, mDoGph_gInf_c::getWidthF()
    // -- the same width hud_ortho_shift_x scales by. For the right eye
    //     s_R = -(+1) * hudDepth * 0.001 * width
    //  => dNDC_R = +2 * hudDepth * 0.001,
    // independent of the width. The stereo shift moves the right eye by
    // +offset at clip.w == 1 (and the left by -offset), so offset = dNDC_R.
    //
    // Sign check: positive hudDepth must sit BEHIND the screen, i.e. uncrossed
    // disparity, i.e. the right eye's copy to the RIGHT of the left eye's --
    // +offset for the right eye, -offset for the left. Correct. Computed from
    // hud_ortho_shift_x's own math rather than restated, so the slider's sign
    // convention still lives in exactly one place.
    const f32 width = mDoGph_gInf_c::getWidthF();
    if (!(width > 0.0f)) {
        return 0.0f;
    }
    return -2.0f * hud_ortho_shift_x_for_eye(1.0f) / width;
}

void diag_log_2d_projection(const char* tag, const void* key) {
    if (!active()) {
        return;
    }
    auto* port = static_cast<J2DOrthoGraph*>(dComIfGp_getCurrentGrafPort());
    if (port == nullptr) {
        return;
    }
    // GXGetProjectionv reads Aurora's client-side cache, so it reflects every
    // GXSetProjection the game thread has issued so far, in order.
    f32 proj[7];
    GXGetProjectionv(proj);
    const bool ortho = proj[0] != 0.0f;
    const f32 actual = proj[2];
    const JGeometry::TBox2<f32>* box = port->getOrtho();
    const f32 l = box->i.x;
    const f32 r = box->f.x;
    const f32 expected = (r != l) ? -(r + l) / (r - l) : 0.0f;

    // Single-pass keeps the bounds unshifted and carries the HUD depth as a
    // stereo shift the port re-applies after its own projection load, so a
    // replaced projection shows up there (reset to 0) as well as in the x-term.
    const bool singlePass = s_single_pass;
    f32 shiftWScale = 0.0f;
    f32 shiftOffset = 0.0f;
    f32 expectedOffset = 0.0f;
    if (singlePass) {
        GXGetStereoShift(&shiftWScale, &shiftOffset);
        expectedOffset = port->getStereoShiftX();
    }

    struct Logged {
        bool ortho;
        int actual;
        int expected;
        int shiftWScale;
        int shiftOffset;
        int expectedOffset;
    };
    static std::map<std::pair<const void*, int>, Logged> s_last;
    const auto quantize = [](f32 v) { return static_cast<int>(std::lround(v * 10000.0f)); };
    const Logged now{ortho, quantize(actual), quantize(expected), quantize(shiftWScale),
        quantize(shiftOffset), quantize(expectedOffset)};
    // Eye key 2 = the single-pass run, so it never aliases a two-pass eye.
    const int eyeKey = singlePass ? 2 : static_cast<int>(s_current_eye);
    auto [it, inserted] = s_last.try_emplace({key, eyeKey}, now);
    if (!inserted && it->second.ortho == now.ortho && it->second.actual == now.actual &&
        it->second.expected == now.expected && it->second.shiftWScale == now.shiftWScale &&
        it->second.shiftOffset == now.shiftOffset &&
        it->second.expectedOffset == now.expectedOffset)
    {
        return;
    }
    it->second = now;
    const bool match = ortho && now.actual == now.expected &&
                       (!singlePass || (now.shiftWScale == 0 && now.shiftOffset == now.expectedOffset));
    if (singlePass) {
        DuskLog.warn("[stereo-diag] frame {} {} {} eye S: GX projection {} x-term {:.4f}, current "
                     "port expects {:.4f} (port left {:.1f}); stereo shift ({:.4f}, {:.4f}), port "
                     "expects (0, {:.4f}){}",
                     g_Counter.mCounter0, tag, key, ortho ? "ortho" : "PERSPECTIVE", actual,
                     expected, l, shiftWScale, shiftOffset, expectedOffset,
                     match ? "" : "  <-- MISMATCH");
        return;
    }
    DuskLog.warn("[stereo-diag] frame {} {} {} eye {}: GX projection {} x-term {:.4f}, current port "
                 "expects {:.4f} (port left {:.1f}, HUD shift {:.2f}px){}",
                 g_Counter.mCounter0, tag, key, s_current_eye == AURORA_EYE_RIGHT ? "R" : "L",
                 ortho ? "ortho" : "PERSPECTIVE", actual, expected, l, hud_ortho_shift_x(),
                 match ? "" : "  <-- MISMATCH");
}

f32 screen_parallax_x_for_world_pos(const cXyz& world_pos) {
    // Single-pass: the element's position is shared by both eyes, so nothing
    // per-eye may be baked into it. Its depth comes from drawing it under
    // ScopedStereoShift(stereo_shift_for_world_pos(pos)) instead.
    if (s_single_pass) {
        return 0.0f;
    }
    const f32 separation = current_separation();
    if (separation <= 0.0f) {
        return 0.0f;
    }
    const f32 convergence = effective_convergence();
    if (convergence <= 0.0001f) {
        return 0.0f;
    }
    const camera_process_class* camera = dComIfGp_getCamera(0);
    if (camera == nullptr) {
        return 0.0f;
    }
    const auto& view = camera->view;

    // View-space Z via row 2 of the view matrix. push_eye_offset only mutates
    // row 0 (X translation), so this is identical to the unshifted depth.
    const f32 z_view = view.viewMtx[2][0] * world_pos.x +
                       view.viewMtx[2][1] * world_pos.y +
                       view.viewMtx[2][2] * world_pos.z +
                       view.viewMtx[2][3];
    if (z_view > -0.001f) {
        return 0.0f; // behind / at camera plane
    }

    // Clip-space disparity. z_view is negative in front of the camera, so
    // (convergence / z_view + 1) is the negated (convergence/depth - 1) term
    // and the leading sign is already the compositor convention (opposite of
    // the projection shear's -- see the header note).
    const f32 sign = (s_current_eye == AURORA_EYE_LEFT) ? -1.0f : 1.0f;
    const f32 viewport_width = mDoGph_gInf_c::getWidthF();
    const f32 delta_ndc = sign * separation * (convergence / z_view + 1.0f);
    return delta_ndc * viewport_width * 0.5f;
}

f32 stereo_shift_for_world_pos(const cXyz& world_pos) {
    // Separation / convergence as TAGGED this frame, not re-read from the
    // settings: this has to equal what Aurora gives the world at this depth,
    // and an untagged frame (separation 0) has no world shift to match.
    if (!s_single_pass || s_single_pass_separation <= 0.0f) {
        return 0.0f;
    }
    const camera_process_class* camera = dComIfGp_getCamera(0);
    if (camera == nullptr) {
        return 0.0f;
    }
    const auto& view = camera->view;

    // Depth through the CENTRE view. In single-pass the view matrix is never
    // translated, so this is the centre view by construction -- and only row
    // 2 matters anyway, which no eye offset touches.
    const f32 z_view = view.viewMtx[2][0] * world_pos.x +
                       view.viewMtx[2][1] * world_pos.y +
                       view.viewMtx[2][2] * world_pos.z +
                       view.viewMtx[2][3];
    if (z_view > -0.001f) {
        return 0.0f; // behind / at camera plane: screen depth, as in two-pass
    }

    // What the world gets. The tag makes Aurora shift each vertex by
    //     eye * (wScale * clip.w + offset),  wScale = separation,
    //                                         offset = -separation * convergence
    // and clip.w = depth = -z_view for the C_MTXPerspective camera, so the
    // RIGHT eye's NDC shift at this depth is
    //     (separation * depth - separation * convergence) / depth
    //   = separation * (1 - convergence / depth)
    //   = separation * (1 + convergence / z_view).
    // Drawn orthographically (clip.w == 1) a 2D element needs exactly this as
    // its constant offset. Cross-check: it is screen_parallax_x_for_world_pos's
    // delta_ndc for sign = +1 term for term, which two-pass turns into pixels
    // and drags back to NDC through the HUD ortho -- 2 * pixels / width with
    // the HUD shift cancelled -- so both modes put the element at the same
    // depth. At depth == convergence it is 0 (screen plane); nearer goes
    // negative, i.e. the right eye's copy moves LEFT: crossed, in front of the
    // screen, as the world does.
    return s_single_pass_separation * (1.0f + s_single_pass_convergence / z_view);
}

void auto_convergence_tick() {
    if (!getSettings().game.stereoAutoConvergence.getValue() || !active()) {
        // Manual-as-ceiling / snap-back: disabling snaps straight back to the
        // manual value rather than easing out. An ease here reads as
        // unexplained drift right after the user turned the feature off.
        if (s_autoconv_engaged || s_autoconv_generation != 0) {
            auto_convergence_reset();
        }
        return;
    }

    // Guard on separation, not on projMtx[0][0]: under clip space the latter no
    // longer appears in the control law, and a zero separation would divide by
    // zero in the solve below.
    const f32 separation = current_separation();
    const f32 manualConvergence = closeup_convergence();
    if (separation <= 0.0f || manualConvergence <= 0.0001f) {
        auto_convergence_reset();
        return;
    }

    const camera_process_class* camera = dComIfGp_getCamera(0);
    if (camera == nullptr || !(camera->view.near_ > 0.0f) ||
        !(camera->view.far_ > camera->view.near_)) {
        auto_convergence_reset();
        return;
    }
    const f32 nearZ = camera->view.near_;
    const f32 farZ = camera->view.far_;

    // Keep asking for captures; the request is a cheap idempotent flag and the
    // renderer's own 30Hz limiter decides when one is actually taken.
    aurora::gfx::request_depth_snapshot();

    // --- measurement, only when a new snapshot actually landed ---------------
    const uint64_t pending = aurora::gfx::depth_snapshot_generation();
    if (pending != 0 && pending != s_autoconv_generation) {
        s_autoconv_grid.resize(static_cast<size_t>(kAutoConvCols) * kAutoConvRows);
        const uint64_t sampled = aurora::gfx::sample_depth_snapshot_min(kAutoConvRoiX0,
            kAutoConvRoiY0, kAutoConvRoiX1, kAutoConvRoiY1, kAutoConvCols, kAutoConvRows,
            s_autoconv_grid.data());
        if (sampled != 0) {
            s_autoconv_generation = sampled;
            s_autoconv_depth_available = true;

            // Percentile on the raw Z24 values rather than on converted depths:
            // the conversion is monotonic, so the ordering is identical and this
            // is an integer partial sort over 1536 elements instead of 1536
            // divisions followed by a float one.
            std::nth_element(s_autoconv_grid.begin(),
                s_autoconv_grid.begin() + kAutoConvPercentileIndex, s_autoconv_grid.end());
            const f32 zRaw =
                z24_to_view_depth(s_autoconv_grid[kAutoConvPercentileIndex], nearZ, farZ);

            if (std::isfinite(zRaw) && zRaw > 0.0f) {
                s_autoconv_history[s_autoconv_history_pos] = zRaw;
                s_autoconv_history_pos = (s_autoconv_history_pos + 1) % kAutoConvMedianWindow;
                if (s_autoconv_history_count < kAutoConvMedianWindow) {
                    ++s_autoconv_history_count;
                }

                std::array<f32, kAutoConvMedianWindow> sorted{};
                std::copy_n(s_autoconv_history.begin(), s_autoconv_history_count, sorted.begin());
                std::sort(sorted.begin(), sorted.begin() + s_autoconv_history_count);
                const f32 zMedian = sorted[s_autoconv_history_count / 2];

                // Camera-cut test, on the RAW sample rather than the median:
                // a 5-wide median needs three snapshots before it even starts
                // to cross a step, and that latency is exactly what the smooth
                // path wants and the cut path must not pay. The persistence
                // counter is what rejects spikes here instead.
                //
                // APPROACH ONLY. Making the test symmetric is the obvious next
                // step once the ratio replaces a relative difference, and it
                // buys a worse failure than it cures: anything held close to
                // the camera and moving -- an item-get pose, Midna leaning out,
                // a bug circling in Hyrule Field -- swings the near statistic
                // past 2.5x in BOTH directions within a second or two, and a
                // symmetric detector answers every crossing with a hard snap
                // and a smoother reset: in, out, in. That thrashing alarms a
                // viewer far more than the sluggish convergence it replaced.
                // Recession has nothing to protect against anyway -- convergence
                // sitting nearer than the scene needs costs only positive
                // parallax, which separation already bounds -- so it belongs on
                // the EMA's slow path. Dropping the recede half also breaks the
                // oscillation outright: after an approach snap the EMA is
                // already at the near value, so the return trip cannot clear
                // the ratio a second time.
                const f32 approachRatio =
                    (s_autoconv_z_ema > 0.0f && zRaw > 0.0f && zRaw < s_autoconv_z_ema)
                        ? (s_autoconv_z_ema / zRaw)
                        : 1.0f;
                if (approachRatio > kAutoConvCutRatio) {
                    ++s_autoconv_cut_run;
                } else {
                    s_autoconv_cut_run = 0;
                }

                if (s_autoconv_z_ema <= 0.0f) {
                    s_autoconv_z_ema = zMedian;
                } else if (s_autoconv_cut_run >= kAutoConvCutFrames) {
                    // Confirmed cut: jump the belief AND the picture in the
                    // same pass. Zeroing the reciprocal smoother re-seeds it
                    // from this frame's target below rather than easing across
                    // the step we just jumped -- one synchronized snap, not an
                    // instant EMA racing a lagging smoother.
                    s_autoconv_z_ema = recent_raw_median(kAutoConvCutMedianWindow);
                    s_autoconv_inv_convergence = 0.0f;
                    s_autoconv_cut_run = 0;
                } else {
                    const f32 rel = std::abs(zMedian - s_autoconv_z_ema) / s_autoconv_z_ema;
                    if (rel > kAutoConvDeadband) {
                        const f32 alpha =
                            (zMedian < s_autoconv_z_ema) ? kAutoConvEmaNear : kAutoConvEmaFar;
                        s_autoconv_z_ema += (zMedian - s_autoconv_z_ema) * alpha;
                    }
                }
            }
        }
    }

    if (s_autoconv_z_ema <= 0.0f) {
        // Enabled, but nothing has come back yet (first frames, or depth peek
        // unavailable on this device). Stay transparent.
        s_autoconv_engaged = false;
        return;
    }

    // --- the control law -----------------------------------------------------
    // Pop-out (crossed) disparity of the nearest object at a given convergence,
    // as a fraction of screen width, POSITIVE when nearer than the screen plane:
    //     d(conv) = separation * (conv/z - 1)
    // Setting d = target and solving gives the convergence at which the nearest
    // object sits exactly on the budget. The user's "comfort limit" IS that
    // total crossed disparity, in the same screen-width-fraction units as the
    // Separation slider.
    const f32 targetDisparity =
        std::clamp(getSettings().game.stereoAutoConvTarget.getValue(), 0.001f, 0.2f);
    f32 convTarget = s_autoconv_z_ema * (1.0f + targetDisparity / separation);

    // Floored, but deliberately NOT clamped to the ceiling here -- the ceiling
    // is applied once, after the smoothing, and the distinction matters.
    //
    // Clamping before the smoother would feed it whatever the ceiling is doing,
    // so any movement in the ceiling would reach the screen as that movement
    // seen through a second lag -- two things on different timescales driving
    // one visible quantity, which reads as jank however smooth each is alone.
    // Applying the ceiling after instead means that whenever the scene is not
    // demanding a pull-in, the published value tracks the ceiling EXACTLY,
    // bit-for-bit the behaviour with this feature switched off, and the
    // smoother only governs the depth-driven part.
    //
    // The ceiling is the user's manual convergence: closeup_scale_target()
    // stands the predicate pull-in down whenever this loop is on, precisely so
    // there is only ever one driver. It can still move when the user drags the
    // slider, which is exactly the case this ordering keeps clean.
    //
    // (Note this branchlessly subsumes the "is a pull-in needed at all?" test:
    // convTarget < manualConvergence is algebraically identical to the nearest
    // object's disparity at the manual convergence exceeding the budget.)
    const f32 floorConvergence =
        std::max(nearZ * kAutoConvNearPlaneMultiple, kAutoConvMinConvergence);
    convTarget = std::max(convTarget, floorConvergence);

    // --- smooth in 1/convergence space ---------------------------------------
    // Unlike closeup_scale_tick (see the note on kCloseupExitTimeConstSec, where
    // the endpoint is fixed and convergence-space easing is the right answer),
    // THIS target tracks z_near and races toward zero as an object approaches.
    // A plain lerp on convergence accelerates perceptually as convergence gets
    // small -- the classic "auto-convergence lunges the last bit of the way".
    // Smoothing the reciprocal removes that.
    //
    // This is in series with the EMA on the depth measurement itself, which is
    // fine and is what a control loop looks like: one filter on the input, one
    // on the output, composing into a single response. That is a different
    // thing from two independent smoothers racing on the same output.
    //
    // Asymmetric in/out, for the same perceptual reason kAutoConvEmaNear and
    // kAutoConvEmaFar are, and not redundant with them: that pair governs how
    // fast the loop BELIEVES the scene changed, this one governs how fast the
    // picture follows that belief. A LARGER reciprocal is a NEARER convergence,
    // so that is the direction that protects comfort and should be prompt;
    // easing back out has nothing to protect against and reads as the image
    // drifting if it hurries.
    //
    const f32 targetInv = 1.0f / convTarget;
    if (s_autoconv_inv_convergence <= 0.0f) {
        // First estimate, or a cut snap just zeroed this: adopt the target
        // outright instead of easing up to it from nothing.
        s_autoconv_inv_convergence = targetInv;
    } else {
        const f32 smoothing =
            (targetInv > s_autoconv_inv_convergence) ? kAutoConvPullInRate : kAutoConvReleaseRate;
        s_autoconv_inv_convergence += (targetInv - s_autoconv_inv_convergence) * smoothing;
    }
    if (!(s_autoconv_inv_convergence > 0.0f)) {
        auto_convergence_reset();
        return;
    }

    // The manual (close-up-scaled) convergence is the ceiling: auto only ever
    // pulls CLOSER.
    s_autoconv_convergence = std::min(1.0f / s_autoconv_inv_convergence, manualConvergence);
    s_autoconv_engaged = true;
}

void closeup_scale_tick() {
    const f32 target = closeup_scale_target();
    if (target <= s_smoothed_closeup_scale) {
        // Entering / tightening close-up: snap so comfort applies the same
        // frame the trigger fires.
        s_smoothed_closeup_scale = target;
    } else {
        // Releasing close-up: exponential ease back out to the manual
        // convergence ceiling.
        const f32 alpha = std::clamp(kAssumedFrameDt / kCloseupExitTimeConstSec, 0.0f, 1.0f);
        s_smoothed_closeup_scale += alpha * (target - s_smoothed_closeup_scale);
    }
}

void pop_eye_offset() {
    s_in_eye_loop = false;
    for (int i = 0; i < kMaxCameras; ++i) {
        if (!s_saved[i].valid) {
            continue;
        }
        camera_process_class* camera = dComIfGp_getCamera(i);
        if (camera != nullptr) {
            auto& view = camera->view;
            view.projMtx[0][2] = s_saved[i].projM02;
            view.viewMtx[0][3] = s_saved[i].viewM03;
            view.viewMtxNoTrans[0][3] = s_saved[i].viewNoTransM03;
            MTXCopy(s_saved[i].invViewMtx, view.invViewMtx);
            MTXCopy(s_saved[i].projViewMtx, view.projViewMtx);
            view.lookat.eye = s_saved[i].lookatEye;
            view.lookat.center = s_saved[i].lookatCenter;
        }
        s_saved[i].valid = false;
    }
}

DebugState debug_state() {
    const f32 separation = current_separation();
    const f32 convergence = effective_convergence();
    const f32 tanHalfH = current_tan_half_h();
    return DebugState{
        .separation = separation,
        .closeupScale = s_smoothed_closeup_scale,
        .convergence = convergence,
        .eyeBaseline = 2.0f * separation * tanHalfH * convergence,
        .tanHalfH = tanHalfH,
        .manualConvergence = closeup_convergence(),
        .autoConvNearDepth = s_autoconv_z_ema,
        .autoConvEngaged = s_autoconv_engaged,
        .autoConvDepthAvailable = s_autoconv_depth_available,
    };
}

} // namespace dusk::stereo
