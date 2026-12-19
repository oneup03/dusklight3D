#include "dusk/stereo.h"

#include "dusk/logging.h"
#include "dusk/settings.h"

#include "SSystem/SComponent/c_counter.h"
#include "d/d_com_inf_game.h"
#include "f_op/f_op_camera_mng.h"
#include "m_Do/m_Do_graphic.h"
#include "m_Do/m_Do_mtx.h"
#include "mtx.h"

#include <aurora/gfx.hpp>
#include <dolphin/gx/GXAurora.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <vector>

namespace dusk::stereo {

namespace {

constexpr int kMaxCameras = 1; // TP uses a single camera slot (mCameraInfo[1]).

// True only between push_single_pass and pop_single_pass, i.e. while the
// painter is recording a stereo frame with the tagged camera projection.
bool s_single_pass = false;

// What push_single_pass tagged, for pop_single_pass to undo.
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
// in reciprocal space.
f32 s_autoconv_inv_convergence = 0.0f;

// Convergence the loop is currently publishing, and whether it has anything
// worth publishing. When false the whole feature is transparent and
// effective_convergence() falls through to the manual value.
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

// The user's manual convergence: the CEILING auto-convergence respects. It
// never targets above this, so the screen plane only ever moves CLOSER than
// what the user asked for, which keeps the feature reading as protection
// rather than "the slider doesn't work".
f32 manual_convergence() {
    return getSettings().game.stereoConvergence.getValue();
}

// The convergence the rest of the pipeline should use this frame. Cheap: the
// depth-driven loop resolves once per frame in auto_convergence_tick() and
// parks its answer, so every call site inside a frame agrees by construction
// and the reduction can't accidentally run per-actor.
//
// Centralized so the projection tag, the Aurora config and the debug overlay
// agree.
f32 effective_convergence() {
    if (s_autoconv_engaged) {
        return s_autoconv_convergence;
    }
    return manual_convergence();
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

// The user's clip-space separation for this frame: total background disparity
// as a fraction of screen width. 0 when stereo is off. It carries NO scales:
// comfort for near subjects is a convergence pull-in (auto-convergence), never
// a separation change.
f32 current_separation() {
    if (current_mode() == AURORA_STEREO_OFF) {
        return 0.0f;
    }
    const f32 separation = getSettings().game.stereoSeparation.getValue();
    return (separation > 0.0f) ? separation : 0.0f;
}

} // namespace

bool active() {
    return current_mode() != AURORA_STEREO_OFF;
}

f32 refraction_offset_s(f32 game_value) {
    if (!active()) {
        return game_value;
    }
    // Same factor, same clamp, as Aurora applies to the indirect matrices in
    // stereo (AuroraStereoConfig::refractionAmplitudeScale).
    return game_value * std::clamp(getSettings().game.stereoRefractionScale.getValue(), 0.0f, 1.0f);
}

f32 mirror_clip_margin_ndc(f32 view_depth) {
    if (!s_single_pass || s_single_pass_separation <= 0.0f || view_depth <= 0.001f) {
        return 0.0f;
    }
    return std::fabs(s_single_pass_separation * (1.0f - s_single_pass_convergence / view_depth));
}

void apply_config_from_settings() {
    // Aurora turns the camera projection's tag into the world shift
    // separation * (clip.w - convergence) with this convergence. It is the
    // live one, which auto-convergence moves from frame to frame -- which is why
    // cAPIGph_Painter calls this once per frame and not just on UI changes.
    const f32 convergence = effective_convergence();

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
        .convergence = convergence,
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
    };
    aurora_set_stereo_config(&cfg);
}

void push_single_pass() {
    s_single_pass = true;
    s_single_pass_separation = 0.0f;
    s_single_pass_convergence = 0.0f;
    for (auto& saved : s_single_pass_saved) {
        saved.valid = false;
    }

    // No tag means Aurora sees a plain projection, applies no world shift, and
    // both eyes render identically: the right result for a zero separation or
    // a degenerate convergence or projection.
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

        // Tag the projection with the RIGHT eye's shear, -separation. A
        // perspective GXSetProjection whose [0][2] is non-zero is how Aurora
        // recognises the camera in a stereo frame: it takes
        //     wScale = -[0][2] = separation,  offset = -wScale * convergence
        // (convergence from the config apply_config_from_settings pushed this
        // frame, i.e. this same effective_convergence()) and renders with the
        // term zeroed, giving each eye clip.x += eye * separation * (clip.w -
        // convergence) -- an off-axis eye translate plus shear, exactly.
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

ScopedStereoInfinity::ScopedStereoInfinity() {
    if (!s_single_pass) {
        return;
    }
    GXGetStereoShift(&m_savedWScale, &m_savedOffset);
    if (m_savedWScale == 0.0f) {
        // Not the tagged camera projection (stereo off for this frame, or a
        // view with a projection of its own): nothing to take the term out of.
        return;
    }
    GXSetStereoShift(m_savedWScale, 0.0f);
    m_active = true;
}

ScopedStereoInfinity::~ScopedStereoInfinity() {
    if (m_active) {
        GXSetStereoShift(m_savedWScale, m_savedOffset);
    }
}

f32 hud_stereo_shift() {
    if (!s_single_pass || !active()) {
        return 0.0f;
    }
    // 1 slider unit = 0.1% of the viewport width per eye, i.e. 0.002 in NDC
    // (which spans 2 across the screen). The stereo shift moves the right eye
    // by +offset at clip.w == 1 and the left by -offset, so a POSITIVE hudDepth
    // puts the right eye's copy to the right of the left eye's: uncrossed, i.e.
    // BEHIND the screen plane, which is the direction people want. This is the
    // only place the slider's sign convention lives.
    return 2.0f * getSettings().game.stereoHudDepth.getValue() * 0.001f;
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

    // Depth through the camera's view, which is the centre view for both eyes.
    const f32 z_view = view.viewMtx[2][0] * world_pos.x +
                       view.viewMtx[2][1] * world_pos.y +
                       view.viewMtx[2][2] * world_pos.z +
                       view.viewMtx[2][3];
    if (z_view > -0.001f) {
        return 0.0f; // behind / at camera plane: screen depth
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
    // its constant offset. At depth == convergence it is 0 (screen plane);
    // nearer goes negative, i.e. the right eye's copy moves LEFT: crossed, in
    // front of the screen, as the world does.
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
    const f32 manualConvergence = manual_convergence();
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
    // The ceiling is the user's manual convergence. It moves only when the
    // user drags the slider, which is exactly the case this ordering keeps
    // clean.
    //
    // (Note this branchlessly subsumes the "is a pull-in needed at all?" test:
    // convTarget < manualConvergence is algebraically identical to the nearest
    // object's disparity at the manual convergence exceeding the budget.)
    const f32 floorConvergence =
        std::max(nearZ * kAutoConvNearPlaneMultiple, kAutoConvMinConvergence);
    convTarget = std::max(convTarget, floorConvergence);

    // --- smooth in 1/convergence space ---------------------------------------
    // The target tracks z_near and races toward zero as an object approaches.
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

    // The manual convergence is the ceiling: auto only ever
    // pulls CLOSER.
    s_autoconv_convergence = std::min(1.0f / s_autoconv_inv_convergence, manualConvergence);
    s_autoconv_engaged = true;
}

DebugState debug_state() {
    const f32 separation = current_separation();
    const f32 convergence = effective_convergence();
    const f32 tanHalfH = current_tan_half_h();
    return DebugState{
        .separation = separation,
        .convergence = convergence,
        .eyeBaseline = 2.0f * separation * tanHalfH * convergence,
        .tanHalfH = tanHalfH,
        .manualConvergence = manual_convergence(),
        .autoConvNearDepth = s_autoconv_z_ema,
        .autoConvEngaged = s_autoconv_engaged,
        .autoConvDepthAvailable = s_autoconv_depth_available,
    };
}

} // namespace dusk::stereo
