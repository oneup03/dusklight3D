#ifndef DUSK_STEREO_H
#define DUSK_STEREO_H

#include <aurora/aurora.h>
#include <mtx.h>

#include "SSystem/SComponent/c_xyz.h"

// -----------------------------------------------------------------------------
// Stereo 3D parameterization: CLIP SPACE
// -----------------------------------------------------------------------------
// The primary stereo knob is `separation`, a dimensionless CLIP-SPACE quantity
// (the NVIDIA / 3Dmigoto convention, `x += separation * (w - convergence)`),
// not a physical eye distance in world units. It is defined by:
//
//     per-eye NDC x is offset by +/-separation at infinity, and NDC x spans the
//     full screen over [-1, +1], therefore
//
//         TOTAL BACKGROUND DISPARITY = separation * SCREEN WIDTH
//
// so `separation = 0.05` puts objects at infinity 5% of the screen width apart.
// That is a quantity the user can see, expressed in the same terms as the
// constraint that actually bounds it: uncrossed disparity larger than the
// viewer's IPD forces the eyes to diverge and cannot be fused at any comfort
// level, giving a hard ceiling of roughly IPD / screen_width (~0.105 on a 27"
// 16:9 panel).
//
// The two consequences that matter for everything below:
//
//   * THE PROJECTION SHEAR IS INVARIANT UNDER CONVERGENCE, and equals the knob
//     itself: projMtx[0][2] += dir * separation. Convergence does not appear.
//   * THE VIEW-SPACE EYE OFFSET IS DERIVED, NOT STORED. It is
//     separation * tan_half_h * convergence per eye, so it moves with BOTH the
//     live FoV and the live convergence. Nothing may treat it as a constant.
//
// This replaces an earlier eye-separation-in-world-units parameterization. The
// two are algebraically identical, but the old one needed a reference-FoV
// slider plus a rate-limited tan(fov/2) auto-scale to stay usable under TP's
// wildly varying Fovy -- and that whole apparatus was multiplying in a term the
// projection's own 1/tan_half_h immediately divided back out. It cancels
// exactly, so it is gone (see migrate_legacy_config for the one-time conversion
// of saved profiles).
//
// The one behaviour that genuinely changed: CONVERGENCE NO LONGER CHANGES
// BACKGROUND DEPTH. Background disparity is `separation`, full stop; moving
// convergence only moves what sits in front of the screen plane.
// -----------------------------------------------------------------------------

namespace dusk::stereo {

// True when the user-selected stereo mode is anything other than Off.
bool active();

// True when this is the "first" (or only) eye of the per-eye render loop
// this frame -- LEFT in two-pass stereo, always true in mono and in a
// single-pass frame (the painter runs once). cAPIGph_Painter
// invokes the shared per-eye draw entry point (mDoGph_Painter, which is
// where painterMtd/g_imguiConsole's PreDraw/PostDraw live) once per eye when
// stereo is active. Any once-per-frame logic hosted inside that shared
// entry point (ImGui debug-menu construction, F-key toggles, etc.) must
// guard on this, or it runs twice per frame -- ImGui key-press state
// (IsKeyPressed) only updates once per real frame, so an F-key toggle wired
// through PreDraw() flips on then immediately back off within the same
// frame, making the window flash and vanish instead of staying open.
bool is_first_eye_of_frame();

// One-time conversion of a profile saved under the old eye-separation-in-
// world-units parameterization to the clip-space `stereoSeparation` key.
// Fires only when the new key is absent from the config file while the old
// one is present, so it runs exactly once per profile and never touches an
// already-converted one. Call once at startup, BEFORE the first
// apply_config_from_settings().
void migrate_legacy_config();

// Read the current dusk::getSettings() stereo values and push them down to
// Aurora via aurora_set_stereo_config.
//
// MUST be called once per frame (cAPIGph_Painter does, before the eye loop),
// not just on UI changes: the AuroraStereoConfig::eyeSeparation field is the
// DERIVED world-unit eye baseline, which under the clip-space parameterization
// moves with the live FoV and the live (close-up-scaled) convergence. Aurora's
// GX-layer texgen corrections read that value directly instead of the game's
// camera state, so a stale one decouples them from the real per-eye offset --
// the "surface floats off the magnet" class of artifact.
void apply_config_from_settings();

// Per-eye projection helpers. push_eye_offset applies an asymmetric-frustum
// shift to camera 0's projMtx for the given eye; pop_eye_offset restores it.
// Pairs must be balanced and used around a single painter invocation.
void push_eye_offset(AuroraEye eye);
void pop_eye_offset();

// -----------------------------------------------------------------------------
// EXPERIMENTAL single-pass stereo ("record once, replay per eye")
// -----------------------------------------------------------------------------
// In a replay frame (aurora_stereo_single_pass_active(), latched by Aurora at
// the frame boundary -- cAPIGph_Painter chooses its path from that, never from
// the setting, so the two sides always agree) the painter runs ONCE with the
// centre camera, and Aurora renders every EFB draw twice at encode time with
//
//     clip.x += eye * (wScale * clip.w + offset),   eye = -1 left, +1 right
//
// i.e. (wScale, offset) is the RIGHT eye's shift. For the world that is
// (separation, -separation * convergence), which is exactly the two-pass
// translate + shear, clip.x += dir * separation * (clip.w - convergence).
//
// The world shift is not set explicitly. push_single_pass TAGS the camera
// projection with the right eye's shear (projMtx[0][2] -= separation) and
// leaves everything else -- viewMtx, invViewMtx, projViewMtx, lookat -- at the
// centre camera, so CPU-side consumers see one camera. Aurora recognises a
// perspective GXSetProjection with a non-zero [0][2] as that tag, derives the
// world shift from it and the pushed convergence, and renders with [0][2]
// zeroed. Every OTHER projection load resets the shift to (0, 0). The stereo
// shift therefore follows the provenance of the camera projection exactly as
// the shear does in two-pass: whatever loads the camera projection is world
// geometry, whatever loads its own (shadow maps, 2D, post effects) is flat.
//
// What two-pass bakes into per-eye CPU state has to be re-expressed as a
// stereo shift on the draws that need it, since both eyes now share one set of
// matrices and positions: the J2D HUD depth (hud_stereo_shift, carried by the
// painter's J2DOrthoGraph and re-applied on every setPort) and world-anchored
// 2D elements (stereo_shift_for_world_pos under a ScopedStereoShift). Every
// helper that returns a PER-EYE value -- the eye offset, the shear, the
// refraction skew, hud_ortho_shift_x, screen_parallax_x_for_world_pos --
// returns 0 while single_pass() is true, because its callers add it to
// matrices or positions that both eyes now share.
//
// Not yet per-eye correct in this mode: screen-space texgens that sample EFB
// copies (refraction particles, ViewProjmap effects). Their per-eye correction
// was CPU-side and can't be baked into a draw both eyes replay.
// -----------------------------------------------------------------------------

// Bracket the single painter run of a replay frame. Tags camera 0's projection
// as described above (same early-outs as push_eye_offset: no tag for a zero
// separation, a degenerate convergence or a bad projMtx[0][0], which renders
// both eyes identically, as two-pass does in those cases). pop restores it.
void push_single_pass();
void pop_single_pass();

// True only between push_single_pass and pop_single_pass.
bool single_pass();

// The right eye's NDC x shift for the in-game HUD in a single-pass frame: the
// same depth hud_ortho_shift_x expresses through the J2D ortho bounds in
// two-pass, expressed instead as a stereo-shift offset (wScale 0 -- the HUD is
// orthographic, clip.w == 1). Set on the painter's J2DOrthoGraph via
// setStereoShiftX, which re-applies it after every GXSetProjection that port
// issues. 0 outside single-pass, so the call sites can be unconditional.
f32 hud_stereo_shift();

// The right eye's NDC x shift for a world point in a single-pass frame:
// separation * (1 - convergence / depth), with depth taken through the centre
// view -- exactly what the world shift gives geometry at that depth, so a 2D
// element drawn under it sits on its world point. This is the single-pass
// counterpart of screen_parallax_x_for_world_pos (that one in pixels, per eye,
// in the compositor sign convention; this one in NDC for the RIGHT eye, which
// is the stereo-shift convention -- they agree: 2 * pixels / viewport_width for
// the right eye equals this). 0 outside single-pass, for a point behind the
// camera, or when the camera projection was not tagged this frame.
f32 stereo_shift_for_world_pos(const cXyz& world_pos);

// Scoped (0, offset) stereo-shift override for ONE draw in a single-pass frame:
// saves the current shift with GXGetStereoShift, sets the override, and puts
// the saved one back on destruction, so whatever is drawn next (typically more
// HUD under the port's hud_stereo_shift) is unaffected. A no-op outside
// single-pass. Only scope draws that do not load a projection themselves: a
// GXSetProjection inside would reset the shift, and the restore would then
// re-apply a stale one.
class ScopedStereoShift {
public:
    explicit ScopedStereoShift(f32 offset);
    ~ScopedStereoShift();
    ScopedStereoShift(const ScopedStereoShift&) = delete;
    ScopedStereoShift& operator=(const ScopedStereoShift&) = delete;

private:
    bool m_active = false;
    f32 m_savedWScale = 0.0f;
    f32 m_savedOffset = 0.0f;
};

// True on the frame's LAST (or only) painter run: RIGHT in the two-pass loop,
// always in a single-pass frame (the painter runs once) and in mono. For
// once-per-frame work that must wait until every eye has consumed something --
// the movie player's DrawDone frees the frame the draws read from.
bool is_last_eye_of_frame();

// The user's clip-space separation for this frame: total background disparity
// as a fraction of screen width. 0 when stereo is off. Unlike the old
// world-unit separation this carries NO scales -- close-up comfort is expressed
// as a convergence pull-in (see effective_convergence's contract in stereo.cpp),
// which is what it always physically was.
f32 current_separation();

// Signed per-eye view-space X offset of the camera: -baseline/2 for LEFT,
// +baseline/2 for RIGHT, 0 in mono. DERIVED, not a setting:
//
//     eye_offset_x = dir * separation * tan_half_h * convergence
//
// with tan_half_h read live as 1 / projMtx[0][0] (C_MTXPerspective builds
// m[0][0] = cot(fovy/2) / aspect, which is exactly 1 / tan(half horizontal
// FoV)). It therefore changes whenever the camera zooms or the close-up
// convergence pull-in engages -- do not cache it across frames or treat it as
// a physical constant. Public so per-actor stereo correction code can compute
// its own geometry-correct matrix shifts. 0 in single-pass: the view is not
// translated there.
f32 current_eye_offset_x();

// The horizontal shear push_eye_offset applied to the camera projection for
// the current eye (the exact delta it added to projMtx[0][2]); 0 in mono.
// Under clip space this is simply -dir * separation -- no FoV term, no
// convergence term. Screen-space ViewProjmap texgens (the magnet field's
// LightPerspective effect matrix and friends) must add the SAME shear to
// THEIR projection's [0][2], or their scene-capture sampling decouples from
// the per-eye render projection by a constant screen-space offset (the
// "surface floats off the magnet" artifact). The eye TRANSLATION needs no
// texgen-side correction: it already enters the texcoord chain through
// GX_PNMTX0 (view * model), which J3D ConcatView shapes load per eye at
// shape-draw time.
//
// 0 in single-pass. The camera projection does carry the right eye's shear
// there, but only as a tag Aurora strips before rendering; baking one eye's
// correction into a texgen both eyes replay would be wrong for the other eye.
// Per-eye texgen correction in that mode is a renderer-side job.
f32 current_projection_shear_x();

// Depth-aware per-particle correction for any screen-space-projection
// texgen built like `mtx = LightPerspective * camera_space_srt` and
// sampled at billboard corners (the JPA refraction pattern in
// loadPrj/loadPrjAnm). Returns the value to ADD to srt[0][3] before the
// concat. `srt_z_view` is the camera-space Z of the particle (= negative
// depth).
//
// Derivation: the texgen UV's natural per-eye drift is
//   ΔUV_texgen = -mPrjMtx[0][0] * eyeOffsetX / depth
// because mPosCamMtx shifts srt[0][3] by -eyeOffsetX and q in the
// perspective divide ≈ depth. Geometry drifts off-axis as
//   ΔUV_geom = -0.5 * eyeOffsetX * projMtx[0][0] * (1/depth - 1/convergence)
// With C_MTXLightPerspective's scaleS=0.5, mPrjMtx[0][0] = 0.5 *
// projMtx[0][0], so the gap reduces to a depth-independent constant
//   +0.5 * eyeOffsetX * projMtx[0][0] / convergence.
// Adding -eyeOffsetX * srt[2][3] / convergence to srt[0][3] produces
// exactly that constant after the mPrjMtx[0][0]/depth divide.
//
// Under clip space, substituting the derived eyeOffsetX = dir * separation *
// tan_half_h * convergence makes CONVERGENCE CANCEL OUT of that expression
// entirely, leaving -dir * separation * tan_half_h * srt_z_view. That is not a
// simplification of convenience: the correction compensates a gap created by
// the projection shear, and the shear is convergence-invariant, so the
// correction has to be too.
//
// Returns 0 when stereo is off or separation is zero, and in single-pass (one
// eye's correction baked into a draw both eyes replay would be wrong for the
// other; see current_projection_shear_x).
f32 refraction_skew_correction_x(f32 srt_z_view);

// True when something close to the camera dominates the frame (FP aim, open
// dialog, pause/inventory, item-get sequence, NPC talk). Triggers the
// automatic convergence pull-in this frame. Public so diagnostic / debug
// code can ask the same question dusk::stereo uses internally.
bool is_close_up_focus_active();

// Per-eye amount to ADD to the J2D ortho left/right bounds to give the
// in-game HUD (hearts, rupees, button hints, mini-map) a fixed parallax
// depth. Drives the user's stereoHudDepth slider in pixel-space (1 unit ~=
// 0.1% of viewport width). Returns 0 when stereo is off or hudDepth is 0.
//
// This slider was already a screen-width fraction and so needs no clip-space
// conversion -- it is the same kind of quantity `separation` now is. Note the
// corollary from the clip-space form: a UI layer placed at a fixed MULTIPLE of
// convergence has a convergence-invariant shift, so this being independent of
// the convergence slider is correct, not an oversight.
//
// Positive hudDepth = HUD sits BEHIND the screen plane (pushed into the
// screen); negative brings it forward, out of the screen. Apply by adding the
// returned value to BOTH the left and right ortho bounds before setOrtho().
//
// The sign convention lives entirely inside this function, so the J2D ortho
// sites and the world-anchored 2D elements that re-add this value to cancel it
// track any change to it automatically -- do not re-negate at a call site.
// (hud_stereo_shift derives its single-pass value from the same math.)
//
// 0 in single-pass: the ortho bounds are shared by both eyes there, and the
// HUD depth travels as hud_stereo_shift instead.
f32 hud_ortho_shift_x();

// TEMPORARY DIAGNOSTIC (textbox HUD-depth investigation, 2026-11-16). J2D
// draws never load their own projection -- setup2D() and J2DScreen::draw with
// a port both skip it -- so a 2D element inherits whatever GX projection is
// current, and only the painter's ortho.setPort() carries the HUD shift. This
// logs, per caller key and eye, the orthographic x-term actually loaded in GX
// against the one the current (HUD-shifted) graf port would load, whenever
// either changes. A mismatch means something drawn earlier replaced the
// projection. No-op when stereo is off. In single-pass (logged as eye "S") the
// HUD depth is not in the port's bounds, so it also compares the live stereo
// shift against the one the port carries.
void diag_log_2d_projection(const char* tag, const void* key);

// Per-eye horizontal screen-pixel shift for a world-space point projected
// through the UNSHIFTED center camera (the projection cached by
// `mDoLib_project` when actor draws run before the per-eye painter loop).
// Add this to a J2D pane translate inside `dComIfGd_draw2DXlu` so world-
// anchored 2D-XLU elements (e.g. boomerang lock cursors) get the same depth
// parallax as the 3D scene around them. Returns 0 when stereo is off, the
// point is behind the camera, or convergence is degenerate.
//
// Clip-space form (identical to the projection's own per-eye disparity, with
// depth = -z_view so it reads as a positive distance):
//   ΔNDC.x_eye = -dir_shear * separation * (convergence/depth - 1)
//   ΔPixels    = ΔNDC.x_eye * viewport_width / 2
// Note there is NO projMtx[0][0] term: the FoV factor the old world-unit form
// carried here cancels against the one hidden in the eye offset.
//
// SIGN: this is the COMPOSITOR/screen-space convention, which is the OPPOSITE
// of the projection shear's. They answer different questions -- "which pixel
// column offset moves this eye's copy toward or away from center" versus
// "which direction bends this eye's frustum" -- and there is no rule that they
// agree. Verify them independently: with an object nearer than convergence the
// world must show CROSSED disparity (left-eye image displaced RIGHT of the
// right-eye image), while a depth-tracked 2D overlay must move in the SAME
// apparent direction as the geometry at its depth.
//
// At depth == convergence the shift is zero (zero-parallax plane); closer
// points pop forward, farther points recede.
//
// 0 in single-pass, where the element's position is shared by both eyes; draw
// it under ScopedStereoShift(stereo_shift_for_world_pos(pos)) instead.
f32 screen_parallax_x_for_world_pos(const cXyz& world_pos);

// The camera's UNSHIFTED (centre-view) world position.
//
// Inside the per-eye painter loop, view.lookat.eye carries that eye's lateral
// offset. That is correct for anything continuous -- parallax, reflections,
// view-dependent shading, which should differ between the eyes because the eyes
// really are in different places -- but it is wrong for any DISCRETE decision
// keyed off camera position: a nearest-something pick, a volume containment
// test, an LOD or room bucket. Those quantise, so the two eyes can land on
// opposite sides of one threshold and the frame disagrees with itself in a way
// no amount of fusing can reconcile. Half a metre of eye separation is nothing
// to a parallax calculation and everything to a tie-break.
//
// Use this wherever the answer must be the same for both eyes. Falls through to
// the live value when stereo is off or the camera doesn't exist, so it is safe
// to call unconditionally. Also falls through in single-pass, where the live
// camera IS the centre camera (push_single_pass never moves lookat).
cXyz center_camera_eye(int camera_index);

// True on the frame's first eye, and always in mono.
//
// The eye loop runs the ENTIRE draw phase twice per simulation frame, so any
// mutable per-frame state advanced during draw -- a cLib_addCalc smoother, an
// animation cursor, a counter -- gets stepped twice and the two eyes render
// from different points on its curve. Where that state feeds something visible
// the eyes then disagree outright: dKy_tevstr_c::field_0x374 is a cLib_addCalc
// smoother that scales the GX light colours, and double-stepping it made the
// same object several times brighter in one eye than the other.
//
// Gate such advances on this. The state then steps once per frame and the
// second eye reuses exactly the value the first eye rendered with. Note this is
// about ADVANCING state, not reading it -- reads are fine in both eyes, and
// genuinely view-dependent work (parallax, reflections) must still run per eye.
//
// Always true in single-pass: the draw phase runs once there.
bool should_advance_draw_state();

// True only while the TWO-PASS per-eye painter loop is running, i.e. while the
// code being executed will run again for the other eye. Code outside it
// executes once per frame regardless of stereo.
//
// FALSE in single-pass, deliberately: the painter runs once there, so nothing
// inside it is revisited, which is the question this answers. Ask
// single_pass() for "is the stereo painter bracket open with the tagged
// centre camera".
bool in_eye_loop();

// Step the predicate-driven close-up convergence pull-in once per simulation
// frame. Snaps to the pulled-in value instantly when the close-up predicate
// fires (FP aim, dialog, item-get, etc.) so comfort applies the same frame, and
// eases exponentially back out when the predicate releases so the screen plane
// doesn't jump away the instant the trigger ends. Call once per frame before
// the eye loop.
//
// STANDS DOWN while game.stereoAutoConvergence is on, holding at 1.0 so the
// manual convergence passes through untouched. The two mechanisms answer the
// same question on different evidence and different timescales, and running
// both gave convergence two independent drivers that bounded against each other
// as a text box opened and closed. Only ever one thing is in motion: the loop
// when it is enabled, this when it isn't.
void closeup_scale_tick();

// Step the depth-buffer-driven auto-convergence loop once per simulation frame,
// AFTER closeup_scale_tick (whose result is this loop's ceiling) and before the
// eye loop. Opt-in via game.stereoAutoConvergence; a no-op that resets all
// internal state when disabled, so effective_convergence() falls straight back
// to the manual/close-up value with no ease-out. While it IS enabled the
// close-up pull-in stands down, so the ceiling is just the manual slider and
// this loop is the only thing moving the screen plane.
//
// Reads Aurora's rate-limited depth snapshot (the same GPU->CPU readback GXPeekZ
// uses), takes a low percentile of block minima over the middle of the frame as
// "the nearest object that actually covers pixels", and pulls convergence in
// only far enough to hold that object's pop-out under the user's comfort limit.
// The manual convergence slider is always the ceiling.
//
// Under clip space this needs NO companion separation adjustment. In the old
// world-unit form, pulling convergence in inflated every far object's disparity
// (background disparity was sep/conv), so the background popped exactly when
// near protection engaged and had to be cancelled by co-scaling separation.
// Background disparity is now `separation` outright, which convergence does not
// touch, so there is nothing to lock and nothing to hand back to the caller.
void auto_convergence_tick();

// Read-only snapshot of internal state, for the ImGui camera debug overlay.
// Not read by any gameplay/render logic -- exists purely so live values can be
// watched in real time while diagnosing timing issues.
struct DebugState {
    f32 separation;        // clip-space separation == background disparity / screen width
    f32 closeupScale;      // s_smoothed_closeup_scale (a CONVERGENCE multiplier)
    f32 convergence;       // effective_convergence() -- what push_eye_offset actually uses
    f32 eyeBaseline;       // DERIVED total eye separation in world units, this frame
    f32 tanHalfH;          // live tan(half horizontal FoV) == 1 / projMtx[0][0]
    f32 manualConvergence; // the ceiling: slider * close-up scale, before auto-convergence
    f32 autoConvNearDepth; // smoothed nearest-object depth in world units; 0 = no estimate
    bool autoConvEngaged;  // auto-convergence is currently driving `convergence`
    // False while enabled means the depth snapshot never arrived (device without
    // the required features, or nothing captured yet) -- distinguishes "doing
    // nothing because there's nothing to do" from "not working".
    bool autoConvDepthAvailable;
};
DebugState debug_state();

} // namespace dusk::stereo

#endif
