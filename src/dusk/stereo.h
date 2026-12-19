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
//     itself: dir * separation. Convergence does not appear.
//   * THE VIEW-SPACE EYE OFFSET IS DERIVED, NOT STORED. It is
//     separation * tan_half_h * convergence per eye, so it moves with BOTH the
//     live FoV and the live convergence. Nothing may treat it as a constant.
//
// This replaces an earlier eye-separation-in-world-units parameterization. The
// two are algebraically identical, but the old one needed a reference-FoV
// slider plus a rate-limited tan(fov/2) auto-scale to stay usable under TP's
// wildly varying Fovy -- and that whole apparatus was multiplying in a term the
// projection's own 1/tan_half_h immediately divided back out. It cancels
// exactly, so it is gone.
//
// The one behaviour that genuinely changed: CONVERGENCE NO LONGER CHANGES
// BACKGROUND DEPTH. Background disparity is `separation`, full stop; moving
// convergence only moves what sits in front of the screen plane.
// -----------------------------------------------------------------------------

namespace dusk::stereo {

// True when the user-selected stereo mode is anything other than Off.
bool active();

// Read the current dusk::getSettings() stereo values and push them down to
// Aurora via aurora_set_stereo_config.
//
// MUST be called once per frame (cAPIGph_Painter does, before the painter
// runs), not just on UI changes: the convergence it pushes is the live one,
// which auto-convergence moves from frame to frame, and Aurora turns the
// projection tag into a world shift with it.
void apply_config_from_settings();

// -----------------------------------------------------------------------------
// How a stereo frame is drawn: record once, replay per eye
// -----------------------------------------------------------------------------
// In a stereo frame (aurora_stereo_frame_active(), latched by Aurora at the
// frame boundary -- cAPIGph_Painter follows that latch, never the setting, so
// the two sides always agree) the painter runs ONCE with the centre camera, and
// Aurora renders every EFB draw twice at encode time with
//
//     clip.x += eye * (wScale * clip.w + offset),   eye = -1 left, +1 right
//
// i.e. (wScale, offset) is the RIGHT eye's shift. For the world that is
// (separation, -separation * convergence): an off-axis eye translate plus
// shear, clip.x += eye * separation * (clip.w - convergence).
//
// The world shift is not set explicitly. push_single_pass TAGS the camera
// projection with the right eye's shear (projMtx[0][2] -= separation) and
// leaves everything else -- viewMtx, invViewMtx, projViewMtx, lookat -- at the
// centre camera, so CPU-side consumers see one camera. Aurora recognises a
// perspective GXSetProjection with a non-zero [0][2] as that tag, derives the
// world shift from it and the pushed convergence, and renders with [0][2]
// zeroed. Every OTHER projection load resets the shift to (0, 0). The stereo
// shift therefore follows the provenance of the camera projection: whatever
// loads the camera projection is world geometry, whatever loads its own
// (shadow maps, 2D, post effects) is flat.
//
// Both eyes share one set of matrices and positions, so nothing per-eye may be
// baked into either. Depth that is not the world's own is expressed as a stereo
// shift on the draws that need it: the J2D HUD depth (hud_stereo_shift, carried
// by the painter's J2DOrthoGraph and re-applied on every setPort),
// world-anchored 2D elements (stereo_shift_for_world_pos under a
// ScopedStereoShift) and sky elements placed around the camera
// (ScopedStereoInfinity). Screen-space texgens that sample a copy of the screen
// (refraction, heat haze) are corrected per eye by Aurora.
// -----------------------------------------------------------------------------

// Bracket the painter run of a stereo frame. Tags camera 0's projection as
// described above; no tag for a zero separation, a degenerate convergence or a
// bad projMtx[0][0], which renders both eyes identically. pop restores it.
void push_single_pass();
void pop_single_pass();

// The refraction surfaces (water, the magnet field) project the screen copy
// through C_MTXLightPerspective with a small S translation, -0.01, and then
// warp the lookup with an indirect texture. The two belong together: the warp
// pushes the lookup one way on average, and the constant pulls it back by
// about as much. Stereo scales the warp down (game.stereoRefractionScale,
// applied by Aurora to the indirect matrices), which left the constant
// over-correcting -- the copy holds the characters too, so each one standing
// in the water showed a duplicate to its right. Dropping the constant instead
// left the scaled warp uncorrected: legs under the surface sat a little left.
// Returns the game's value scaled by the same factor as the warp while stereo
// is on, and unchanged otherwise.
//
// The balance is inferred from those two observations at scale 0.30 (and a
// clean result with both at 0), not measured at full strength.
f32 refraction_offset_s(f32 game_value);

// The mirrors (d_a_mirror, d_a_obj_mirror_chain) clip their reflection to a
// rectangle they project themselves from the view matrix. One rectangle serves
// both eyes, each of which shows the mirror shifted by
// separation * (1 - convergence / depth), in opposite directions. This is that
// shift's size in NDC for a corner at a view-space depth; widen the rectangle
// by the largest on both sides. 0 outside the painter bracket and for an
// untagged frame.
f32 mirror_clip_margin_ndc(f32 view_depth);

// The right eye's NDC x shift for the in-game HUD (hearts, rupees, button
// hints, mini-map): the user's stereoHudDepth slider, 1 unit = 0.1% of the
// viewport width per eye, positive = BEHIND the screen plane. A stereo-shift
// offset with wScale 0 -- the HUD is orthographic, clip.w == 1. Set on the
// painter's J2DOrthoGraph via setStereoShiftX, which re-applies it after every
// GXSetProjection that port issues. 0 outside the painter bracket, so the call
// sites can be unconditional.
//
// It is independent of the convergence slider on purpose: a UI layer has no
// world depth for convergence to act on.
f32 hud_stereo_shift();

// The right eye's NDC x shift for a world point: separation * (1 - convergence
// / depth), with depth taken through the camera view -- exactly what the world
// shift gives geometry at that depth, so a 2D element drawn under it sits on
// its world point. 0 outside the painter bracket, for a point behind the
// camera, or when the camera projection was not tagged this frame.
f32 stereo_shift_for_world_pos(const cXyz& world_pos);

// Scoped (0, offset) stereo-shift override for ONE draw: saves the current
// shift with GXGetStereoShift, sets the override, and puts the saved one back
// on destruction, so whatever is drawn next (typically more HUD under the
// port's hud_stereo_shift) is unaffected. A no-op outside the painter bracket.
// Only scope draws that do not load a projection themselves: a GXSetProjection
// inside would reset the shift, and the restore would then re-apply a stale
// one.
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

// Scoped stereo shift for geometry that is placed around the camera eye AT DRAW
// TIME to stand for the sky: the stars (a 300-unit shell), the sun and moon,
// the lens flare, the cloud layer. They are drawn once around the centre eye,
// and the camera's shift, separation * (clip.w - convergence), would read that
// radius as a real distance: a star 300 units overhead has almost no depth
// along the view axis, so it would land near the screen plane, sliding back
// toward the horizon. This drops the convergence term for the scope, leaving
// separation * clip.w: a constant disparity, i.e. infinity, whatever radius the
// element has.
//
// A no-op outside the painter bracket and when the current projection is not
// the tagged camera's. Same restriction as ScopedStereoShift: nothing inside
// the scope may load a projection.
class ScopedStereoInfinity {
public:
    ScopedStereoInfinity();
    ~ScopedStereoInfinity();
    ScopedStereoInfinity(const ScopedStereoInfinity&) = delete;
    ScopedStereoInfinity& operator=(const ScopedStereoInfinity&) = delete;

private:
    bool m_active = false;
    f32 m_savedWScale = 0.0f;
    f32 m_savedOffset = 0.0f;
};

// Step the depth-buffer-driven auto-convergence loop once per simulation frame,
// before the painter runs. Opt-in via game.stereoAutoConvergence; a no-op that
// resets all internal state when disabled, so effective_convergence() falls
// straight back to the manual value with no ease-out. The manual slider is the
// ceiling and this loop is the only thing that moves the screen plane.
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
    f32 convergence;       // effective_convergence() -- what the frame's world shift uses
    f32 eyeBaseline;       // DERIVED total eye separation in world units, this frame
    f32 tanHalfH;          // live tan(half horizontal FoV) == 1 / projMtx[0][0]
    f32 manualConvergence; // the ceiling: the slider, before auto-convergence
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
