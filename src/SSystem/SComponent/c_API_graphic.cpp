/**
 * c_API_graphic.cpp
 *
 */

#include "SSystem/SComponent/c_API_graphic.h"
#include "SSystem/SComponent/c_API.h"

#ifdef TARGET_PC
#include "dusk/stereo.h"
#include <aurora/aurora.h>
#endif

void cAPIGph_Painter() {
#ifdef TARGET_PC
    if (dusk::stereo::active()) {
        // Step the depth-driven auto-convergence loop once per frame, before
        // anything reads effective_convergence().
        dusk::stereo::auto_convergence_tick();
        // Re-push the stereo config every frame, after the tick and before
        // the painter: Aurora turns the camera projection's tag into the
        // world shift with the convergence pushed here.
        dusk::stereo::apply_config_from_settings();
        // Record once, replay per eye: the painter runs ONCE with the centre
        // camera and Aurora renders every EFB pass for both eyes, shifting
        // each draw in clip space -- see dusk/stereo.h.
        //
        // The bracket follows Aurora's per-frame latch, NOT the setting. The
        // config just pushed only takes effect at the next frame boundary, so
        // the setting runs a frame ahead of what Aurora is recording; a frame
        // Aurora is not replaying must be painted plainly.
        if (aurora_stereo_frame_active()) {
            dusk::stereo::push_single_pass();
            g_cAPI_Interface.painterMtd();
            dusk::stereo::pop_single_pass();
            return;
        }
    }
#endif
    g_cAPI_Interface.painterMtd();
}

void cAPIGph_BeforeOfDraw() {
    g_cAPI_Interface.beforeOfDrawMtd();
}

void cAPIGph_AfterOfDraw() {
    g_cAPI_Interface.afterOfDrawMtd();
}
