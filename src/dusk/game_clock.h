#pragma once

namespace dusk::game_clock {

// Amount of time that a simulation tick advances
constexpr float kSimPeriod = 1.0f / 30.0f;
constexpr float kUiMaximumDt = 0.05f;
constexpr float kUiInitialDt = 1.0f / 60.0f;

float original_frames();

struct FrameTiming {
    // Amount of time elapsed in seconds since the last advance
    float dt;
    // Whether interpolation is active
    bool interpolating;
    // Run simulation and presentation separately (for interpolation or time scaling)
    bool separatePresentation;
    // Number of simulation ticks to run
    int numSimTicks;
    // Changes whenever presentation history must be discarded and re-anchored.
    uint64_t presentationEpoch;
};
extern FrameTiming g_frameTiming;

void initialize();
void reset();
const FrameTiming& advance();
void begin_sim_tick();
void commit_sim_tick();
float sample_interpolation_step();

bool is_sim_frame();
bool is_presentation_frame();

double sample_time();
float consume_interval(double& lastSample);

// Two-pass stereo paints every presented frame twice, once per eye, and the
// draw phase is where presentation-rate animation advances: by a per-frame
// step (original_frames()) or by time elapsed since its last sample
// (sample_time() / consume_interval()). Painted twice, the per-frame kind
// stepped twice -- double speed, with the second eye always one step ahead of
// the first -- and the elapsed-time kind kept the right speed but still gave
// the second eye a slightly later instant, so the same HUD element could differ
// in position, scale or alpha between the eyes.
//
// Bracket the eye loop with this. From First to Single every sample_time() and
// sample_interpolation_step() returns the one instant captured at First, so
// both eyes read one clock; during Repeat original_frames() is additionally 0,
// so per-frame accumulators advance exactly once per presented frame.
enum class PaintPass {
    Single, // not in an eye loop: live clock, normal step
    First,  // first eye: clock pinned to now, normal step
    Repeat, // later eye: same pinned clock, zero step
};
void set_paint_pass(PaintPass pass);

// Sets the effective simulation rate through the game clock time scale.
void set_sim_rate(float hz);
float get_sim_rate();

}  // namespace dusk::game_clock
