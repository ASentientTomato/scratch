// pwm_brightness_test.cpp
//
// SCAMP5 PWM lighting variability test.
//
// Intended use:
//   - Replace one existing SCAMP example .cpp file with this.
//   - Keep the example function name that scamp5_main.cpp expects.
//   - Uncomment/call that example from scamp5_main.cpp as usual.
//
// What it does:
//   1. Explicitly resets PIX.
//   2. Waits exposure_us.
//   3. Captures PIX into A/B using scamp5_get_image(B, A, gain).
//      B = full-range image.
//      A = half-range positive image.
//   4. Shows A as a live diagnostic image.
//   5. During a burst, reduces each capture to one scalar using
//      scamp5_global_sum_fast(A).
//   6. Sends the scalar trace and prints mean/std/CV/p2p.
//
// Important:
//   This is a diagnostic version. Once this works, we can swap the scalar
//   measurement to a higher-resolution/global-sum method if needed.

#include <vs_scamp5.hpp>
#include <stdint.h>

// -----------------------------------------------------------------------------
// Register aliases
// -----------------------------------------------------------------------------

using SCAMP5_PE::A;
using SCAMP5_PE::B;

// -----------------------------------------------------------------------------
// Compile-time settings
// -----------------------------------------------------------------------------

static const int MAX_SAMPLES = 256;

static int16_t g_trace[MAX_SAMPLES];

// -----------------------------------------------------------------------------
// GUI state
// -----------------------------------------------------------------------------

static volatile int g_exposure_us = 50000;   // start with 50 ms for debugging
static volatile int g_samples     = 128;
static volatile int g_gap_us      = 0;
static volatile int g_gain        = 5;       // debug gain; valid range is usually 0..5
static volatile int g_emit_csv    = 0;
static volatile int g_run_burst   = 0;
static volatile int g_live_view   = 1;

// Displays
static vs_handle g_image_display;
static vs_handle g_trace_display;

// -----------------------------------------------------------------------------
// SCAMP5 kernel: reset PIX
// -----------------------------------------------------------------------------

static scamp5_kernel k_reset_pix([] {
    using namespace scamp5_kernel_api;
    rpix();   // reset PIX / clear light integration
});

// -----------------------------------------------------------------------------
// Small helpers
// -----------------------------------------------------------------------------

static int clamp_int(int x, int lo, int hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

static uint32_t isqrt_u64(uint64_t x)
{
    uint64_t op = x;
    uint64_t res = 0;
    uint64_t one = ((uint64_t)1) << 62;

    while (one > op) {
        one >>= 2;
    }

    while (one != 0) {
        if (op >= res + one) {
            op -= res + one;
            res = (res >> 1) + one;
        } else {
            res >>= 1;
        }
        one >>= 2;
    }

    return (uint32_t)res;
}

static void post_fixed_2(const char *label, uint32_t x100)
{
    vs_post_text(
        "%s%lu.%02lu",
        label,
        (unsigned long)(x100 / 100),
        (unsigned long)(x100 % 100)
    );
}

static void post_percent_3(const char *label, uint32_t pct_x1000)
{
    vs_post_text(
        "%s%lu.%03lu%%",
        label,
        (unsigned long)(pct_x1000 / 1000),
        (unsigned long)(pct_x1000 % 1000)
    );
}

// -----------------------------------------------------------------------------
// Explicit exposure capture
// -----------------------------------------------------------------------------

static void capture_explicit_to_A(uint32_t exposure_us, int gain)
{
    gain = clamp_int(gain, 0, 5);

    // Start a clean exposure.
    scamp5_launch_kernel(k_reset_pix);

    // Exposure window.
    vs_wait(exposure_us);

    // Capture current PIX exposure:
    //   B = full range [-128, 127]
    //   A = half range [0, 127]
    //
    // This also resets PIX after capture.
    scamp5_get_image(B, A, gain);
}

static uint32_t measure_brightness_fast()
{
    // Approximate whole-plane brightness.
    // Range is uint8_t-like, normally 0..255.
    return (uint32_t)scamp5_global_sum_fast(A);
}

static void output_live_image()
{
    // Full-size AREG output. This is intentionally not used during the burst.
    scamp5_output_image(A, g_image_display);
}

// -----------------------------------------------------------------------------
// One-frame live diagnostic
// -----------------------------------------------------------------------------

static void run_one_live_frame()
{
    uint32_t exposure_us = (uint32_t)clamp_int(g_exposure_us, 1, 200000);
    int gain = clamp_int(g_gain, 0, 5);

    capture_explicit_to_A(exposure_us, gain);

    uint8_t centre = scamp5_read_areg(A, 128, 128);
    uint32_t fast  = measure_brightness_fast();

    output_live_image();

    // Do not spam the log every frame. This is only printed when live view is on
    // and the frame loop runs; comment it out if too noisy.
    static int counter = 0;
    counter++;
    if ((counter % 30) == 0) {
        vs_post_text(
            "LIVE exposure_us=%lu gain=%d centre=%u fast=%lu\n",
            (unsigned long)exposure_us,
            gain,
            (unsigned int)centre,
            (unsigned long)fast
        );
    }
}

// -----------------------------------------------------------------------------
// Burst measurement
// -----------------------------------------------------------------------------

static void run_pwm_brightness_burst(uint32_t exposure_us, int n, uint32_t gap_us, int gain)
{
    n = clamp_int(n, 8, MAX_SAMPLES);
    gain = clamp_int(gain, 0, 5);

    uint32_t min_v = 0xffffffffu;
    uint32_t max_v = 0;
    uint64_t sum_v = 0;
    uint64_t sumsq_v = 0;

    vs_post_text("\n--- PWM brightness burst ---\n");
    vs_post_text(
        "exposure_us=%lu, samples=%d, gap_us=%lu, gain=%d\n",
        (unsigned long)exposure_us,
        n,
        (unsigned long)gap_us,
        gain
    );

    // Warm-up / discard sample.
    capture_explicit_to_A(exposure_us, gain);
    (void)measure_brightness_fast();

    for (int i = 0; i < n; ++i) {
        capture_explicit_to_A(exposure_us, gain);

        uint32_t v = measure_brightness_fast();

        if (v > 32767u) {
            v = 32767u;
        }

        g_trace[i] = (int16_t)v;

        if (v < min_v) min_v = v;
        if (v > max_v) max_v = v;

        sum_v += v;
        sumsq_v += ((uint64_t)v) * ((uint64_t)v);

        if (gap_us > 0) {
            vs_wait(gap_us);
        }
    }

    // Show the final captured image after the burst.
    output_live_image();

    // Send scalar trace to the plot display.
    vs_post_set_channel(g_trace_display);
    vs_post_int16(g_trace, 1, n);

    // Fixed-point stats:
    //
    // variance = E[x^2] - E[x]^2
    //          = (n * sumsq - sum^2) / n^2
    //
    uint64_t n_u = (uint64_t)n;
    uint64_t variance_num = n_u * sumsq_v - sum_v * sum_v;

    uint32_t mean_x100 = (uint32_t)((sum_v * 100u + n_u / 2u) / n_u);
    uint32_t std_x100  = (uint32_t)(isqrt_u64(variance_num * 10000u) / n_u);

    uint32_t cv_ppm = 0;
    if (mean_x100 > 0) {
        cv_ppm = (uint32_t)(((uint64_t)std_x100 * 1000000u + mean_x100 / 2u) / mean_x100);
    }

    uint32_t p2p_ppm = 0;
    if (sum_v > 0) {
        uint64_t range_v = (uint64_t)(max_v - min_v);
        p2p_ppm = (uint32_t)((range_v * n_u * 1000000u + sum_v / 2u) / sum_v);
    }

    uint32_t cv_pct_x1000  = (cv_ppm + 5u) / 10u;
    uint32_t p2p_pct_x1000 = (p2p_ppm + 5u) / 10u;

    vs_post_text(
        "min=%lu, max=%lu, range=%lu\n",
        (unsigned long)min_v,
        (unsigned long)max_v,
        (unsigned long)(max_v - min_v)
    );

    post_fixed_2("mean=", mean_x100);
    vs_post_text(", ");
    post_fixed_2("std=", std_x100);
    vs_post_text(", ");
    post_percent_3("CV=", cv_pct_x1000);
    vs_post_text(", ");
    post_percent_3("p2p/mean=", p2p_pct_x1000);
    vs_post_text("\n");

    if (mean_x100 == 0) {
        vs_post_text(
            "WARNING: mean is zero. The capture path is still not seeing light.\n"
            "Try exposure_us=100000, gain=5, torch directly at the sensor, and check the live image.\n"
        );
    } else if (max_v >= 250u) {
        vs_post_text(
            "WARNING: fast brightness is close to saturation. Reduce exposure, gain, or light intensity.\n"
        );
    } else if (mean_x100 < 500u) {
        vs_post_text(
            "WARNING: brightness is very low. Increase exposure, gain, or light intensity.\n"
        );
    }

    if (g_emit_csv) {
        vs_post_text("CSV_BEGIN,index,brightness\n");
        for (int i = 0; i < n; ++i) {
            vs_post_text("CSV,%d,%d\n", i, (int)g_trace[i]);
        }
        vs_post_text("CSV_END\n");
    }

    vs_post_text("--- burst complete ---\n");
}

// -----------------------------------------------------------------------------
// Example entry point
// -----------------------------------------------------------------------------
//
// IMPORTANT:
// If your existing example function has a different name, rename this function
// to match the name called from scamp5_main.cpp.
//
// For example, if scamp5_main.cpp calls:
//
//     example_4_image_thresholding();
//
// then this function must be:
//
//     void example_4_image_thresholding()
//
// I have used that name below because that is the example you mentioned.

void example_4_image_thresholding()
{
    vs_gui_set_info(
        "PWM brightness variability test. "
        "Use live view first. Then run burst and inspect mean/std/CV/p2p."
    );

    g_image_display = vs_gui_add_display("live A image", 0, 0, 2, "preset_raw");

    g_trace_display = vs_gui_add_display("brightness trace", 0, 2, 2);
    vs_gui_set_lineplot(g_trace_display, 0, 255, 0);

    vs_gui_add_slider_latched("exposure us", 1, 200000, g_exposure_us, &g_exposure_us);
    vs_gui_add_slider_latched("samples", 8, MAX_SAMPLES, g_samples, &g_samples);
    vs_gui_add_slider_latched("gap us", 0, 20000, g_gap_us, &g_gap_us);
    vs_gui_add_slider_latched("gain", 0, 5, g_gain, &g_gain);

    vs_gui_add_switch("live view", true, &g_live_view);
    vs_gui_add_switch("emit CSV", false, &g_emit_csv);
    vs_gui_add_switch("run burst", false, &g_run_burst);

    vs_on_gui_connect([] {
        vs_gui_push_items();

        vs_post_text("\nPWM brightness test ready.\n");
        vs_post_text("Start with live view ON, exposure_us=50000, gain=5.\n");
        vs_post_text("You should see a non-black live A image under a torch.\n");
        vs_post_text("Then lower exposure_us to 1000, 500, 200, 100 and run bursts.\n");
        vs_post_text("Scalar used for this diagnostic: scamp5_global_sum_fast(A), range roughly 0..255.\n");
    });

    while (1) {
        vs_frame_loop_control();

        if (g_run_burst) {
            g_run_burst = 0;

            uint32_t exposure_us = (uint32_t)clamp_int(g_exposure_us, 1, 200000);
            uint32_t gap_us      = (uint32_t)clamp_int(g_gap_us, 0, 20000);
            int n                = clamp_int(g_samples, 8, MAX_SAMPLES);
            int gain             = clamp_int(g_gain, 0, 5);

            run_pwm_brightness_burst(exposure_us, n, gap_us, gain);
        } else if (g_live_view) {
            run_one_live_frame();
        }
    }
}