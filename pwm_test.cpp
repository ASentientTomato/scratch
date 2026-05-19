// pwm_brightness_test_compat.cpp
//
// SCAMP5 PWM brightness variability test -- compatibility version.
//
// Replace the contents of your chosen example .cpp file with this.
// Keep the function name at the bottom matching whatever scamp5_main.cpp calls.
//
// This version deliberately avoids newer helper calls such as:
//   scamp5_get_image(...)
//   scamp5_global_sum_fast(...)
//   scamp5_read_areg(...)
//
// It uses:
//   rpix()
//   get_image(A)
//   scamp5_global_sum_16(A, uint8_t*)
//   scamp5_output_image(A, display)

#include <vs_scamp5.hpp>
#include <scamp5_kernel_api.hpp>
#include <scamp5_kernel_api_macro_analog.hpp>
#include <scamp5_api_analog.hpp>
#include <scamp5_output.hpp>
#include <stdint.h>

// -----------------------------------------------------------------------------
// SCAMP5 registers
// -----------------------------------------------------------------------------

using namespace SCAMP5_PE;

// -----------------------------------------------------------------------------
// Settings
// -----------------------------------------------------------------------------

static const int MAX_SAMPLES = 256;

static int16_t g_trace[MAX_SAMPLES];

// Your repo's scamp5_global_sum_16 expects this buffer.
static uint8_t g_sum16_buffer[16];

// -----------------------------------------------------------------------------
// GUI state
// -----------------------------------------------------------------------------

static volatile int g_exposure_us = 50000;   // start long: 50 ms
static volatile int g_samples     = 128;
static volatile int g_gap_us      = 0;
static volatile int g_emit_csv    = 0;
static volatile int g_live_view   = 1;
static volatile int g_run_burst   = 0;

static vs_handle g_image_display;
static vs_handle g_trace_display;

// -----------------------------------------------------------------------------
// Helpers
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
//
// This is intentionally written using kernel begin/end, because that is the
// style used in the stock SCAMP examples and avoids scamp5_kernel object issues.

static void reset_pix()
{
    scamp5_kernel_begin();
        rpix();          // reset PIX / clear integration
    scamp5_kernel_end();
}

static void capture_pix_to_A(uint32_t exposure_us)
{
    // Begin from a clean exposure state.
    reset_pix();

    // Explicit exposure window.
    vs_wait(exposure_us);

    // Capture the exposure into A.
    // get_image(A) gives a half-range positive image and resets PIX.
    scamp5_kernel_begin();
        get_image(A);
    scamp5_kernel_end();
}

static uint32_t measure_A_sum16()
{
    // Your installed API expects a uint8_t* as second argument.
    return (uint32_t)scamp5_global_sum_16(A, g_sum16_buffer);
}

// -----------------------------------------------------------------------------
// Live diagnostic frame
// -----------------------------------------------------------------------------

static void run_live_frame()
{
    uint32_t exposure_us = (uint32_t)clamp_int(g_exposure_us, 1, 200000);

    capture_pix_to_A(exposure_us);

    uint32_t sum16 = measure_A_sum16();

    scamp5_output_image(A, g_image_display);

    static int counter = 0;
    counter++;

    if ((counter % 30) == 0) {
        vs_post_text(
            "LIVE exposure_us=%lu sum16=%lu\n",
            (unsigned long)exposure_us,
            (unsigned long)sum16
        );
    }
}

// -----------------------------------------------------------------------------
// Burst measurement
// -----------------------------------------------------------------------------

static void run_pwm_brightness_burst(uint32_t exposure_us, int n, uint32_t gap_us)
{
    n = clamp_int(n, 8, MAX_SAMPLES);

    uint32_t min_v = 0xffffffffu;
    uint32_t max_v = 0;
    uint64_t sum_v = 0;
    uint64_t sumsq_v = 0;

    vs_post_text("\n--- PWM brightness burst ---\n");
    vs_post_text(
        "exposure_us=%lu, samples=%d, gap_us=%lu\n",
        (unsigned long)exposure_us,
        n,
        (unsigned long)gap_us
    );

    // Discard one sample.
    capture_pix_to_A(exposure_us);
    (void)measure_A_sum16();

    for (int i = 0; i < n; ++i) {
        capture_pix_to_A(exposure_us);

        uint32_t v = measure_A_sum16();

        // Defensive clamp for plotting/storage.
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

    // Show final captured image.
    scamp5_output_image(A, g_image_display);

    // Send scalar trace to line plot.
    vs_post_set_channel(g_trace_display);
    vs_post_int16(g_trace, 1, n);

    uint64_t n_u = (uint64_t)n;

    // variance = E[x^2] - E[x]^2
    //          = (n * sumsq - sum^2) / n^2
    uint64_t variance_num = 0;

    if (n_u * sumsq_v >= sum_v * sum_v) {
        variance_num = n_u * sumsq_v - sum_v * sum_v;
    }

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
            "WARNING: mean is zero. Either the image capture is black, "
            "or this repo's scamp5_global_sum_16 return value is not the brightness scalar.\n"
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
// Rename this function if scamp5_main.cpp expects a different example name.
//
// Since you said you replaced example 4 - image thresholding, I have used:
//
//     example_4_image_thresholding()
//
// If your scamp5_main.cpp calls a differently named function, keep that name.

void example_4_image_thresholding()
{
    vs_gui_set_info(
        "PWM brightness variability test. "
        "Use live view first. Then run burst and inspect mean/std/CV/p2p."
    );

    g_image_display = vs_gui_add_display("live A image", 0, 0, 2, "preset_raw");

    g_trace_display = vs_gui_add_display("brightness trace", 0, 2, 2);
    vs_gui_set_lineplot(g_trace_display, 0, 4096, 0);

    vs_gui_add_slider_latched("exposure us", 1, 200000, g_exposure_us, &g_exposure_us);
    vs_gui_add_slider_latched("samples", 8, MAX_SAMPLES, g_samples, &g_samples);
    vs_gui_add_slider_latched("gap us", 0, 20000, g_gap_us, &g_gap_us);

    vs_gui_add_switch("live view", true, &g_live_view);
    vs_gui_add_switch("emit CSV", false, &g_emit_csv);
    vs_gui_add_switch("run burst", false, &g_run_burst);

    vs_on_gui_connect([] {
        vs_gui_push_items();

        vs_post_text("\nPWM brightness test ready.\n");
        vs_post_text("Start with live view ON, exposure_us=50000.\n");
        vs_post_text("Under a torch, live A image should become non-black and LIVE sum16 should be nonzero.\n");
        vs_post_text("Then lower exposure_us to 1000, 500, 200, 100 and run bursts.\n");
    });

    while (1) {
        vs_frame_loop_control();

        if (g_run_burst) {
            g_run_burst = 0;

            uint32_t exposure_us = (uint32_t)clamp_int(g_exposure_us, 1, 200000);
            uint32_t gap_us      = (uint32_t)clamp_int(g_gap_us, 0, 20000);
            int n                = clamp_int(g_samples, 8, MAX_SAMPLES);

            run_pwm_brightness_burst(exposure_us, n, gap_us);
        } else if (g_live_view) {
            run_live_frame();
        }
    }
}