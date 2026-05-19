// pwm_brightness_test.cpp
//
// SCAMP5 PWM lighting variability test.
//
// Goal:
//   Run many short explicit exposures on-chip, reduce each frame to a scalar
//   brightness value, and only stream the scalar trace back to the host.
//
// Usage:
//   1. Build/flash as an M0 SCAMP5 program.
//   2. Open Scamp Host.
//   3. Set "exposure us".
//   4. Toggle "run burst".
//   5. Read CV / peak-to-peak stats in the text log.
//   6. Optionally enable "emit CSV" to dump the scalar trace to the text log.
//
// Notes:
//   - exposure_us = 100  => 10,000 fps-equivalent exposure window
//   - exposure_us = 1000 => 1,000 fps-equivalent exposure window
//   - The actual burst period is exposure_us + chip/kernel/global-sum overhead.
//   - That is fine for this test: the exposure window is what matters for
//     photometric-stereo brightness variability.

#include <vs_scamp5.hpp>
#include <stdint.h>

// -----------------------------------------------------------------------------
// User-adjustable compile-time settings
// -----------------------------------------------------------------------------

static const int MAX_SAMPLES = 256;

// If your Scamp Host line plot clips the trace, either reduce MAX_SAMPLES
// or increase "vector_data_length" in host_config.json.
static int16_t g_trace[MAX_SAMPLES];

// -----------------------------------------------------------------------------
// GUI state
// -----------------------------------------------------------------------------

static volatile int g_exposure_us = 100;   // 100 us = 10,000 fps-equivalent exposure
static volatile int g_samples     = 256;
static volatile int g_gap_us      = 0;     // optional idle gap between samples
static volatile int g_emit_csv    = 0;
static volatile int g_run_burst   = 0;

static vs_handle g_trace_display;

// -----------------------------------------------------------------------------
// SCAMP5 kernels
// -----------------------------------------------------------------------------

static scamp5_kernel k_reset_pix([] {
    using namespace scamp5_kernel_api;
    respix();          // Explicitly clear PIX before a timed exposure.
});

static scamp5_kernel k_capture_to_A([] {
    using namespace scamp5_kernel_api;
    get_image(A);      // A := half-range image [0, 127], then reset PIX.
});

// -----------------------------------------------------------------------------
// Small integer helpers
// -----------------------------------------------------------------------------

static int clamp_int(int x, int lo, int hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

// Integer sqrt for uint64_t, avoids relying on floating-point printf/libm.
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
    vs_post_text("%s%lu.%02lu",
                 label,
                 (unsigned long)(x100 / 100),
                 (unsigned long)(x100 % 100));
}

static void post_percent_3(const char *label, uint32_t pct_x1000)
{
    vs_post_text("%s%lu.%03lu%%",
                 label,
                 (unsigned long)(pct_x1000 / 1000),
                 (unsigned long)(pct_x1000 % 1000));
}

// -----------------------------------------------------------------------------
// Core measurement
// -----------------------------------------------------------------------------

static void run_pwm_brightness_burst(uint32_t exposure_us, int n, uint32_t gap_us)
{
    n = clamp_int(n, 8, MAX_SAMPLES);

    uint32_t min_v = 0xffffffffu;
    uint32_t max_v = 0;
    uint64_t sum_v = 0;
    uint64_t sumsq_v = 0;

    vs_post_text("\n--- PWM brightness burst ---\n");
    vs_post_text("exposure_us=%lu, samples=%d, gap_us=%lu\n",
                 (unsigned long)exposure_us,
                 n,
                 (unsigned long)gap_us);

    // First execution compiles the kernels; do this before the timed burst.
    scamp5_launch_kernel(k_reset_pix);
    vs_wait(exposure_us);
    scamp5_launch_kernel(k_capture_to_A);

    // One extra discard sample to start from a clean, settled state.
    scamp5_launch_kernel(k_reset_pix);
    vs_wait(exposure_us);
    scamp5_launch_kernel(k_capture_to_A);
    (void)scamp5_global_sum_16(A, true);

    for (int i = 0; i < n; ++i) {
        // Explicit exposure:
        //   reset PIX -> wait exposure_us -> capture exposure into A
        scamp5_launch_kernel(k_reset_pix);
        vs_wait(exposure_us);
        scamp5_launch_kernel(k_capture_to_A);

        // Whole-frame scalar brightness, calibrated to [0, 4080].
        uint32_t v = scamp5_global_sum_16(A, true);

        if (v > 32767u) {
            v = 32767u; // defensive; calibrated global_sum_16 should not exceed 4080
        }

        g_trace[i] = (int16_t)v;

        if (v < min_v) min_v = v;
        if (v > max_v) max_v = v;

        sum_v += v;
        sumsq_v += ((uint64_t)v) * ((uint64_t)v);

        // Optional inter-sample gap. This can help test phase sensitivity by
        // changing the sampling period relative to the LED PWM period.
        if (gap_us > 0) {
            vs_wait(gap_us);
        }
    }

    // Send vector trace to the line plot display.
    vs_post_set_channel(g_trace_display);
    vs_post_int16(g_trace, 1, n);

    // Fixed-point stats:
    //
    // mean = sum / n
    // variance = E[x^2] - E[x]^2
    //          = (n * sumsq - sum^2) / n^2
    //
    // std_x100 = 100 * sqrt(variance)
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

    vs_post_text("min=%lu, max=%lu, range=%lu\n",
                 (unsigned long)min_v,
                 (unsigned long)max_v,
                 (unsigned long)(max_v - min_v));

    post_fixed_2("mean=", mean_x100);
    vs_post_text(", ");
    post_fixed_2("std=", std_x100);
    vs_post_text(", ");
    post_percent_3("CV=", cv_pct_x1000);
    vs_post_text(", ");
    post_percent_3("p2p/mean=", p2p_pct_x1000);
    vs_post_text("\n");

    if (max_v > 4000u) {
        vs_post_text("WARNING: brightness is close to global_sum_16 saturation. "
                     "Reduce exposure or LED intensity.\n");
    }

    if (mean_x100 < 500u) {
        vs_post_text("WARNING: mean brightness is very low. "
                     "Increase exposure or LED intensity for a cleaner test.\n");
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
// Main
// -----------------------------------------------------------------------------

int main()
{
    vs_init();

    vs_gui_set_info(
        "PWM brightness variability test\n"
        "Set exposure_us, toggle run_burst, inspect CV and p2p/mean."
    );

    g_trace_display = vs_gui_add_display("brightness trace", 0, 0, 2);
    vs_gui_set_lineplot(g_trace_display, 0, 4096);

    vs_gui_add_slider_latched("exposure us", 20, 2000, g_exposure_us, &g_exposure_us);
    vs_gui_add_slider_latched("samples", 8, MAX_SAMPLES, g_samples, &g_samples);
    vs_gui_add_slider_latched("gap us", 0, 2000, g_gap_us, &g_gap_us);
    vs_gui_add_switch("emit CSV", false, &g_emit_csv);
    vs_gui_add_switch("run burst", false, &g_run_burst);

    vs_on_gui_connect([] {
        vs_gui_push_items();
        vs_post_text("PWM brightness test ready.\n");
        vs_post_text("Suggested first runs: exposure_us = 100, 200, 500, 1000.\n");
        vs_post_text("Use constant-current light first as baseline, then PWM LED.\n");
    });

    while (1) {
        // Required once per outer frame loop for host GUI interaction.
        vs_frame_loop_control();

        if (g_run_burst) {
            // Local one-shot behaviour. The host switch may visually remain on,
            // but this prevents repeated bursts unless the host sends a new update.
            g_run_burst = 0;

            uint32_t exposure_us = (uint32_t)clamp_int(g_exposure_us, 1, 100000);
            uint32_t gap_us      = (uint32_t)clamp_int(g_gap_us, 0, 100000);
            int n                = clamp_int(g_samples, 8, MAX_SAMPLES);

            run_pwm_brightness_burst(exposure_us, n, gap_us);
        }
    }

    return 0;
}