//MIT License
//
//Copyright (c) 2018 tvelliott
//
//Permission is hereby granted, free of charge, to any person obtaining a copy
//of this software and associated documentation files (the "Software"), to deal
//in the Software without restriction, including without limitation the rights
//to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
//copies of the Software, and to permit persons to whom the Software is
//furnished to do so, subject to the following conditions:
//
//The above copyright notice and this permission notice shall be included in all
//copies or substantial portions of the Software.
//
//THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
//IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
//FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
//AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
//LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
//OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
//SOFTWARE.

// Single CW (continuous wave) tone for carrier frequency offset estimation.
//
// TX side: cw_tone_get_tx_samples() fills a buffer with CW_TONE_LEN samples
// of a tone at Fs/4 (0.25 cycles/sample = 350 kHz at 1.4 MHz) followed by
// CW_TONE_GUARD zero samples.  The tone is offset from DC to avoid carrier
// leakage in the AD9361 direct-conversion receiver.  A guard interval of
// zeros separates the CW tone from the OFDM preamble.
//
// RX side: cw_tone_execute() processes one sample at a time.  It maintains a
// circular buffer of CW_TONE_LEN samples and computes a lag-CW_TONE_HALF
// autocorrelation.  A pure tone produces |R(D)|/(P/2) ~ 1.0; when this metric
// exceeds CW_TONE_CORR_THRESH the tone is declared detected and the CFO is
// estimated from the autocorrelation phase:
//   cfo = arg(R(D)) / (2*pi*D)   cycles/sample
//
// At CW_TONE_FREQ = 0.25 cyc/samp, the tone frequency is invisible to both
// estimation stages because 0.25*4 = 1 and 0.25*64 = 16 are integers, so
// exp(j*2*pi*f_tone*lag) = 1 for both lags.  The estimator naturally outputs
// the true CFO with no bias or adjustment needed.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <complex.h>

#include "ofdm_conf.h"
#include "cw_tone.h"

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

#define CW_TONE_LEN          128
#define CW_TONE_HALF         (CW_TONE_LEN / 2)
#define CW_TONE_COARSE_LAG   4
#define CW_TONE_CORR_THRESH  0.85f
#define CW_TONE_PWR_THRESH   1e-6f
#define CW_TONE_FREQ         0.25f   // cycles/sample (Fs/4 = 350 kHz at 1.4 MHz)
#define CW_TONE_GUARD        16      // zero-sample guard between CW tone and OFDM preamble

// Pre-computed constants for the per-sample metric check.  power_scaled =
// cw_power * (coarse_pairs / CW_TONE_LEN); the threshold check is squared
// to avoid sqrtf and division on every sample.
#define CW_POWER_SCALE_RATIO ((float)(CW_TONE_LEN - CW_TONE_COARSE_LAG) / (float)CW_TONE_LEN)
#define CW_TONE_CORR_THRESH_SQ (CW_TONE_CORR_THRESH * CW_TONE_CORR_THRESH)

// ---------------------------------------------------------------------------
// Module state
// ---------------------------------------------------------------------------

static float complex cw_buf[CW_TONE_LEN];
static int           cw_buf_idx;
static int           cw_sample_count;
static float         cw_cfo_est;
static float         cw_peak_metric;
static int           cw_detected;      // latch: once detected, stop until reset

// Sliding-window accumulators — updated incrementally per sample (O(1))
// instead of recomputing the full sum each time (O(N)).
static float complex cw_autocorr;      // lag-CW_TONE_COARSE_LAG autocorrelation
static float         cw_power;         // total power in the buffer

static float         cw_noise_power;   // last valid mean power (linear), survives reset
// Detection waits for the window to fill with tone.  With thermal noise far
// below the tone, |R|/P crosses the threshold when only ~10% of the window
// holds tone, and an estimate taken there (lag-64 over a mostly empty
// window) is off by kHz.  After the crossing the detector "arms" and keeps
// sliding while window power is still rising (more tone entering), then
// estimates once power plateaus or starts to fall (guard zeros entering).
#define CW_TONE_STALL        8                              // samples without power growth
#define CW_TONE_ARM_MAX      (CW_TONE_LEN + CW_TONE_GUARD)  // give up waiting after this
#define CW_TONE_METRIC_MAX   1.05f   // tone+noise can't exceed 1; OFDM data can
// The estimate steers the receiver (ofdm_rx.c de-rotates the frame by it and
// only then runs the frame synchronizer), so a detection is only reported
// when the window really holds a tone end to end:
//  - the sliding sums are recomputed exactly from the buffer first.  They
//    are float running sums, and after a strong signal their rounding
//    residue can dwarf a weak one;
//  - the lag-64 correlation must be coherent too.  A window the tone has
//    only partly entered passes the lag-4 test but not this one.
#define CW_TONE_FINE_THRESH  0.70f
#define CW_TONE_RESYNC       2048    // samples between exact recomputations
static int           cw_resync_count;
static int           cw_armed;
static int           cw_armed_count;
static int           cw_stall;
static float         cw_power_max;

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////
void cw_tone_init(void)
{
    fprintf(stderr, "\n[cw_tone] init: tone_len=%d guard=%d freq=%.2f coarse_lag=%d fine_lag=%d thresh=%.2f",
            CW_TONE_LEN, CW_TONE_GUARD, CW_TONE_FREQ, CW_TONE_COARSE_LAG, CW_TONE_HALF, CW_TONE_CORR_THRESH);
    memset(cw_buf, 0, sizeof(cw_buf));
    cw_buf_idx     = 0;
    cw_sample_count = 0;
    cw_cfo_est     = 0.0f;
    cw_peak_metric = 0.0f;
    cw_detected    = 0;
    cw_autocorr    = 0.0f + 0.0f * _Complex_I;
    cw_power       = 0.0f;
    cw_noise_power = 0.0f;
    cw_armed       = 0;
    cw_resync_count = 0;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////
void cw_tone_reset(void)
{
    memset(cw_buf, 0, sizeof(cw_buf));
    cw_buf_idx     = 0;
    cw_sample_count = 0;
    cw_cfo_est     = 0.0f;
    cw_peak_metric = 0.0f;
    cw_detected    = 0;
    cw_autocorr    = 0.0f + 0.0f * _Complex_I;
    cw_power       = 0.0f;
    cw_armed       = 0;
    cw_resync_count = 0;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
// Recompute the sliding sums exactly from the (full) buffer: total power and
// the circular lag-CW_TONE_COARSE_LAG autocorrelation the per-sample update
// maintains.
////////////////////////////////////////////////////////////////////////////////////////////////////////
static void cw_tone_resync(void)
{
    int n;
    float power = 0.0f;
    float complex autocorr = 0.0f + 0.0f * _Complex_I;

    for (n = 0; n < CW_TONE_LEN; n++) {
        float complex late = cw_buf[(n + CW_TONE_COARSE_LAG) % CW_TONE_LEN];
        power    += crealf(cw_buf[n]) * crealf(cw_buf[n]) + cimagf(cw_buf[n]) * cimagf(cw_buf[n]);
        autocorr += late * conjf(cw_buf[n]);
    }
    cw_power = power;
    cw_autocorr = autocorr;
    cw_resync_count = 0;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
// Process one incoming IQ sample.
//
// Maintains a circular buffer of CW_TONE_LEN samples.  Once the buffer is
// full, computes the lag-CW_TONE_HALF autocorrelation R and total power P.
// If the normalized metric |R|/(P/2) exceeds threshold, the tone is detected
// and CFO is estimated from arg(R).
//
// Returns 1 if tone detected, 0 otherwise.
////////////////////////////////////////////////////////////////////////////////////////////////////////
int cw_tone_execute(float complex sample)
{
    int n;

    // Once detected, stop correlating until cw_tone_reset() re-arms.
    // This prevents noise false-positives from continuously setting the NCO.
    if (cw_detected)
        return 0;

    // The new sample will overwrite cw_buf[cw_buf_idx].  Save the old value
    // so we can subtract its contributions from the sliding accumulators.
    float complex old_sample = cw_buf[cw_buf_idx];

    cw_buf[cw_buf_idx] = sample;

    if (cw_sample_count < CW_TONE_LEN) {
        // Still filling the buffer — build up accumulators incrementally.
        cw_sample_count++;
        cw_power += crealf(sample) * crealf(sample) + cimagf(sample) * cimagf(sample);

        if (cw_sample_count >= CW_TONE_COARSE_LAG + 1) {
            // We have at least lag+1 samples, so a new coarse pair exists.
            int idx_early = (cw_buf_idx - CW_TONE_COARSE_LAG + CW_TONE_LEN) % CW_TONE_LEN;
            cw_autocorr += sample * conjf(cw_buf[idx_early]);
        }

        cw_buf_idx = (cw_buf_idx + 1) % CW_TONE_LEN;
        return 0;
    }

    // --- Sliding-window update (O(1) per sample) ---
    //
    // The circular buffer is full.  The new sample at position cw_buf_idx
    // replaces old_sample.  Update power and coarse autocorrelation by
    // subtracting contributions from old_sample and adding new ones.

    // Power: subtract old, add new
    cw_power -= crealf(old_sample) * crealf(old_sample) + cimagf(old_sample) * cimagf(old_sample);
    cw_power += crealf(sample) * crealf(sample) + cimagf(sample) * cimagf(sample);

    // Coarse autocorrelation: R = sum of buf[n+lag] * conj(buf[n])
    // Replacing buf[idx] with `sample` changes two pairs:
    //   (a) buf[idx] is the "late" element:  buf[idx] * conj(buf[idx - lag])
    //   (b) buf[idx] is the "early" element: buf[idx + lag] * conj(buf[idx])
    // The four-term update telescopes via a shared difference:
    //   ΔR = (sample - old)·conj(buf_early) + buf_late·conj(sample - old)
    // halving the complex-multiply count from 4 to 2.
    int idx_early_a = (cw_buf_idx - CW_TONE_COARSE_LAG + CW_TONE_LEN) % CW_TONE_LEN;
    int idx_late_b  = (cw_buf_idx + CW_TONE_COARSE_LAG) % CW_TONE_LEN;

    float complex diff = sample - old_sample;
    cw_autocorr += diff * conjf(cw_buf[idx_early_a])
                 + cw_buf[idx_late_b] * conjf(diff);

    cw_buf_idx = (cw_buf_idx + 1) % CW_TONE_LEN;

    if (++cw_resync_count >= CW_TONE_RESYNC)
        cw_tone_resync();

    // Latch raw power for noise floor getter (log10f deferred to read time).
    cw_noise_power = cw_power;

    // --- Stage 1: Coarse detection from sliding accumulators ---
    if (cw_power < CW_TONE_PWR_THRESH)
        return 0;

    // Squared threshold: |R|/P_s >= thresh  <=>  |R|^2 >= (thresh*P_s)^2.
    // Avoids sqrtf and division on every sample.
    float power_scaled = cw_power * CW_POWER_SCALE_RATIO;
    float corr_sq = crealf(cw_autocorr) * crealf(cw_autocorr)
                  + cimagf(cw_autocorr) * cimagf(cw_autocorr);
    float thresh_sq = CW_TONE_CORR_THRESH_SQ * power_scaled * power_scaled;

    int above = corr_sq >= thresh_sq;

    if (!cw_armed) {
        if (!above)
            return 0;
        if (corr_sq > CW_TONE_METRIC_MAX * CW_TONE_METRIC_MAX * power_scaled * power_scaled)
            return 0;
        cw_armed       = 1;
        cw_armed_count = 0;
        cw_stall       = 0;
        cw_power_max   = cw_power;
        return 0;
    }

    // Armed: wait while the tone is still filling the window.
    cw_armed_count++;
    if (cw_power > cw_power_max * (1.0f + 0.5f / (float)CW_TONE_LEN)) {
        cw_power_max = cw_power;
        cw_stall = 0;
    } else {
        cw_stall++;
    }
    if (!above) {
        // Dipped back under the threshold while the tone was still entering
        // (the first crossing sits right at it): not a detection.  Re-arms
        // at the next crossing.
        cw_armed = 0;
        return 0;
    }
    if (cw_stall < CW_TONE_STALL && cw_armed_count < CW_TONE_ARM_MAX)
        return 0;
    cw_armed = 0;

    // Decision point: validate against exact sums.
    cw_tone_resync();
    if (cw_power < CW_TONE_PWR_THRESH)
        return 0;
    power_scaled = cw_power * CW_POWER_SCALE_RATIO;
    corr_sq = crealf(cw_autocorr) * crealf(cw_autocorr)
            + cimagf(cw_autocorr) * cimagf(cw_autocorr);
    if (corr_sq < CW_TONE_CORR_THRESH_SQ * power_scaled * power_scaled ||
        corr_sq > CW_TONE_METRIC_MAX * CW_TONE_METRIC_MAX * power_scaled * power_scaled)
        return 0;

    float peak_metric = sqrtf(corr_sq) / power_scaled;

    float coarse_cfo = cargf(cw_autocorr) / (2.0f * (float)M_PI * (float)CW_TONE_COARSE_LAG);

    // --- Stage 2: Fine CFO estimation (lag-64, after de-rotation) ---
    // Only runs on detection (~once per frame), not per-sample.
    float complex derot_buf[CW_TONE_LEN];
    float derot_phase_inc = -2.0f * (float)M_PI * coarse_cfo;
    float complex phasor = 1.0f + 0.0f * _Complex_I;
    float complex delta  = cosf(derot_phase_inc) + sinf(derot_phase_inc) * _Complex_I;
    for (n = 0; n < CW_TONE_LEN; n++) {
        int idx = (cw_buf_idx + n) % CW_TONE_LEN;
        derot_buf[n] = cw_buf[idx] * phasor;
        phasor *= delta;
    }

    float complex autocorr_fine = 0.0f + 0.0f * _Complex_I;
    for (n = 0; n < CW_TONE_HALF; n++)
        autocorr_fine += derot_buf[n + CW_TONE_HALF] * conjf(derot_buf[n]);

    // The tone must span the window: lag-64 pairs are coherent only then.
    if (cabsf(autocorr_fine) < CW_TONE_FINE_THRESH * 0.5f * cw_power)
        return 0;

    float fine_cfo = cargf(autocorr_fine) / (2.0f * (float)M_PI * (float)CW_TONE_HALF);

    cw_peak_metric = peak_metric;
    cw_cfo_est = coarse_cfo + fine_cfo;
    cw_detected = 1;
    return 1;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////
float cw_tone_get_freq_offset(void)
{
    return cw_cfo_est;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////
float cw_tone_get_peak(void)
{
    return cw_peak_metric;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////
int cw_tone_was_detected(void)
{
    return cw_detected;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////
void cw_tone_disable(void)
{
    cw_detected = 1;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////
float cw_tone_get_noise_floor(void)
{
    if (cw_noise_power < 1e-20f)
        return -200.0f;
    return 10.0f * log10f(cw_noise_power / (float)CW_TONE_LEN);
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
// Fill *buf with CW_TONE_LEN samples of an Fs/4 tone (0.25 cyc/samp) followed
// by CW_TONE_GUARD zero samples.  *len is set to the total number of complex
// samples written (tone + guard).
////////////////////////////////////////////////////////////////////////////////////////////////////////
void cw_tone_get_tx_samples(float complex *buf, int *len)
{
    int i;
    // Tone at Fs/4: exp(j*2*pi*0.25*n) = {1, j, -1, -j, 1, j, ...}
    // Use exact values to avoid sinf/cosf rounding.
    static const float complex tone_pattern[4] = {
         1.0f + 0.0f * _Complex_I,
         0.0f + 1.0f * _Complex_I,
        -1.0f + 0.0f * _Complex_I,
         0.0f - 1.0f * _Complex_I
    };
    for (i = 0; i < CW_TONE_LEN; i++)
        buf[i] = tone_pattern[i % 4];
    // Guard interval: zeros between CW tone and OFDM preamble
    for (i = 0; i < CW_TONE_GUARD; i++)
        buf[CW_TONE_LEN + i] = 0.0f + 0.0f * _Complex_I;
    *len = CW_TONE_LEN + CW_TONE_GUARD;
}
