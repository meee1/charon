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

// Unit tests for ofdm_tx.c and ofdm_rx.c — OFDM frame TX/RX with loopback
//
// Links against real liquid-dsp and fftw3 so the frame generator and
// synchronizer execute the actual modulation/demodulation code path.
// Hardware dependencies (pluto.c, tap_device.c, charon.c) are shimmed
// in ofdm_test_shims.c.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <complex.h>
#include <stdint.h>

#include "test_harness.h"

#include "liquid/liquid.h"
#include "../ofdm_conf.h"
#include "../ofdm_tx.h"
#include "../ofdm_rx.h"
#include "../ethernet.h"
#include "../tap_device.h"

// OFDMFRAMESYNC_STATE_SEEKPLCP is an anonymous enum inside
// struct ofdmframesync_s (ofdm.h) — not accessible as a standalone
// identifier.  Define it here for test assertions.
#define OFDMFRAMESYNC_STATE_SEEKPLCP 0

// Shim counters declared in ofdm_test_shims.c
extern int pluto_transmit_call_count;
extern int pluto_transmit_last_is_last;
extern int pluto_transmit_total_samples;
extern int send_ack_call_count;
extern int got_ack_call_count;
extern int lbt_backoff_call_count;
extern int write_tap_dev_call_count;
extern int write_tap_dev_last_len;
extern uint8_t write_tap_dev_last_buf[];
#define TX_CAPTURE_MAX 65536
extern float complex tx_capture[];
extern int tx_capture_len;
extern uint32_t send_ack_last_pid;
extern uint32_t got_ack_last_pid;
extern int xo_correction_call_count;
extern float xo_correction_last_cfo;
void do_ofdm_rx_batch(float complex *samples, int n);

void reset_shim_counters(void);

///////////////////////////////////////////////////////////////////////////////
// Test helpers
///////////////////////////////////////////////////////////////////////////////

// Run a loopback test for a given payload size and pattern.
// Returns 1 on success (payload received intact), 0 on failure.
static int run_loopback(const unsigned char *tx_payload, int payload_len) {
    loopback_rx_ok = 0;
    loopback_rx_payload_len = 0;
    memset(loopback_rx_payload, 0, PAYLOAD_LEN);

    ofdm_rx_reset();
    ofdm_tx_loopback((uint8_t *)tx_payload, payload_len);

    if (!loopback_rx_ok || loopback_rx_payload_len != payload_len)
        return 0;

    return (memcmp(loopback_rx_payload, tx_payload, payload_len) == 0) ? 1 : 0;
}

///////////////////////////////////////////////////////////////////////////////
// TX tests
///////////////////////////////////////////////////////////////////////////////

static void test_init_ofdm_tx(void) {
    TEST_BEGIN("ofdm_tx: init_ofdm_tx succeeds");
    // init_ofdm_tx() is called once during setup — just verify it didn't crash
    // and the frame generator is usable by checking sample count
    int sc = ofdm_get_sample_count(64);
    TEST_ASSERT_MSG(sc > 0, "sample count should be positive after init");
    TEST_PASS();
}

static void test_ofdm_get_sample_count_various(void) {
    TEST_BEGIN("ofdm_tx: sample count increases with payload size");
    int sc1   = ofdm_get_sample_count(1);
    int sc256 = ofdm_get_sample_count(256);
    int sc1024 = ofdm_get_sample_count(1024);
    int sc_max = ofdm_get_sample_count(PAYLOAD_LEN);

    TEST_ASSERT(sc1 > 0);
    TEST_ASSERT(sc256 > sc1);
    TEST_ASSERT(sc1024 > sc256);
    TEST_ASSERT(sc_max > sc1024);
    TEST_PASS();
}

static void test_do_ofdm_tx_calls_transmit(void) {
    TEST_BEGIN("ofdm_tx: do_ofdm_tx calls pluto_transmit");
    reset_shim_counters();

    uint8_t payload[64];
    memset(payload, 0xAB, sizeof(payload));
    uint8_t dst_mac[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x02};

    do_ofdm_tx(payload, sizeof(payload), 0, 0, 0, dst_mac, 0x12345678);

    TEST_ASSERT_MSG(pluto_transmit_call_count > 0,
                    "pluto_transmit should be called at least once");
    TEST_ASSERT_MSG(pluto_transmit_total_samples > 0,
                    "total transmitted samples should be positive");
    TEST_ASSERT_MSG(pluto_transmit_last_is_last == 1,
                    "last call should have is_last=1");
    TEST_PASS();
}

static void test_do_ofdm_tx_skip_self(void) {
    TEST_BEGIN("ofdm_tx: skip TX when dst_mac == ofdm0_mac");
    reset_shim_counters();

    uint8_t payload[32];
    memset(payload, 0, sizeof(payload));

    int ret = do_ofdm_tx(payload, sizeof(payload), 0, 0, 0, ofdm0_mac, 0x1111);

    TEST_ASSERT_MSG(ret == 0, "should return 0");
    TEST_ASSERT_MSG(pluto_transmit_call_count == 0,
                    "should not call pluto_transmit for self-addressed frame");
    TEST_PASS();
}

static void test_do_ofdm_tx_ack_frame(void) {
    TEST_BEGIN("ofdm_tx: ACK frame (len=0) is transmitted");
    reset_shim_counters();

    uint8_t dst_mac[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x02};

    // len=0 triggers the ACK path
    do_ofdm_tx(NULL, 0, 0, 0, 0, dst_mac, 0);

    TEST_ASSERT_MSG(pluto_transmit_call_count > 0,
                    "pluto_transmit should be called for ACK");
    TEST_PASS();
}

static void test_do_ofdm_tx_broadcast(void) {
    TEST_BEGIN("ofdm_tx: broadcast sets dst_mac to all-ones");
    reset_shim_counters();

    uint8_t payload[64];
    memset(payload, 0x55, sizeof(payload));
    uint8_t dst_mac[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x02};

    do_ofdm_tx(payload, sizeof(payload), 0, 0, 1, dst_mac, 0xAAAA);

    // If we got here without crash and pluto_transmit was called, the
    // broadcast path executed.  The frame content is assembled into
    // ofdm_payload which is internal — we verify the path ran.
    TEST_ASSERT_MSG(pluto_transmit_call_count > 0,
                    "pluto_transmit should be called for broadcast");
    TEST_PASS();
}

static void test_do_ofdm_tx_cw_tone_prepended(void) {
    TEST_BEGIN("ofdm_tx: CW tone transmitted before OFDM frame");
    reset_shim_counters();

    uint8_t payload[64];
    memset(payload, 0x33, sizeof(payload));
    uint8_t dst_mac[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x02};

    do_ofdm_tx(payload, sizeof(payload), 0, 0, 0, dst_mac, 0xBBBB);

    // First pluto_transmit call is the CW tone (128 samples),
    // subsequent calls are OFDM symbols.  At minimum 2 calls expected.
    TEST_ASSERT_MSG(pluto_transmit_call_count >= 2,
                    "should have at least 2 pluto_transmit calls (CW + OFDM)");
    TEST_PASS();
}

///////////////////////////////////////////////////////////////////////////////
// RX tests
///////////////////////////////////////////////////////////////////////////////

static void test_init_ofdm_rx(void) {
    TEST_BEGIN("ofdm_rx: init_ofdm_rx succeeds");
    // init_ofdm_rx() is called once during setup; verify state
    int state = ofdm_rx_state();
    TEST_ASSERT_MSG(state == OFDMFRAMESYNC_STATE_SEEKPLCP,
                    "initial state should be SEEKPLCP");
    TEST_PASS();
}

static void test_ofdm_rx_state_seekplcp(void) {
    TEST_BEGIN("ofdm_rx: state is SEEKPLCP after reset");
    ofdm_rx_reset();
    int state = ofdm_rx_state();
    TEST_ASSERT_MSG(state == OFDMFRAMESYNC_STATE_SEEKPLCP,
                    "state should be SEEKPLCP after reset");
    TEST_PASS();
}

static void test_ofdm_rx_set_loopback_toggle(void) {
    TEST_BEGIN("ofdm_rx: loopback mode toggle");
    ofdm_rx_set_loopback(1);
    // Feed a known frame through loopback and verify it's received
    unsigned char payload[8] = {0xDE, 0xAD, 0xBE, 0xEF, 0x01, 0x02, 0x03, 0x04};
    int ok = run_loopback(payload, sizeof(payload));
    TEST_ASSERT_MSG(ok, "loopback should work when enabled");

    // Disable loopback — the callback will try charon frame parsing
    // which will likely fail for raw payloads, but shouldn't crash
    ofdm_rx_set_loopback(0);
    TEST_PASS();
}

static void test_ofdm_rx_reset_restores_state(void) {
    TEST_BEGIN("ofdm_rx: reset restores SEEKPLCP state");
    // Feed some noise to potentially move state
    for (int i = 0; i < 100; i++) {
        float complex noise = ((float)rand() / RAND_MAX - 0.5f)
                            + ((float)rand() / RAND_MAX - 0.5f) * _Complex_I;
        do_ofdm_rx(noise);
    }
    ofdm_rx_reset();
    int state = ofdm_rx_state();
    TEST_ASSERT_MSG(state == OFDMFRAMESYNC_STATE_SEEKPLCP,
                    "state should be SEEKPLCP after reset");
    TEST_PASS();
}

static void test_ofdm_rx_no_detect_silence(void) {
    TEST_BEGIN("ofdm_rx: no frame detected from silence");
    ofdm_rx_set_loopback(1);
    loopback_rx_ok = 0;
    ofdm_rx_reset();

    // Feed zeros — should not trigger a frame detection
    for (int i = 0; i < 1024; i++) {
        do_ofdm_rx(0.0f + 0.0f * _Complex_I);
    }
    TEST_ASSERT_MSG(!loopback_rx_ok, "silence should not produce a valid frame");
    TEST_PASS();
}

///////////////////////////////////////////////////////////////////////////////
// Loopback integration tests
///////////////////////////////////////////////////////////////////////////////

static void test_loopback_1_byte(void) {
    TEST_BEGIN("loopback: 1-byte payload roundtrip");
    ofdm_rx_set_loopback(1);
    unsigned char payload[1] = {0x42};
    int ok = run_loopback(payload, 1);
    TEST_ASSERT_MSG(ok, "1-byte payload should survive loopback");
    TEST_PASS();
}

static void test_loopback_64_bytes(void) {
    TEST_BEGIN("loopback: 64-byte payload roundtrip");
    ofdm_rx_set_loopback(1);
    unsigned char payload[64];
    for (int i = 0; i < 64; i++) payload[i] = (unsigned char)(i & 0xFF);
    int ok = run_loopback(payload, 64);
    TEST_ASSERT_MSG(ok, "64-byte payload should survive loopback");
    TEST_PASS();
}

static void test_loopback_256_bytes(void) {
    TEST_BEGIN("loopback: 256-byte payload roundtrip");
    ofdm_rx_set_loopback(1);
    unsigned char payload[256];
    for (int i = 0; i < 256; i++) payload[i] = (unsigned char)(i & 0xFF);
    int ok = run_loopback(payload, 256);
    TEST_ASSERT_MSG(ok, "256-byte payload should survive loopback");
    TEST_PASS();
}

static void test_loopback_512_bytes(void) {
    TEST_BEGIN("loopback: 512-byte payload roundtrip");
    ofdm_rx_set_loopback(1);
    unsigned char payload[512];
    for (int i = 0; i < 512; i++) payload[i] = (unsigned char)(i & 0xFF);
    int ok = run_loopback(payload, 512);
    TEST_ASSERT_MSG(ok, "512-byte payload should survive loopback");
    TEST_PASS();
}

static void test_loopback_1024_bytes(void) {
    TEST_BEGIN("loopback: 1024-byte payload roundtrip");
    ofdm_rx_set_loopback(1);
    unsigned char payload[1024];
    for (int i = 0; i < 1024; i++) payload[i] = (unsigned char)(i & 0xFF);
    int ok = run_loopback(payload, 1024);
    TEST_ASSERT_MSG(ok, "1024-byte payload should survive loopback");
    TEST_PASS();
}

static void test_loopback_max_payload(void) {
    TEST_BEGIN("loopback: max payload (1514 bytes) roundtrip");
    ofdm_rx_set_loopback(1);
    unsigned char payload[PAYLOAD_LEN];
    for (int i = 0; i < PAYLOAD_LEN; i++) payload[i] = (unsigned char)(i & 0xFF);
    int ok = run_loopback(payload, PAYLOAD_LEN);
    TEST_ASSERT_MSG(ok, "max payload should survive loopback");
    TEST_PASS();
}

static void test_loopback_payload_integrity_random(void) {
    TEST_BEGIN("loopback: random payload integrity check");
    ofdm_rx_set_loopback(1);

    srand(12345);
    unsigned char payload[512];
    for (int i = 0; i < 512; i++) payload[i] = (unsigned char)(rand() & 0xFF);

    int ok = run_loopback(payload, 512);
    TEST_ASSERT_MSG(ok, "random payload should survive loopback intact");
    TEST_PASS();
}

static void test_loopback_sequential_frames(void) {
    TEST_BEGIN("loopback: sequential frames all succeed");
    ofdm_rx_set_loopback(1);

    int sizes[] = {1, 64, 256, 512, 1024};
    int num = sizeof(sizes) / sizeof(sizes[0]);
    int pass_count = 0;

    for (int t = 0; t < num; t++) {
        unsigned char payload[1024];
        for (int i = 0; i < sizes[t]; i++)
            payload[i] = (unsigned char)((t + i) & 0xFF);
        if (run_loopback(payload, sizes[t]))
            pass_count++;
    }

    char msg[128];
    snprintf(msg, sizeof(msg), "%d/%d sequential loopback frames passed", pass_count, num);
    TEST_ASSERT_MSG(pass_count == num, msg);
    TEST_PASS();
}

static void test_loopback_all_zeros(void) {
    TEST_BEGIN("loopback: all-zero payload roundtrip");
    ofdm_rx_set_loopback(1);
    unsigned char payload[128];
    memset(payload, 0x00, sizeof(payload));
    int ok = run_loopback(payload, sizeof(payload));
    TEST_ASSERT_MSG(ok, "all-zero payload should survive loopback");
    TEST_PASS();
}

static void test_loopback_all_ones(void) {
    TEST_BEGIN("loopback: all-0xFF payload roundtrip");
    ofdm_rx_set_loopback(1);
    unsigned char payload[128];
    memset(payload, 0xFF, sizeof(payload));
    int ok = run_loopback(payload, sizeof(payload));
    TEST_ASSERT_MSG(ok, "all-0xFF payload should survive loopback");
    TEST_PASS();
}

///////////////////////////////////////////////////////////////////////////////
// main
///////////////////////////////////////////////////////////////////////////////

///////////////////////////////////////////////////////////////////////////////
// Over-the-air path: do_ofdm_tx() output played into do_ofdm_rx_batch() the
// way pluto_receive() delivers it, with the CW-tone gate and CFO de-rotation
// active (loopback mode off).
///////////////////////////////////////////////////////////////////////////////

#define AIR_LEAD   3000
#define AIR_TAIL   3000
#define AIR_BATCH  1024
#define SAMPLE_RATE_HZ 1400000.0

static const uint8_t air_mac_a[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x01};
static const uint8_t air_mac_b[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x02};
static float complex air_buf[AIR_LEAD + TX_CAPTURE_MAX + AIR_TAIL];
static uint32_t air_noise_state = 12345;

// small deterministic noise, about -50 dB below the signal
static float air_noise(void) {
    air_noise_state = air_noise_state * 1664525u + 1013904223u;
    return ((float)(air_noise_state >> 8) / 8388608.0f - 1.0f) * 0.003f;
}

// Node A builds a frame for node B (left in tx_capture).
static void air_tx(const uint8_t *payload, int len, uint32_t pid) {
    memcpy(ofdm0_mac, air_mac_a, 6);
    tx_capture_len = 0;
    do_ofdm_tx((uint8_t *)payload, len, 0, 1, 0, (uint8_t *)air_mac_b, pid);
}

// Node B receives tx_capture[skip..] through a channel with the given CFO.
static void air_rx(int skip, double cfo_hz) {
    int n = 0, i;
    double ph = 0.0, dph = 2.0 * M_PI * cfo_hz / SAMPLE_RATE_HZ;

    memcpy(ofdm0_mac, air_mac_b, 6);
    for (i = 0; i < AIR_LEAD + (tx_capture_len - skip) + AIR_TAIL; i++) {
        float complex s = 0.0f;
        if (i >= AIR_LEAD && i < AIR_LEAD + tx_capture_len - skip)
            s = tx_capture[skip + i - AIR_LEAD];
        air_buf[n++] = s * cexpf(_Complex_I * (float)ph) + air_noise() + _Complex_I * air_noise();
        ph += dph;
        if (ph > M_PI) ph -= 2.0 * M_PI;
        if (ph < -M_PI) ph += 2.0 * M_PI;
    }
    for (i = 0; i < n; i += AIR_BATCH)
        do_ofdm_rx_batch(&air_buf[i], (n - i > AIR_BATCH) ? AIR_BATCH : (n - i));
}

static void air_setup(void) {
    reset_shim_counters();
    ofdm_rx_set_loopback(0);
    ofdm_rx_reset();
}

static void air_payload(uint8_t *payload, int len) {
    int i;
    for (i = 0; i < len; i++) payload[i] = (uint8_t)(i * 7 + 3);
}

static void test_air_frame_delivered(void) {
    TEST_BEGIN("air: frame with CW tone is delivered and ACKed");
    uint8_t payload[300];
    air_payload(payload, sizeof(payload));
    air_setup();
    air_tx(payload, sizeof(payload), 0x1001);
    air_rx(0, 0.0);
    TEST_ASSERT_MSG(write_tap_dev_call_count == 1, "frame should reach the TAP device once");
    TEST_ASSERT(write_tap_dev_last_len == (int)sizeof(payload));
    TEST_ASSERT(memcmp(write_tap_dev_last_buf, payload, sizeof(payload)) == 0);
    TEST_ASSERT_MSG(send_ack_call_count == 1, "unicast frame should be ACKed");
    TEST_ASSERT_MSG(send_ack_last_pid == 0x1001, "the ACK names the frame it is for");
    TEST_ASSERT_MSG(ofdm_rx_state() == OFDMFRAMESYNC_STATE_SEEKPLCP, "receiver idle after the frame");
    TEST_PASS();
}

static void test_air_ack_carries_pid(void) {
    TEST_BEGIN("air: ACK reaches the node it names, with the frame's pid");
    air_setup();

    // node A ACKs node B's frame 0xC0FFEE
    memcpy(ofdm0_mac, air_mac_a, 6);
    tx_capture_len = 0;
    do_ofdm_tx(NULL, 0, 0, 0, 0, (uint8_t *)air_mac_b, 0xC0FFEE);
    air_rx(0, 0.0);
    TEST_ASSERT_MSG(got_ack_call_count == 1, "B should get the ACK");
    TEST_ASSERT_MSG(got_ack_last_pid == 0xC0FFEE, "with the pid of the ACKed frame");
    TEST_ASSERT(write_tap_dev_call_count == 0 && send_ack_call_count == 0);

    // the same ACK heard by a third node is not for it
    reset_shim_counters();
    ofdm_rx_reset();
    memcpy(ofdm0_mac, air_mac_a, 6);
    do_ofdm_tx(NULL, 0, 0, 0, 0, (uint8_t *)air_mac_b, 0xC0FFEE);
    {
        static const uint8_t mac_c[6] = {0x02, 0x00, 0x00, 0x00, 0x00, 0x03};
        int n = 0, i;
        memcpy(ofdm0_mac, mac_c, 6);
        for (i = 0; i < AIR_LEAD + tx_capture_len + AIR_TAIL; i++) {
            float complex s = (i >= AIR_LEAD && i < AIR_LEAD + tx_capture_len) ? tx_capture[i - AIR_LEAD] : 0.0f;
            air_buf[n++] = s + air_noise() + _Complex_I * air_noise();
        }
        for (i = 0; i < n; i += AIR_BATCH)
            do_ofdm_rx_batch(&air_buf[i], (n - i > AIR_BATCH) ? AIR_BATCH : (n - i));
    }
    TEST_ASSERT_MSG(got_ack_call_count == 0, "an ACK for another node is ignored");
    TEST_PASS();
}

static void test_air_wide_cfo(void) {
    TEST_BEGIN("air: frames are delivered across the CW tone's CFO capture range");
    static const double cfos[] = { 8000.0, -20000.0, 45000.0, -90000.0, 150000.0 };
    uint8_t payload[300];
    unsigned int c;
    air_payload(payload, sizeof(payload));
    for (c = 0; c < sizeof(cfos) / sizeof(cfos[0]); c++) {
        air_setup();
        air_tx(payload, sizeof(payload), 0x2000 + c);
        air_rx(0, cfos[c]);
        TEST_ASSERT_MSG(write_tap_dev_call_count == 1, "frame should be delivered at this CFO");
        TEST_ASSERT(memcmp(write_tap_dev_last_buf, payload, sizeof(payload)) == 0);
    }
    TEST_PASS();
}

static void test_air_gate_needs_cw_tone(void) {
    TEST_BEGIN("air: without a CW tone the frame synchronizer is not run");
    uint8_t payload[300];
    air_payload(payload, sizeof(payload));
    air_setup();
    air_tx(payload, sizeof(payload), 0x3001);
    air_rx(128 + 16, 0.0);   // skip the tone and its guard
    TEST_ASSERT_MSG(write_tap_dev_call_count == 0, "frame without tone must not be decoded");
    TEST_ASSERT(ofdm_rx_state() == OFDMFRAMESYNC_STATE_SEEKPLCP);
    TEST_PASS();
}

static void test_air_gate_rearms(void) {
    TEST_BEGIN("air: gate re-arms after a tone with no frame, and between frames");
    uint8_t payload[300];
    int full_len, f;
    air_payload(payload, sizeof(payload));
    air_setup();
    air_tx(payload, sizeof(payload), 0x4001);
    full_len = tx_capture_len;

    tx_capture_len = 128 + 16;   // lone tone: gate opens, then times out
    air_rx(0, 0.0);
    TEST_ASSERT(write_tap_dev_call_count == 0);

    tx_capture_len = full_len;   // three frames back to back, no reset in between
    for (f = 0; f < 3; f++)
        air_rx(0, 0.0);
    TEST_ASSERT_MSG(write_tap_dev_call_count == 3, "every later frame should be delivered");
    TEST_PASS();
}

static void test_air_xo_cfo_report(void) {
    TEST_BEGIN("air: XO loop gets the full CFO (CW estimate + residual)");
    static const double cfos[] = { 3000.0, -40000.0 };
    uint8_t payload[100];
    unsigned int c;
    int f;
    air_payload(payload, sizeof(payload));
    for (c = 0; c < sizeof(cfos) / sizeof(cfos[0]); c++) {
        air_setup();
        // Corrections average 8 good frames (XO_CFO_AVG_FRAMES) and the count
        // carries over from earlier tests: after 16 frames the last
        // correction is an average over this CFO only.
        for (f = 0; f < 16; f++) {
            air_tx(payload, sizeof(payload), 0x5000 + 16 * c + f);
            air_rx(0, cfos[c]);
        }
        TEST_ASSERT_MSG(xo_correction_call_count == 2, "one averaged XO correction per 8 good frames");
        TEST_ASSERT_MSG(fabs(xo_correction_last_cfo * SAMPLE_RATE_HZ - cfos[c]) < 100.0,
                        "reported CFO should be within 100 Hz of the true CFO");
    }
    TEST_PASS();
}

int main(void) {
    fprintf(stderr, "=== OFDM TX/RX Unit Tests ===\n");
    fprintf(stderr, "Subcarriers: %d, Modulation: QPSK, CRC: CRC-32\n", OFDM_M);
    fprintf(stderr, "FEC inner: NONE, FEC outer: SECDED7264\n");
    fprintf(stderr, "Cyclic prefix: %d, Taper: %d\n\n", CP_LEN, TAPER_LEN);

    // One-time initialization of TX and RX (as charon.c does)
    init_ofdm_rx();
    init_ofdm_tx();
    ofdm_rx_set_loopback(1);

    // TX tests
    RUN_TEST(test_init_ofdm_tx);
    RUN_TEST(test_ofdm_get_sample_count_various);
    RUN_TEST(test_do_ofdm_tx_calls_transmit);
    RUN_TEST(test_do_ofdm_tx_skip_self);
    RUN_TEST(test_do_ofdm_tx_ack_frame);
    RUN_TEST(test_do_ofdm_tx_broadcast);
    RUN_TEST(test_do_ofdm_tx_cw_tone_prepended);

    // RX tests
    RUN_TEST(test_init_ofdm_rx);
    RUN_TEST(test_ofdm_rx_state_seekplcp);
    RUN_TEST(test_ofdm_rx_set_loopback_toggle);
    RUN_TEST(test_ofdm_rx_reset_restores_state);
    RUN_TEST(test_ofdm_rx_no_detect_silence);

    // Loopback integration tests
    RUN_TEST(test_loopback_1_byte);
    RUN_TEST(test_loopback_64_bytes);
    RUN_TEST(test_loopback_256_bytes);
    RUN_TEST(test_loopback_512_bytes);
    RUN_TEST(test_loopback_1024_bytes);
    RUN_TEST(test_loopback_max_payload);
    RUN_TEST(test_loopback_payload_integrity_random);
    RUN_TEST(test_loopback_sequential_frames);
    RUN_TEST(test_loopback_all_zeros);
    RUN_TEST(test_loopback_all_ones);

    // Over-the-air path (CW-tone gate, CFO de-rotation)
    RUN_TEST(test_air_frame_delivered);
    RUN_TEST(test_air_ack_carries_pid);
    RUN_TEST(test_air_wide_cfo);
    RUN_TEST(test_air_gate_needs_cw_tone);
    RUN_TEST(test_air_gate_rearms);
    RUN_TEST(test_air_xo_cfo_report);

    TEST_SUMMARY();
    return TEST_EXIT_CODE();
}
