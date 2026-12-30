# CLAUDE.md - Charon Project Guide

## Project Overview

Charon is an embedded C application that transforms Analog Devices PlutoSDR devices into autonomous OFDM transceivers with batman-adv mesh networking. It runs on the PlutoSDR's ARM processor (Xilinx Zynq-7000 Cortex-A9) and implements a 1.4 MHz OFDM-64 QPSK wireless physical layer with CW-tone-based CFO estimation, providing layer-2 mesh routing for TCP/IP traffic between host systems over ISM bands (915 MHz or 2.4 GHz).

Named after one of Pluto's moons.

## Build Commands

### Cross-compile for PlutoSDR (ARM)
```bash
# One-time toolchain setup (requires plutosdr-fw submodule)
./setup_build_env.sh

# Build charon binary
make
```

### Build example programs
```bash
cd example && make
```
Builds `ofdm_loopback_example` (TX/RX loopback test), `ofdm_file_transfer` (multi-frame simulation), and `ofdm_channel_test` (channel impairment test). Note: examples use QAM-16 modulation for demonstration; production Charon uses QPSK (see `ofdm_conf.h`).

### Full firmware image
```bash
cp charon plutosdr-fw/buildroot/output/target/usr/bin/
cd plutosdr-fw && make
# Output: build/pluto.frm
```

### Clean
```bash
make clean        # ARM build artifacts in .build/
```

## Project Structure

```
charon.c          Main event loop, MAC layer (CSMA/LBT), ACK/retransmission state machine
pluto.c           PlutoSDR hardware interface via libiio/AD9361 (AGC, frequency, gain)
ofdm_tx.c         OFDM frame modulation using liquid-dsp ofdmflexframegen
ofdm_rx.c         OFDM frame demodulation using liquid-dsp ofdmflexframesync
tap_device.c      TAP network device (ofdm0) creation, bridge setup, frame wrapping
tcp_subs.c        TCP MSS/window rewriting on every SYN (ECN ones included) to prevent link overflow (TCP checksum
                  adjusted incrementally, RFC 1624)
config.c          Runtime config via PlutoSDR u-boot environment (fw_printenv), and
                  network bridge setup (batman-adv, TAP, mesh-bridge, taskset)
util.c            Batman-adv route table parsing, next-hop cache (8 destinations, misses cached 0.5 s)
crc.c             CRC-32 calculations
timers.c          Microsecond-resolution timers (gettimeofday-based)
glibc_compat.c    glibc compatibility shims — wraps __isoc23_strtol, __isoc23_strtoll,
                  __isoc23_strtoul, and __isoc23_strtoull via linker --wrap flags

cw_tone.c         CW tone CFO estimator — TX generates 128-sample Fs/4 tone (350 kHz)
                  plus 16-sample guard, RX detects via two-stage autocorrelation
                  and estimates carrier frequency offset.  The detection gates
                  liquid-dsp's frame synchronizer (see ofdm_rx.c)

ofdm_conf.h       OFDM parameters (64 subcarriers, QPSK, FEC, 1x decimation)
ofdm.h            liquid-dsp internal struct definitions
ethernet.h        Ethernet frame structures

filters/pluto/    Pre-calculated FIR filter coefficients (131 KB; no longer used —
                  the filter is designed at startup by libad9361)
third_party/      Bundled libfec (FEC) and libtuntap (TAP device)
example/          Loopback and file transfer examples
  QUICKREF.md     Quick reference for example build and usage
  PACKAGE.md      Packaging notes
  test.sh         Automated test script
  benchmark.sh    Throughput benchmark script

tests/            Unit test suite (CRC, TCP, timers, CW tone, channel simulation)
  test_harness.h  Minimal assert-based test framework (no external dependencies)
  test_crc.c      CRC-32 correctness tests
  test_tcp_subs.c TCP MSS/window rewriting tests
  test_timers.c   Microsecond timer tests
  test_cw_tone.c  CW tone generation and detection tests
  test_cw_tone_channel.c  CW tone under channel impairments (CFO, noise, multipath)

sim/              RF channel simulator (host build, see sim/README.md)
  rfchan.c        Real-time channel broker: per-link loss/multipath/SFO/CFO,
                  collisions, noise, AGC, DC/IQ, 12-bit ADC, ground-truth log
  iio_zmq.c       Fake libiio/libad9361 so pluto.c runs unmodified over ZMQ
  channel_model.c Impairment DSP blocks (unit-tested in tests/test_channel_model.c)
  sim_traffic.c   Traffic generator/checker replacing the TAP device (CHARON_SIM only)
  run_scenarios.py  Scenario suite (impairments, CFO/DCXO loop, MAC, pluto-test)
  netns_run.sh    Full stack in network namespaces: TAP, routing, ping, iperf3

deploy.sh         Script to deploy charon binary to PlutoSDR via SSH
build_pluto_image/              Helper scripts/configs for PlutoSDR firmware builds
changes_to_plutosdr_fw_configs_rel_to_v28/  Diffs of config changes vs firmware v0.28
buildroot_static_libs.patch     Patch enabling static library builds in buildroot
deploy_callgrind.sh             Script to deploy and run Callgrind/Valgrind profiling on device
```

## Signal Flow

```
RX: AD9361 IQ samples -> pluto.c -> ofdm_rx.c (CW tone gate + CFO de-rotation, demodulate) -> tap_device.c -> Linux stack
TX: tap_device.c -> ofdm_tx.c (CW tone + modulate) -> pluto.c -> AD9361 RF output
MAC: charon.c manages frame queueing, ACK tracking, retransmission, batman frame wrapping
```

### CFO Estimation (`cw_tone.c`)

A single CW (continuous wave) tone at Fs/4 (350 kHz) precedes every frame. The receiver uses it for
wide-range carrier frequency offset estimation and as a cheap "frame coming" trigger.
The tone is offset from DC to avoid carrier leakage in the AD9361 direct-conversion receiver.

- **TX**: 128 samples of Fs/4 tone (0.25 cyc/samp) + 16-sample zero guard transmitted before each OFDM frame
- **RX**: While the channel is idle, a two-stage autocorrelation detects the tone and estimates CFO.
  Detection arms when the metric crosses the threshold, then waits for window power to stop
  rising (tone fully in the window) before estimating; estimating at the first crossing used
  only ~10% tone and was off by kHz:
  - Stage 1 (coarse): lag-4, capture range ±175 kHz
  - Stage 2 (fine): lag-64 on de-rotated signal, refines residual
  - At f_tone=0.25, both `0.25*4=1` and `0.25*64=16` are integers, so the tone
    frequency vanishes from the phase estimate — the estimator outputs true CFO directly
- **Detection threshold**: Normalized autocorrelation metric `|R|/(P/2)` >= 0.85
- **Validation**: because the estimate steers the receiver, a detection is only reported after the
  sliding sums are recomputed exactly from the buffer and the lag-64 correlation is coherent too
  (>= 0.70), i.e. the tone spans the whole window. A dip back under the threshold while the tone
  is still entering just disarms the detector
- **Gate** (`do_ofdm_rx_batch`): liquid-dsp's frame synchronizer (an FFT every 32 samples while searching) only runs after a tone has been detected. The gate closes when the frame ends, or after 512 samples if no preamble follows the tone. While idle only the tone correlator runs. A frame whose tone is missed is lost; the tone is detectable below the SNR the QPSK payload needs, and measured sensitivity is unchanged. Loopback mode (`--loopback-test`, `--pluto-test`) bypasses the gate because those frames carry no tone
- **Wide capture**: once the gate opens, samples are de-rotated by the tone's CFO estimate before liquid-dsp sees them. liquid's own preamble detection only tolerates about ±12 kHz; with de-rotation frames decode across the tone's ±175 kHz range in software (±190 ppm at 915 MHz, ±70 ppm at 2.4 GHz), so nodes with poor crystals can hear each other and then converge. On the air the limit is the receive filter: the signal edge reaches Nyquist at ±126 kHz, and beyond that the outer subcarriers are cut (the simulator does not model the filter)
- **Correction**: The reference oscillator (`pluto_apply_pss_xo_correction`) is tuned only from CRC-valid frames: the CW-tone estimate plus liquid's end-of-frame NCO residual, averaged over 8 frames (`ofdm_rx_accumulate_xo_cfo`). Each node applies half the measured CFO. Estimates beyond ±0.125 cycles/sample are rejected
- **Reference tuning**: AD936x DCXO (`dcxo_tune_coarse`/`dcxo_tune_fine`) when the chip drives a crystal, which moves LO and sample clock together. Stock PlutoSDR uses an external TCXO (`adi,xo-disable-use-ext-refclk-enable`), where the driver rejects DCXO writes with -ENODEV; Charon then falls back to `xo_correction`, which recomputes the LO and BBPLL dividers. The DCXO loop caps each step at 0.25 ppm, flips its sign if the CFO keeps growing, and halves its step size on overshoot
- **Cost**: ~4 multiply-adds per sample
- **Over-the-air frame**: `[CW tone 128 samples] [guard 16 zeros] [OFDM PLCP + data]`

### MAC Layer Detail (`charon.c`)

`main_loop()` implements CSMA with listen-before-talk:
1. Call `pluto_receive()` continuously while the channel is busy (`ofdm_rx_channel_busy()`: a frame is being received, or a CW tone has just announced one), and while the frame in flight waits for its ACK (stops as soon as the ACK arrives). The RX buffer is 2048 samples (1.5 ms), which bounds how stale carrier sense can be
2. AGC is checked periodically (fast: 10 ms while busy). After 1 s without a good frame the gain goes back to maximum with the chip's fast-attack AGC (`agc_recover`); this also runs while idle, but never in the middle of a frame
3. After channel clears, retransmit the frame in flight if its ACK timed out. Each retry waits the ACK timeout plus a random backoff (`unicast_ack_timeout`): the window starts at the larger of 16 × `symbol_delay_timeout` and 4 × the frame's airtime and doubles per retry (up to 16×). Every transmission, the last retry included, gets the full ACK wait before the frame is given up
4. Read a new frame from the TAP device only when nothing is in flight or queued (`tap_buffer` is never overwritten while a frame waits for the channel)
5. Transmit after `symbol_delay_timeout` has elapsed, plus a random 0 or 2 ms (`CONTEND_SLOTS`) when the channel was just in use, so the two ends of a link don't both start right after an ACK
6. Set `tx_retry` to `max_short_retrans` (<128 B frames) or `max_long_retrans` (>=128 B)
7. Broadcast frames are repeated `bcast_retrans` times after a short random gap, with no ACK wait; receivers drop the repeats by pid
8. RX drops CRC-valid frames shorter than the Charon header or longer than `MAX_FRAME_LEN`
9. An ACK is sent 1.5 ms (`ACK_TURNAROUND_USEC`) after the frame, when the sender is listening again, and carries the frame's pid; the sender only accepts the ACK for the frame in flight

## Architecture and Conventions

### Language and Standard
- **C99 with GNU extensions** (`-std=gnu99`)
- No C++ anywhere in the project
- MIT License header required on all source files

### Coding Style
- Embedded systems style: minimal abstraction, global state, static module-level variables
- Functions use `snake_case` (e.g., `do_ofdm_tx`, `read_tap_dev`, `pluto_set_out_gain`)
- Module-scoped globals declared `static` at file top
- Stack-allocated frame buffers in hot path (e.g., `uint8_t tap_buffer[2342]`)
- No dynamic allocation in the main loop — liquid-dsp objects managed as static globals
- Diagnostic output via `fprintf(stderr, ...)` — visible when daemon runs in foreground
- Section dividers use `///...///` comment blocks between functions
- Minimal error handling: failures are typically fatal or silently ignored (embedded convention)

### Header Files
- Header files are **auto-generated** (marked `/* This file was automatically generated. Do not edit! */`)
- They contain only function declarations extracted from corresponding `.c` files
- Do not manually edit `.h` files that carry this warning

### Build Targets
- `Makefile` — ARM cross-compilation with Linaro GCC (`arm-linux-gnueabihf-gcc`)
  - Compiler flags: `-O2 -flto -std=gnu99 -mcpu=cortex-a9 -mfpu=neon -mfloat-abi=hard -ggdb -D_TIME_BITS=32 -fno-builtin-strtol`
  - Output directory: `.build/`
  - Statically links: libliquid.a, libfftw3f.a, libfec, libtuntap
  - Dynamically links: libc, libiio, libad9361, libini, libusb-1.0, libserialport, libavahi-client, libavahi-common, libxml2, libz, libdbus-1
  - Linker wraps `__isoc23_strtol`, `__isoc23_strtoll`, `__isoc23_strtoul`, `__isoc23_strtoull` via `glibc_compat.c`
- `tests/Makefile` — Unit tests with system gcc
  - Compiler flags: `-Wall -Wextra -O0 -g -std=gnu99`
  - Each test `#include`s the source `.c` directly — no separate library step
  - `make check` builds and runs all tests

### Key Dependencies
- **liquid-dsp** — OFDM PHY layer (ofdmflexframegen, ofdmflexframesync, FIR filters)
- **libiio** / **libad9361-iio** — AD9361 RF transceiver hardware control
- **FFTW3** — FFT (used by liquid-dsp)
- **libfec** — Forward error correction (Viterbi, Reed-Solomon)
- **libtuntap** — TAP device creation
- **batman-adv** — Kernel module for layer-2 mesh routing

## OFDM Parameters (`ofdm_conf.h`)

| Parameter | Value | Notes |
|-----------|-------|-------|
| `OFDM_M` | 64 | Subcarrier count |
| `CP_LEN` | 16 | Cyclic prefix length (samples) |
| `TAPER_LEN` | 2 | Taper length (samples) |
| `DECIMATE_INTERPOLATE_FACTOR` | 1 | Software oversampling ratio (hardware FIR handles decimation) |
| `OFDM_MODULATION` | `LIQUID_MODEM_QPSK` | Production modulation |
| `OFDM_FEC0` | `LIQUID_FEC_NONE` | Inner FEC |
| `OFDM_FEC1` | `LIQUID_FEC_SECDED7264` | Outer FEC |
| `OFDM_CRC` | `LIQUID_CRC_32` | Frame CRC |
| `PAYLOAD_LEN` | 1514 | Payload size used by tests and examples (bytes) |
| `TAP_MTU` | 2342 | `ofdm0` MTU |
| `MAX_FRAME_LEN` | `TAP_MTU + 18` | Largest Ethernet frame read from / written to `ofdm0` (MTU + header + VLAN tag) |

## Critical Constraints (DO NOT)

- **Do not change `sample_freq_hz`** — it is fixed at 1.4 MHz. The AD9361 hardware filter chain (`ad9361_set_bb_rate_custom_filter_manual`, FIR passband to 0.5 × rate, stopband from 0.6 × rate, analog bandwidth = `rf_bandwidth`; see `pluto_set_rate_and_filter`) is configured for this rate; there is no longer a software FIR stage.
- **Do not remove `maxcpus`** u-boot setting — it enables the second CPU core needed for real-time sample processing.
- **Do not set `enable_charon=0`** unless intentionally disabling mesh mode.

## Testing

### Unit tests (`tests/` directory)
```bash
cd tests && make check
```
- Self-contained C tests using a minimal assert-based harness (`test_harness.h`)
- Each test file `#include`s the `.c` under test directly, allowing access to `static` functions
- No external dependencies beyond the standard library and `-lm`
- Tests: `test_crc`, `test_tcp_subs`, `test_timers`, `test_cw_tone`, `test_cw_tone_channel`, `test_cw_cfo_detection`, `test_channel_model`, `test_ofdm` (needs liquid-dsp/fftw; includes the over-the-air path: TX output played into the RX gate with CFO)
- CI runs these first; build proceeds only if all pass

### RF channel simulator (`sim/`)
```bash
make -C sim                                  # charon_sim + rfchan (host gcc, libzmq)
python3 sim/run_scenarios.py --quick         # CI scenario subset, no root
sudo sim/netns_run.sh                        # full stack: netns + TAP + ping/iperf3
sim/netns_run.sh                             # same, rootless (user namespaces, static routing)
```
- `charon_sim` links `pluto.c` (unmodified) against `sim/iio_zmq.c`, a fake libiio talking to `rfchan`
- `rfchan` models CFO/SFO from per-node oscillators (incl. DCXO / `xo_correction` / ext refclk),
  noise, path loss, multipath, phase noise, DC, IQ imbalance, LO leakage, interferers, AGC, ADC
- Ground truth (true CFO/SFO/SNR, DCXO codes) in `sim/runs/<scenario>/gt.jsonl`
- `--pluto-test` passes in the simulator with `node.0.self_isolation_db=50`
- `wide_cfo` scenario: 40 ppm offset (36.6 kHz), link works from the first frame and the XO loop converges
- See `sim/README.md` for config keys and model assumptions

### Example programs (`example/` directory)
- `ofdm_loopback_example` — validates OFDM TX/RX in loopback without RF (uses QAM-16)
- `ofdm_file_transfer` — simulates multi-frame file transfer
- `ofdm_channel_test` — OFDM under channel impairments
- Run: `cd example && make && ./ofdm_loopback_example`
- Automated tests: `cd example && ./test.sh`

### On-device testing (via SSH)
- `ssh root@192.168.2.1` (password: `analog`)
- Restart: `/etc/init.d/S100-start_charon restart`
- Performance: `iperf3 -c <remote_ip>` (iperf3 server auto-starts on PlutoSDR)

### Profiling (`deploy_callgrind.sh`)
- Deploys and runs Callgrind/Valgrind on-device for performance analysis

### CI (`.github/workflows/nomod.yml`)
- GitHub Actions on ubuntu-24.04
- **Stage 1**: Builds and runs unit tests (`cd tests && make check`)
- **rf-sim** (after tests pass): builds the simulator, runs `run_scenarios.py --quick` and a 3-node `netns_run.sh`
- **Stage 2** (after tests pass): Cross-compiles charon binary with full toolchain
- **Stage 3**: Builds full PlutoSDR firmware image
- Applies `buildroot_static_libs.patch` to buildroot before building
- Uploads artifacts: `charon` binary, `out.txt` disassembly, and `plutosdr-fw/build/` firmware
- Triggered on push/PR to `master` and `dev` branches, and manual dispatch

## Runtime Configuration

All parameters stored in PlutoSDR u-boot environment (set via `fw_setenv` on-device, read via `fw_printenv` in `config.c`; `CHARON_ENV_FILE=<file>` reads `key=value` lines from a file instead). Unset or empty variables fall back to compiled-in defaults, as do timeouts <= 0, `max_tcp_segs` < 1, `dcxo_ppb_per_lsb` = 0, a `sample_freq_hz` other than 1400000 and a `tx_output_power_minus_dbm` outside 0..89 (negative retry counts are clamped to 0):

| Variable | Default | Purpose |
|----------|---------|---------|
| `enable_charon` | 1 | Start daemon on boot; exits immediately if 0 |
| `ref_correction_ppm` | 6.15 | Frequency correction (**most critical** — narrow OFDM needs <1 ppm) |
| `freq_rxtx_hz` | 915000000 | Operating frequency (915 MHz ISM) |
| `sample_freq_hz` | 1400000 | Hardware sample rate delivered to software (AD9361 decimates internally; fixed, do not change) |
| `rf_bandwidth` | 1400000 | Analog filter bandwidth (1.4 MHz); values outside 0.8..2 × the sample rate fall back to the default |
| `tx_output_power_minus_dbm` | 10 | TX power stored as positive; negated in code (-10 dBm / 100 uW, FCC Part 15) |
| `max_short_retrans` | 8 | Retries for <128 byte frames |
| `max_long_retrans` | 1 | Retries for >=128 byte frames |
| `bcast_retrans` | 1 | Broadcast repeats (extra transmissions, deduplicated by the receiver) |
| `bat_ogm_interval` | 10000 | Batman OGM interval (ms) |
| `ack_delay_timeout` | 25000 | ACK wait timeout (usec) |
| `symbol_delay_timeout` | `(OFDM_M+CP_LEN+TAPER_LEN)*2` ≈ 268 | TX delay after RX (usec) |
| `max_tcp_segs` | 2 | TCP window size limit (segments) |
| `usb_batman_if` | 0 | Whether USB interface participates in batman-adv (0 = standard bridge mode) |
| `max_tcp_share_backoff` | `symbol_delay_timeout * 12` | Max backoff for TCP connection sharing |
| `dcxo_ppb_per_lsb` | 2.5 | DCXO fine-tune gain in ppb per `dcxo_tune_fine` LSB; sign = direction (positive: larger code raises frequency). Measure per board |
| `ipaddr` | (from usb0) | Override mesh-bridge IP address |
| `no_batman` | 0 | 1 = no batman-adv: ofdm0 is a plain L2 link, next hop = destination MAC (simulator) |
| `cpu_mask` | 2 | `taskset` mask charon pins itself to; 0 = don't pin |

Set defaults on-device with: `sh /root/set_charon_env.sh`

## Network Bridge Architecture

```
Host USB <-> usb0 <-> mesh-bridge <-> bat0 (batman-adv) <-> ofdm0 (TAP) <-> Charon <-> RF
```

- `ofdm0`: TAP device with MAC derived from PlutoSDR USB IP
- `bat0`: batman-adv mesh interface
- `mesh-bridge`: Linux bridge joining bat0 and usb0
- Charon ethernet frame type: `0x0420` with 4-byte PID for duplicate detection
- ACK frames: 10 bytes — MAC of the node being ACKed + pid of the ACKed frame (`CHARON_ACK_LEN`). Not compatible with builds that send 6-byte ACKs
- `usb_batman_if=0` (default): standard bridge — usb0 and bat0 bridged together
- `usb_batman_if=1`: usb0 also added to batman-adv (non-batman clients see mesh via ARP, less OGM traffic, slower discovery)
- `charon` is pinned to CPU core 1 via `taskset` at startup (requires `maxcpus=2` u-boot env)

## Performance Expectations

- Good link: RSSI > -100 dBm, EVM < -20 dB, TCP ~117 Kbps (single hop)
- Multi-hop: ~40% throughput reduction per hop
- Frequency calibration is critical: measure with spectrum analyzer, adjust `ref_correction_ppm`
- DCXO boards: measure `dcxo_ppb_per_lsb` once by transmitting a tone, stepping `dcxo_tune_fine` by e.g. +1000 (`iio_attr -d ad9361-phy dcxo_tune_fine <n>`), and dividing the carrier shift in ppb by 1000

## Regulatory

Default 915 MHz @ -10 dBm complies with FCC Part 15 unlicensed operation. Verify local regulations before operating. See `REGULATIONS` file.
