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
#include "timers.h"

#include <iio.h>
#include <stdlib.h>
#include <stdio.h>
#include <time.h>
#include <string.h>
#include <math.h>
#include <sys/time.h>
#include <complex.h>
#include "liquid/liquid.h"

#include "pluto.h"
#include "ofdm_conf.h"
#include "ofdm_rx.h"
#include "ofdm_tx.h"
#include "charon.h"
#include "fftw3.h"
#include "ofdm.h"
#include "tap_device.h"
#include "crc.h"
#include "ethernet.h"
#include "config.h"
#include "cw_tone.h"

static unsigned int M = OFDM_M;        // number of subcarriers
static unsigned int cp_len = CP_LEN;   // cyclic prefix length
static unsigned int taper_len = TAPER_LEN; // taper length
static unsigned char p[OFDM_M];         // subcarrier allocation (null/pilot/data)
static void * userdata;            // user-defined data

static ofdmflexframesync fs;


static long long time_start;
static long long time_secs;
static long long kbps;
static float per;
static long long rx_gain;
static float rssi_dbm;

static struct timeval start;
static struct timeval end;
static long long kbit_bytes;
static long long kbit_count;
static long long drate;
static long long drate_bps;

static int total_good_frames=0;
static int total_bad_frames=0;
static int64_t total_bytes=0;

static struct ofdmflexframesync_s *_q;
static struct ofdmframesync_s *_qq;
static uint8_t frame_buffer[MAX_FRAME_LEN];
static int frame_len;

static uint32_t in_pid;
static uint8_t ack_mac[6];
static uint8_t rec_ack[6];
static int is_broadcast = 0;
static int is_ack=0;
static int is_accept=0;

static int data_rate_kbps;

static int loopback_mode = 0;
int loopback_rx_ok = 0;
unsigned char loopback_rx_payload[PAYLOAD_LEN];
int loopback_rx_payload_len = 0;

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void ofdm_rx_set_loopback(int enable) {
  loopback_mode = enable;
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// CW-tone gate (see do_ofdm_rx_batch).
#define RX_GATE_TIMEOUT 512   // samples to wait for the PLCP preamble after a CW tone
#define RX_GATE_CHUNK   64    // samples fed to the frame synchronizer between gate checks

static int   rx_gate_open;          // CW tone seen: samples are de-rotated and fed to framesync
static int   rx_gate_frame;         // framesync found the preamble since the gate opened
static int   rx_gate_count;         // samples fed while still waiting for the preamble
static float rx_cw_cfo;             // CW-tone CFO the open gate de-rotates by (cycles/sample)
static float complex rx_derot;      // de-rotation phasor
static float complex rx_derot_step; // per-sample phasor increment

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Close the gate and go back to hunting for a CW tone.
static void rx_gate_close(void) {
  rx_gate_open = 0;
  rx_gate_frame = 0;
  rx_gate_count = 0;
  cw_tone_reset();
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
void ofdm_rx_reset(void) {
  ofdmflexframesync_reset(fs);
  rx_gate_close();
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////
int ofdm_rx_state() {

  if(_q == NULL) {
    _q = fs;
    _qq = _q->fs;
  }

  return _qq->state; 
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////
// Carrier sense for the MAC: a frame is being received, or a CW tone has just
// announced one (about 200 samples before liquid finds the preamble).
int ofdm_rx_channel_busy(void) {
  return rx_gate_open || ofdm_rx_state() != OFDMFRAMESYNC_STATE_SEEKPLCP;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////
// XO (DCXO / xo_correction) tuning from CRC-valid frames.
//
// The frame's CFO is the CW-tone estimate the samples were de-rotated by
// plus the residual liquid's nco_rx holds at the end of the frame (S0
// estimate from the preamble, refined by pilot tracking over the payload).
// Taking it only from CRC-valid frames means a false CW-tone detection or a
// corrupt frame can never steer the XO, and averaging XO_CFO_AVG_FRAMES of
// them keeps the number of XO writes (each a PLL re-lock) low.
//
// The averaged correction is applied after the frame completes (or when
// the stream is idle) so the PLL re-lock doesn't disrupt the IQ stream.
#define XO_CFO_AVG_FRAMES 8

static double xo_cfo_sum = 0.0;          // cycles/sample
static int    xo_cfo_count = 0;
static float  pending_xo_cfo = 0.0f;     // cycles/sample
static int    pending_xo_valid = 0;

////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////
static void ofdm_rx_accumulate_xo_cfo(void) {
  float cfo = rx_cw_cfo + nco_crcf_get_frequency(_qq->nco_rx) / (2.0f * (float)M_PI);   // cycles/sample

  xo_cfo_sum += cfo;
  if (++xo_cfo_count < XO_CFO_AVG_FRAMES)
    return;

  pending_xo_cfo = (float)(xo_cfo_sum / xo_cfo_count);
  pending_xo_valid = 1;
  xo_cfo_sum = 0.0;
  xo_cfo_count = 0;
  fprintf(stderr, "\nXO_CFO: avg of %d good frames = %.1f Hz",
          XO_CFO_AVG_FRAMES, pending_xo_cfo * (float)sample_freq_hz);
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////
void ofdm_rx_apply_pending_xo(void) {
  if (pending_xo_valid) {
    pluto_apply_pss_xo_correction(pending_xo_cfo);
    pending_xo_valid = 0;
    pending_xo_cfo = 0.0f;
  }
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////
int ofdm_rx_callback(unsigned char *  _header,
int              _header_valid,
unsigned char *  _payload,
unsigned int     _payload_len,
int              _payload_valid,
framesyncstats_s _stats,
void *           _userdata) {

  if (loopback_mode) {
    loopback_rx_ok = 0;
    if (_header_valid && _payload_valid) {
      loopback_rx_ok = 1;
      loopback_rx_payload_len = _payload_len;
      if (_payload_len <= PAYLOAD_LEN)
        memcpy(loopback_rx_payload, _payload, _payload_len);
      fprintf(stderr, "  RSSI: %.2f dB, EVM: %.2f dB\n", _stats.rssi, _stats.evm);
      ofdmflexframesync_print(fs);
    }
    return 0;
  }

charon_frame *charonframe = (charon_frame *) &_payload[0];  //skip past pid area
eth_hdr *ethhdr_charon = (eth_hdr *) &(charonframe->ethhdr_charon);

in_pid=0;
is_broadcast = 0;
is_ack=0;
is_accept=0;

  if(data_rate_kbps==0) {
    unsigned int sc, n_data = 0;
    for(sc = 0; sc < M; sc++) if( p[sc] == OFDMFRAME_SCTYPE_DATA ) n_data++;
    data_rate_kbps = (((sample_freq_hz / DECIMATE_INTERPOLATE_FACTOR)/(OFDM_M+CP_LEN)) * (n_data*_stats.mod_bps)) /1e3;
    data_rate_kbps *= (64.0/72.0);   //adjust for FEC coding rate: SECDED (64/72), inner FEC is NONE (rate 1.0)
  }

  lbt_backoff();  //we received something, so wait at least an ofdm symbol before transmitting

  if( _header_valid && _payload_valid ) {

    // CRC-valid frame from a peer: its end-of-frame NCO frequency is a
    // reliable CFO measurement (see ofdm_rx_accumulate_xo_cfo).
    if( _payload_len==CHARON_ACK_LEN || (_payload_len > (unsigned int) charon_added_length &&
                            memcmp( &(ethhdr_charon->src_mac), ofdm0_mac, 6) != 0) )
      ofdm_rx_accumulate_xo_cfo();

    if( _payload_len==CHARON_ACK_LEN) {
      memcpy(rec_ack, _payload, 6);
      memcpy(&in_pid, &_payload[6], 4);   //the frame this ACK is for

      if( memcmp(rec_ack, ofdm0_mac, 6)==0) {
        is_ack=1;
        is_accept=1;
      }
      else {
        fprintf(stderr, "\nACK_NOT_FOR_US  %02x:%02x:%02x:%02x:%02x:%02x",
            rec_ack[0],
            rec_ack[1],
            rec_ack[2],
            rec_ack[3],
            rec_ack[4],
            rec_ack[5]
          );
        if(tcp_share_backoff<max_tcp_share_backoff) tcp_share_backoff += symbol_delay_timeout; 
        return 0;
      }
    }
    else {
      is_ack=0;

      //too short for the Charon header, or too long for any frame we send
      if( _payload_len <= (unsigned int) charon_added_length ||
          _payload_len - charon_added_length > sizeof(frame_buffer) ) {
        fprintf(stderr,"\nRF_IN-> dropped (bad length %u)", _payload_len);
        return 0;
      }

      if( ethhdr_charon->eth_type == htons( ETH_CHARON_TYPE ) ) {
        memcpy( &in_pid, &(charonframe->first_four), 4 );

        is_accept=1;
        if( memcmp( &(ethhdr_charon->dst_mac), mac_all_one, 6) == 0 ) is_broadcast=1;


        if( memcmp( &(ethhdr_charon->src_mac), ofdm0_mac, 6) == 0 ) {
          fprintf(stderr,"\nRF_IN-> dropped (srcmac==ofdm0_mac)");
          return 0;
        }

        if( !is_broadcast && memcmp( &(ethhdr_charon->dst_mac), ofdm0_mac, 6) != 0 ) {
          fprintf(stderr,"\nRF_IN-> not-acking. drop (dstmac!=ofdm0_mac)");
          if(tcp_share_backoff<max_tcp_share_backoff) tcp_share_backoff += symbol_delay_timeout;
          return 0;
        }

        memcpy( ack_mac, &(ethhdr_charon->src_mac), 6);

      }
      else {
        return 0;
      }
    }

  }

  if(_q == NULL) {
    _q = fs;
    _qq = _q->fs;
  }


  if(time_start==0) {
    time_start = time(NULL);
  }
  else {
    time_secs = time(NULL)-time_start;
  }

  if(_header_valid && !_payload_valid) {

    //ths seems to be working well
    if(_stats.rssi > -25) {
      pluto_bump_agc_down( (-(_stats.rssi+25)) / 3);
    }
    else if(_stats.rssi < -30) {
      pluto_bump_agc_up( (-(_stats.rssi+30)) / 3);
    }
  }

  if(_header_valid && _payload_valid && is_accept) {

    if(first_rx_after_agc_reset) {
      first_rx_after_agc_reset=0;
      rx_gain = pluto_get_in_gain();
      pluto_set_in_gain( pluto_get_in_gain() + 15 );
    }

    if(!is_ack) {
      frame_len = _payload_len - charon_added_length;
      memcpy(frame_buffer, &_payload[charon_added_length], frame_len);
    }

    rx_gain = pluto_get_in_gain();
    rssi_dbm = (float) -rx_gain + _stats.rssi + 12.0f -4.7;  //12dB for OFDM crest factor @ p = 10e-7,  -4.7 dB for QAM crest

    reset_agc_timer(); 

    //ths seems to be working well
    if( _stats.evm > -28 ) {
      if(_stats.rssi > -20 && rx_gain > 12) {
        pluto_bump_agc_down(-(_stats.rssi+25)/3);
      }
      else if(_stats.rssi < -26 && rx_gain <73) {
        pluto_bump_agc_up(-(_stats.rssi+26)/3);
      }
    }

    //we didn't transmit this and it is an ack frame,  cancel tx retries
    if( is_ack ) {
      fprintf(stderr, "\nRF_IN-> GOT ACK, %02x:%02x:%02x:%02x:%02x:%02x",
          rec_ack[0],
          rec_ack[1],
          rec_ack[2],
          rec_ack[3],
          rec_ack[4],
          rec_ack[5]
        );
      do_got_ack(in_pid);
      return 0;
    }

    if(!is_ack ) { 

      //broadcasts are repeated bcast_retrans times, so dedup them too (no ACK)
      if( is_dup(in_pid) ) {
        fprintf(stderr, "\nRF_IN->dropping duplicate.%s gain: %lld", is_broadcast ? "" : "  sending ACK,", rx_gain);
        if(!is_broadcast) do_send_ack(ack_mac, in_pid);
        return 0;
      }
      
      add_dup(in_pid);
      if(!is_broadcast) do_send_ack(ack_mac, in_pid);

      if( write_tap_dev(frame_buffer, frame_len) == frame_len) {
        fprintf(stderr, "\nRF_IN->TAPDEV_OUT_, len=%d, rssi: %3.1f dBm, rx EVM %3.1f dB, in-gain: %lld dB, d-rate %d Kbps, ", frame_len, rssi_dbm, _stats.evm, rx_gain, data_rate_kbps);
        fprintf(stderr,"#sub-carriers=%d, mod: %s", OFDM_M, modulation_types[_stats.mod_scheme].name);
      }
    }


    total_good_frames++;
    total_bytes += frame_len;

    drate += _stats.num_framesyms * _stats.mod_bps;
    kbit_bytes += frame_len; 
    gettimeofday(&end, NULL);

    if(kbit_count++==4 ) {
      kbps = (long long) ((kbit_bytes*8L*1e3L)/ ( (end.tv_sec*1e6+end.tv_usec) - (start.tv_sec*1e6+start.tv_usec)) );
      drate_bps = (long long) ((drate*1e3L)/ ( (end.tv_sec*1e6+end.tv_usec) - (start.tv_sec*1e6+start.tv_usec)) );
      
      gettimeofday(&start, NULL);
      kbit_count=0;
      kbit_bytes=0;
      drate = 0;
    }

  }
  else {
    total_bad_frames++;
    if(time(NULL)%4==0) {
      kbps=0;
      drate_bps=0;
    }
  }

  if(total_good_frames>0) per = (float) ( (float) total_bad_frames / (float) (total_good_frames+total_bad_frames)) * 100.0f;

  // Frame is complete — safe to apply deferred XO correction now.
  ofdm_rx_apply_pending_xo();

  return 0;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////
void init_ofdm_rx(void) {

  ofdmframe_init_default_sctype(M, p);  //default pilot/guard-nulls allocation

  fs = ofdmflexframesync_create(M, cp_len, taper_len, p, ofdm_rx_callback, userdata);

  ofdmflexframesync_print(fs);

  // Eagerly cache the inner-sync pointers so do_ofdm_rx() can access them
  // before the first call to ofdm_rx_state().
  _q  = fs;
  _qq = _q->fs;

  cw_tone_init();
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////
// A CW tone was detected: open the gate.  From here on samples are
// de-rotated by the tone's CFO estimate and fed to the frame synchronizer.
////////////////////////////////////////////////////////////////////////////////////////////////////////
static void rx_gate_open_on_cw_tone(void) {
  float w;

  rx_cw_cfo = cw_tone_get_freq_offset();   // cycles/sample
  w = -2.0f * (float)M_PI * rx_cw_cfo;
  rx_derot = 1.0f;
  rx_derot_step = cosf(w) + sinf(w) * _Complex_I;

  rx_gate_open = 1;
  rx_gate_frame = 0;
  rx_gate_count = 0;

  fprintf(stderr, "\nCW_TONE: CFO=%.6f rad/samp (%.1f Hz, metric=%.3f)",
          2.0f * (float)M_PI * rx_cw_cfo,
          rx_cw_cfo * (float)sample_freq_hz,
          cw_tone_get_peak());
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
void do_ofdm_rx(float complex sample) {
  do_ofdm_rx_batch(&sample, 1);
}

////////////////////////////////////////////////////////////////////////////////////////////////////////
// RX sample path.  Every frame on the air starts with a CW tone (cw_tone.c),
// and the receiver uses it two ways:
//
//  - Gate: liquid's preamble search (an FFT every M/2 samples) only runs
//    after a tone has been seen.  While the channel is idle the cheap CW
//    correlator is all that runs.  The gate stays open until the frame it
//    announced is finished, or for RX_GATE_TIMEOUT samples if no preamble
//    follows (false detection), then the hunt for the next tone resumes.
//
//  - Wide CFO capture: samples are de-rotated by the tone's CFO estimate
//    before the frame synchronizer sees them.  liquid's own preamble
//    detection only tolerates about +/-12 kHz; the tone estimator covers
//    +/-175 kHz, so nodes with poor crystals can still hear each other and
//    then pull their references together.  liquid's nco_rx tracks whatever
//    residual is left.
//
// The cost of the gate is that a frame whose tone is missed is lost; the
// tone is detectable several dB below the SNR the QPSK payload needs.
//
// Loopback mode (self tests) feeds frames that have no CW tone, so there the
// frame synchronizer sees every sample unchanged.
////////////////////////////////////////////////////////////////////////////////////////////////////////
void do_ofdm_rx_batch(float complex *samples, int n) {
  float complex buf[RX_GATE_CHUNK];
  int i = 0;
  int j;

  if (loopback_mode) {
    ofdmflexframesync_execute(fs, samples, (unsigned int)n);
    return;
  }

  while (i < n) {

    if (!rx_gate_open) {
      while (i < n) {
        if (cw_tone_execute(samples[i++])) {
          rx_gate_open_on_cw_tone();
          break;
        }
      }
      continue;
    }

    int chunk = (n - i > RX_GATE_CHUNK) ? RX_GATE_CHUNK : (n - i);
    for (j = 0; j < chunk; j++) {
      buf[j] = samples[i + j] * rx_derot;
      rx_derot *= rx_derot_step;
    }
    rx_derot /= cabsf(rx_derot);   // keep the phasor on the unit circle
    i += chunk;

    // The callback can send an ACK, which resets the receiver (and this
    // gate) before execute returns.
    ofdmflexframesync_execute(fs, buf, (unsigned int)chunk);
    if (!rx_gate_open)
      continue;

    if (_qq->state != OFDMFRAMESYNC_STATE_SEEKPLCP) {
      rx_gate_frame = 1;
    }
    else if (rx_gate_frame) {
      rx_gate_close();              // frame finished
    }
    else if ((rx_gate_count += chunk) >= RX_GATE_TIMEOUT) {
      ofdmflexframesync_reset(fs);  // no preamble followed the tone
      rx_gate_close();
    }
  }
}
