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

#include <iio.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <complex.h>

#include "timers.h"

#include "liquid/liquid.h"

#include "ofdm_conf.h"
#include "ofdm_tx.h"
#include "ofdm_rx.h"
#include "pluto.h"
#include "ethernet.h"
#include "tap_device.h"
#include "cw_tone.h"

static unsigned int ofdm_M;
static unsigned int ofdm_cp_len;
static unsigned int ofdm_taper_len;
static unsigned int ofdm_payload_len;

static float complex ofdm_symbol_buffer[(OFDM_M + CP_LEN)*20];   // time-domain buffer
static unsigned char ofdm_header[8];            // header data
static unsigned char ofdm_payload[32*1024]; 
static unsigned char ofdm_p[OFDM_M];                 // subcarrier allocation (null/pilot/data)
static int ofdm_last_symbol;

static ofdmflexframegen ofdm_fg;

static timer_obj *timer1;
static uint32_t out_pid;
const int charon_added_length = 4 + sizeof(eth_hdr);//charon frame adds 1 eth_hdr to the batframe. 
                                        //then we add 4 pid bytes for detecting and dropping re-trans

///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
int ofdm_get_sample_count( int payload_len ) {

  ofdmflexframegen_assemble(ofdm_fg, ofdm_header, ofdm_payload, payload_len);

  unsigned int ofdm_sample_count = ofdmflexframegen_getframelen(ofdm_fg);

  fprintf(stderr, "ofdm_get_sample_count: len: %d samples: %d\n", payload_len, ofdm_sample_count);
  return ofdm_sample_count;
}

///////////////////////////////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////////////////////////////
void init_ofdm_tx() {

    ofdm_M = OFDM_M;                // number of subcarriers
    ofdm_cp_len = CP_LEN;           // cyclic prefix length
    ofdm_taper_len = TAPER_LEN;         // taper length
    ofdm_payload_len = PAYLOAD_LEN;     // length of payload (bytes)


    // initialize frame generator properties
    ofdmflexframegenprops_s ofdm_fgprops;
    ofdmflexframegenprops_init_default(&ofdm_fgprops);


    ofdm_fgprops.check           = OFDM_CRC;
    ofdm_fgprops.fec0            = OFDM_FEC0; 
    ofdm_fgprops.fec1            = OFDM_FEC1;
    ofdm_fgprops.mod_scheme      = OFDM_MODULATION; 

     ofdmframe_init_default_sctype(ofdm_M, ofdm_p);
     ofdm_fg = ofdmflexframegen_create(ofdm_M,ofdm_cp_len,ofdm_taper_len,ofdm_p,&ofdm_fgprops);

    ofdmflexframegen_print(ofdm_fg);

      
    ofdm_get_sample_count(1);
    ofdm_get_sample_count(256);
    ofdm_get_sample_count(128);
    ofdm_get_sample_count(1024);
    ofdm_get_sample_count(1600);
    ofdm_get_sample_count(2000);

    timer1 = create_timer();
}


////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Returns the number of samples put on the air (0: nothing sent).
int do_ofdm_tx( uint8_t *buffer, int len, int is_retrans, int do_dump_rx, int is_broadcast, uint8_t *dst_ofdm0_mac, uint32_t pid ) {

 long long elapsed;
 int tx_samples = 0;
 int remaining;
 charon_frame *charonframe = (charon_frame *) &ofdm_payload[0];  
 eth_hdr *ethhdr_charon = (eth_hdr *) &(charonframe->ethhdr_charon);

 out_pid = pid;
 
 int tlen = len;
  tlen += charon_added_length; 

  if( !is_broadcast && memcmp( dst_ofdm0_mac, ofdm0_mac, 6)==0) return 0; //don't send to ourself

  //fill-in the charon portion of the frame
    //first 4 bytes are either pid  or ack magic
    if(len>0) {
      memcpy( &(charonframe->first_four) , &out_pid, 4);  //normal frame
    }
    else {
      //ack frame: who is being ACKed, and for which frame
      memcpy( ofdm_payload, dst_ofdm0_mac, 6 );
      memcpy( &ofdm_payload[6], &out_pid, 4 );
      tlen = CHARON_ACK_LEN;
      goto do_send;
    }

    ethhdr_charon->eth_type = htons( ETH_CHARON_TYPE );

    if( is_broadcast ) {
      memcpy( &(ethhdr_charon->dst_mac), mac_all_one, 6);
    }
    else {
      memcpy( &(ethhdr_charon->dst_mac), dst_ofdm0_mac, 6);
    }

    memcpy( &(ethhdr_charon->src_mac), ofdm0_mac, 6);

  //fill the rest of ofdm_payload with the buffer skipping past charon offset bytes
  //note that len==0 for ACKS, so we use tlen to tx
    memcpy(&ofdm_payload[charon_added_length], buffer, len);

do_send:
  timer_reset(timer1);

  // Transmit CW tone for coarse CFO estimation.  The tone precedes the
  // OFDM frame so the remote receiver can acquire frequency offset before
  // the OFDM PLCP kicks in.
  {
    static float complex cw_buf[CW_TONE_TX_MAX_SAMPLES];
    int cw_len = 0;
    cw_tone_get_tx_samples(cw_buf, &cw_len);
    pluto_transmit(cw_buf, cw_len, 0, 0);
    tx_samples = cw_len;
  }

  ofdmflexframegen_assemble(ofdm_fg, ofdm_header, ofdm_payload, tlen);
  elapsed = timer_elapsed_usec(timer1);

  fprintf(stderr, ", frame assembly time: %lld usec, tlen %d", elapsed, tlen);

  // Write exactly the frame's samples.  Filling whole 20-symbol chunks left
  // up to 1.1 ms of zeros behind the frame, during which this node was still
  // "transmitting" (receiver detuned) and deaf to a prompt ACK.
  remaining = (int) ofdmflexframegen_getframelen(ofdm_fg) * (OFDM_M+CP_LEN);

  timer_reset(timer1);
  while(1) {
    int chunk = (remaining > (OFDM_M+CP_LEN)*20) ? (OFDM_M+CP_LEN)*20 : remaining;

    ofdm_last_symbol = ofdmflexframegen_write(ofdm_fg, ofdm_symbol_buffer, chunk );
    remaining -= chunk;
    pluto_transmit(ofdm_symbol_buffer, chunk, do_dump_rx, remaining==0); 
    tx_samples += chunk;

    if(remaining==0) {
      elapsed = timer_elapsed_usec(timer1);
      fprintf(stderr, ", frame tx time: %lld usec", elapsed);
      return tx_samples;
    }
  }
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
int ofdm_tx_loopback(uint8_t *payload, int len) {
  int i;

  ofdmflexframegen_assemble(ofdm_fg, ofdm_header, payload, len);

  while(1) {
    ofdm_last_symbol = ofdmflexframegen_write(ofdm_fg, ofdm_symbol_buffer, (OFDM_M+CP_LEN));

    for (i = 0; i < OFDM_M + CP_LEN; i++) {
      do_ofdm_rx(ofdm_symbol_buffer[i]);
    }

    if(ofdm_last_symbol) {
      ofdmflexframegen_print(ofdm_fg);
      return 0;
    }
  }
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Like ofdm_tx_loopback but pushes symbols through pluto_transmit (real RF hardware).
// The RX side picks up the frame via TX-RX coupling on the AD9361.
//
// Interleaves pluto_receive() between TX symbol pushes so the demodulator
// processes coupled-back samples in real time.  Never passes is_last=1
// because that flushes the RX buffer, discarding coupled-back samples.
// The caller is responsible for flushing any remaining TX data if needed.
////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
int ofdm_tx_loopback_rf(uint8_t *payload, int len) {
  int i;

  ofdmflexframegen_assemble(ofdm_fg, ofdm_header, payload, len);

  while(1) {
    ofdm_last_symbol = ofdmflexframegen_write(ofdm_fg, ofdm_symbol_buffer, (OFDM_M+CP_LEN)*20);

    pluto_receive();
    pluto_transmit(ofdm_symbol_buffer, (OFDM_M+CP_LEN)*20, 0, 0);

    if(ofdm_last_symbol) {
      // Push remaining TX samples without flushing RX.
      pluto_transmit_flush_tx();

      // Pump RX to catch coupled-back samples that arrive after TX
      // completes (AD9361 pipeline latency).  Push trailing silence
      // to keep the TX DMA active so the AD9361 stays in FDD mode.
      for (i = 0; i < (OFDM_M+CP_LEN)*20; i++)
        ofdm_symbol_buffer[i] = 0.0f + 0.0f * _Complex_I;

      for (i = 0; i < 10; i++) {
        pluto_transmit(ofdm_symbol_buffer, (OFDM_M+CP_LEN)*20, 0, 0);
        pluto_transmit_flush_tx();
        pluto_receive();
      }

      return 0;
    }
  }
}
