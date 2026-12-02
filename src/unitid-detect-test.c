// unitid-detect-test: MDC-1200, FleetSync (1200 and 2400 bit/s) and DTMF
// bursts made here, in noise, over a CTCSS tone, before and after voice, at
// odd timing, read back; nothing read from voice or noise alone
// SPDX-License-Identifier: GPL-3.0-or-later
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "unitid-detect.h"

#define FS 8000.0
static float Buf[8000 * 20];
static int N;
static double Phase;
static unsigned Seed = 11;

static float gauss(void){
  Seed = Seed * 1103515245u + 12345u; float const u1 = ((Seed >> 8) + 1.0f) / 16777217.0f;
  Seed = Seed * 1103515245u + 12345u; float const u2 = (Seed >> 8) / 16777216.0f;
  return sqrtf(-2 * logf(u1)) * cosf(2 * (float)M_PI * u2);
}
static void tone(double hz,double seconds,double amp){
  for(long k = 0; k < lrint(seconds * FS) && N < (int)(sizeof Buf / sizeof Buf[0]); k++){
    Phase += 2 * M_PI * hz / FS;
    Buf[N++] += (float)(amp * cos(Phase));
  }
}
static void silence(double seconds){
  for(long k = 0; k < lrint(seconds * FS); k++)
    Buf[N++] = 0;
}
static void voice(double seconds){ // harmonics with a moving pitch and syllables
  for(long k = 0; k < lrint(seconds * FS); k++){
    double const t = k / FS,f0 = 140 + 30 * sin(2 * M_PI * 0.7 * t),env = 0.5 + 0.5 * sin(2 * M_PI * 4 * t);
    double v = 0;
    for(int h = 1; h <= 20; h++)
      v += sin(2 * M_PI * f0 * h * t + h) / h * (h * f0 > 300 && h * f0 < 3000 ? 1.0 : 0.3);
    Buf[N++] += (float)(0.15 * env * v);
  }
}
// Fractional bit timing, as a transmitter's: each bit from its own start
// time (Clock, in samples, fractional), the tone's phase continuous in
// time, not stepped a whole sample at a time (which would leave it up to
// a sample's worth of phase off at the bit's end)
static double Clock;
static void bit_tone(double hz,double baud,double amp){
  double const end = Clock + FS / baud;
  for(long n = (long)ceil(Clock); n < end; n++)
    Buf[n] += (float)(amp * cos(Phase + 2 * M_PI * hz * (n - Clock) / FS));
  Phase += 2 * M_PI * hz * (end - Clock) / FS;
  Clock = end;
  if((long)ceil(Clock) > N)
    N = (int)ceil(Clock);
}

// MDC-1200: op, arg, unit; XOR-precoded MSK (the sign at each bit boundary is the bit)
static void mdc(uint8_t op,uint8_t arg,uint16_t unit,double amp,int invert){
  uint8_t data[14] = {op,arg,(uint8_t)(unit >> 8),(uint8_t)unit};
  uint16_t const crc = uid_mdc_crc(data,4);
  data[4] = (uint8_t)crc; data[5] = (uint8_t)(crc >> 8);
  // the convolutional parity (not checked by the decoder; sent as radios do)
  int csr[7] = {0};
  for(int i = 0; i < 7; i++)
    for(int j = 0; j < 8; j++){
      for(int k = 6; k > 0; k--) csr[k] = csr[k - 1];
      csr[0] = (data[i] >> j) & 1;
      if((csr[0] + csr[2] + csr[5] + csr[6]) & 1)
	data[i + 7] |= (uint8_t)(1 << j);
    }
  uint8_t bits[24 + 40 + 112];
  int nb = 0;
  for(int i = 0; i < 24; i++) bits[nb++] = (uint8_t)(i & 1);        // preamble
  for(int i = 39; i >= 0; i--) bits[nb++] = (uint8_t)((UID_MDC_SYNC >> i) & 1);
  uint8_t lin[112];
  for(int k = 0; k < 112; k++) lin[k] = (data[k / 8] >> (k % 8)) & 1;
  for(int i = 0; i < 16; i++)                                        // interleave
    for(int j = 0; j < 7; j++)
      bits[nb + j * 16 + i] = lin[i * 7 + j];
  nb += 112;
  // the phase at the first boundary gives its sign; each bit's tone keeps
  // (1200 Hz: a whole cycle) or flips (1800: one and a half) the next's
  Phase = ((bits[0] ^ invert) ? 0 : M_PI) - 2 * M_PI * 1200 / FS * 0;
  for(int k = 0; k + 1 < nb; k++)
    bit_tone(bits[k + 1] == bits[k] ? 1200 : 1800,1200,amp);
  bit_tone(1200,1200,amp);   // (the carrier on a bit after, as a radio's is: the last bit's boundary in the audio)
}

// FleetSync: fleet, unit; FFSK at baud (1200: 1200/1800 Hz; 2400: 1200/2400 Hz)
static void fleetsync(int fleet,int unit,int to_unit,double baud,double amp){
  double const f1 = 1200,f0 = baud > 1200 ? 2400 : 1800;
  uint8_t m[6] = {0x02,0x00,(uint8_t)(fleet - 99),0,0,0};
  int const u = unit - 999,t = to_unit - 999;
  m[3] = (uint8_t)(u >> 4);
  m[4] = (uint8_t)(((u & 0xf) << 4) | ((t >> 8) & 0xf));
  m[5] = (uint8_t)t;
  uint32_t const w1 = (uint32_t)m[0] << 24 | (uint32_t)m[1] << 16 | (uint32_t)m[2] << 8 | m[3];
  uint32_t w2 = (uint32_t)m[4] << 24 | (uint32_t)m[5] << 16;
  // the check bits: from the CRC of the 48 bits (its low bit 0), then the
  // parity of all 63 in the low bit
  unsigned const c = uid_fs_crc(w1,w2) & ~1u;   // (with the check bits 0, its parity is the 48's)
  w2 |= c;
  if(uid_fs_crc(w1,w2) != (w2 & 0xffff))
    w2 ^= 1;
  uint64_t bits = 0;
  for(int i = 0; i < 16; i++)                    // more preamble
    bit_tone((i & 1) ? f0 : f1,baud,amp);
  uint32_t const sync = 0xAAAA23EB;
  for(int i = 31; i >= 0; i--) bit_tone((sync >> i) & 1 ? f1 : f0,baud,amp);
  bits = (uint64_t)w1 << 32 | w2;
  for(int i = 63; i >= 0; i--) bit_tone((bits >> i) & 1 ? f1 : f0,baud,amp);
}

static void dtmf(char const *keys,double amp){
  static char const *const rows = "123A456B789C*0#D";
  static double const lo[4] = {697,770,852,941},hi[4] = {1209,1336,1477,1633};
  for(char const *p = keys; *p; p++){
    int const i = (int)(strchr(rows,*p) - rows);
    for(long k = 0; k < lrint(0.07 * FS); k++){
      double const t = k / FS;
      Buf[N++] += (float)(amp * (sin(2 * M_PI * lo[i / 4] * t) + sin(2 * M_PI * hi[i % 4] * t)));
    }
    silence(0.05);
  }
}

// One 25 ms burst of a key's tones: a block, not a press (talk-off)
static void dtmf_block(char key,double amp){
  static char const *const rows = "123A456B789C*0#D";
  static double const lo[4] = {697,770,852,941},hi[4] = {1209,1336,1477,1633};
  int const i = (int)(strchr(rows,key) - rows);
  for(long k = 0; k < lrint(0.025 * FS); k++){
    double const t = k / FS;
    Buf[N++] += (float)(amp * (sin(2 * M_PI * lo[i / 4] * t) + sin(2 * M_PI * hi[i % 4] * t)));
  }
}

static void start(void){ N = 0; Clock = 0; Phase = 0; memset(Buf,0,sizeof Buf); }
static void finish(double noise,double ctcss){
  double ph = 0;
  for(int k = 0; k < N; k++){
    ph += 2 * M_PI * 100.0 / FS;
    Buf[k] += (float)(noise * gauss() + ctcss * sin(ph));
  }
}
static int Bad;
static char Emergencies[256];
static void check_emergency(char const *want){
  int const ok = strcmp(Emergencies,want) == 0;
  printf("%-44s emergencies \"%s\"%s\n","",Emergencies,ok ? "" : "  FAIL");
  Bad += !ok;
}
static void expect(char const *what,char const *want){
  static struct unitid_detect u;
  uid_init(&u,(float)FS);
  for(int k = 0; k < N; k++)
    uid_sample(&u,Buf[k]);
  char got[256];
  uid_result(&u,got,sizeof got);
  uid_emergencies(&u,Emergencies,sizeof Emergencies);
  int const ok = strcmp(got,want) == 0;
  printf("%-44s \"%s\"%s\n",what,got,ok ? "" : "  FAIL");
  if(!ok)
    printf("%-44s  wanted \"%s\"\n","",want);
  Bad += !ok;
}

int main(void){
  start(); silence(0.3); mdc(0x01,0x80,0x1234,0.3,0); silence(0.3); finish(0.005,0);
  expect("MDC-1200 alone","MDC 1234");
  start(); silence(0.137); mdc(0x01,0x80,0xA05F,0.3,0); voice(3); finish(0.02,0.05);
  expect("MDC-1200, CTCSS under, voice after, noise","MDC A05F");
  start(); voice(2); Clock = N; mdc(0x01,0x00,0x0042,0.25,1); silence(0.2); finish(0.02,0.05);
  expect("MDC-1200 at the end, inverted","MDC 0042");
  start(); silence(0.2); Clock = N + 0.37; mdc(0x01,0x80,0xBEEF,0.3,0); finish(0.04,0);
  expect("MDC-1200 at a fraction of a sample, noisier","MDC BEEF");
  start(); silence(0.2); Clock = N; fleetsync(100,1001,1999,1200,0.3); voice(2); finish(0.02,0.05);
  expect("FleetSync 1200","FleetSync 100-1001");
  start(); silence(0.1); Clock = N + 0.6; fleetsync(234,4321,1999,1200,0.25); finish(0.03,0.05);
  expect("FleetSync 1200, odd timing, noisier","FleetSync 234-4321");
  start(); silence(0.2); Clock = N; fleetsync(150,2001,1999,2400,0.3); silence(0.2); finish(0.01,0.05);
  expect("FleetSync II (2400)","FleetSync II 150-2001");
  start(); silence(0.2); dtmf("4712",0.15); voice(2); finish(0.01,0.05);
  expect("DTMF ANI","DTMF 4712");
  start(); silence(0.2); Clock = N; mdc(0x01,0x80,0x1234,0.3,0); voice(2); Clock = N; mdc(0x01,0x00,0x1234,0.3,0); finish(0.02,0);
  expect("MDC at key-up and again at the end: once","MDC 1234");
  start(); silence(0.2); Clock = N; mdc(0x35,0x00,0x7777,0.3,0); voice(1); finish(0.01,0);
  expect("MDC call alert: its ID the addressee's, not kept","");
  start(); silence(0.2); Clock = N; mdc(0x63,0x85,0x7777,0.3,0); silence(0.3); Clock = N; mdc(0x01,0x80,0x1111,0.3,0); voice(1); finish(0.01,0);
  expect("a radio check, then the sender's PTT ID","MDC 1111");
  start(); silence(0.2); Clock = N; mdc(0x00,0x80,0x0815,0.3,0); voice(1); finish(0.01,0);
  expect("MDC emergency: the radio's ID","MDC 0815");
  check_emergency("MDC 0815");
  start(); silence(0.2); Clock = N; mdc(0x01,0x80,0x0815,0.3,0); voice(1); Clock = N; mdc(0x00,0x80,0x0815,0.3,0); silence(0.3); finish(0.01,0);
  expect("PTT ID and an emergency, one radio: once","MDC 0815");
  check_emergency("MDC 0815");
  start(); silence(0.2); Clock = N; mdc(0x01,0x80,0x0815,0.3,0); voice(1); finish(0.01,0);
  expect("a PTT ID alone","MDC 0815");
  check_emergency("");
  start(); silence(0.2); dtmf("12",0.15); silence(0.2);
  for(int b = 0; b < 12; b++){ dtmf_block('5',0.15); silence(0.2); }   // single blocks like a key, through the gap
  dtmf("345",0.15); silence(0.3); finish(0.005,0);
  expect("single unconfirmed blocks don't join two sequences","DTMF 12; DTMF 345");
  start(); silence(0.2); dtmf("4712",0.15); voice(3); dtmf("4712",0.15); silence(0.3); finish(0.01,0.05);
  expect("DTMF sent at key-up and again at the end: once","DTMF 4712");
  start(); silence(0.2); dtmf("12",0.15); voice(2); dtmf("345",0.15); silence(0.3); finish(0.01,0.05);
  expect("two DTMF sequences: apart","DTMF 12; DTMF 345");
  // Nothing
  start(); voice(8); finish(0.02,0.05);
  expect("voice alone","");
  start(); silence(8); finish(0.1,0);
  expect("noise alone","");
  start(); tone(1200,2,0.3); tone(1800,2,0.3); finish(0.02,0);
  expect("steady tones","");
  printf("unitid-detect tests %s\n",Bad ? "FAILED" : "passed");
  return Bad ? 1 : 0;
}
