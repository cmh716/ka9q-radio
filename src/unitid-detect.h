// unitid-detect.h: the radio's own ID in an analog transmission's audio,
// sent as a short data burst when the talker keys up (or lets go):
//
//  - MDC-1200 (Motorola): 1200 bit/s MSK, XOR-precoded (the audio's sign
//    once a bit is the bit), a 40-bit sync (0x07092A446F, or inverted),
//    then 112 bits interleaved 7 x 16 into 14 bytes, least significant
//    bit first: opcode, argument, the 16-bit unit ID (shown in hex, as
//    radios show it), a CRC-16 (CCITT, reflected, inverted) over those 4.
//    Only the packets whose ID is the radio sending: PTT ID (opcode 0x01,
//    at key-up or the end) and emergency (0x00); a command's (call alert,
//    radio check, inhibit...) is the radio it's addressed to
//  - FleetSync (Kenwood): FFSK, 1200 bit/s (1200 Hz a 1, 1800 Hz a 0) or
//    2400 bit/s (FleetSync II: 1200 Hz a 1, 2400 Hz a 0), a 32-bit sync
//    (0xAAAA23EB or 0xAAAA052B), then 64 bits: fleet and unit, a CRC
//    (generator 0x6815, with a parity bit) in the last 16. Fleet and unit
//    shown as the radios do: fleet 100-349, unit 1000-4999
//  - DTMF: the digits a radio sends as its ANI (keyed up, or at the end)
//
// Streaming, 8 kHz (the formats' facts after the descriptions in Matthew
// Kaufman's MDC and FleetSync decoders; the code is this file's own). The
// bursts' bit timing is unknown, so each format is read in several lanes
// at once, offset by a fraction of a bit; whichever lane's sync and CRC
// check gives the ID.
// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef UNITID_DETECT_H
#define UNITID_DETECT_H
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define UID_LANES 8
#define UID_MAX 8              // IDs kept per transmission
#define UID_MDC_SYNC 0x07092A446FULL
#define UID_MDC_ERRORS 4       // sync bits allowed wrong (of 40)
#define UID_FS_ERRORS 2        // of 32

struct uid_mdc_lane {
  double phase;                // in bits: a bit read where it wraps
  uint64_t sr;
  bool invert;
  int count;                   // data bits read after a sync, or -1 (looking for one)
  uint8_t bits[112];
};

struct uid_fs_lane {
  double phase;                // in bits
  double baud;
  float f1,f0;                 // the 1 and 0 tones, Hz
  double c1,s1,c0,s0;          // each tone's phasor, from the bit's start (rotated a sample at a time)
  double r1c,r1s,r0c,r0s;      // one sample's rotation, each tone
  double i1,q1,i0,q0;          // the bit's correlation with each tone
  uint64_t sr;
  int count;                   // bits of the second word read after a sync, or -1
  uint32_t w1;
};

struct uid_dtmf {
  int n;                       // samples in this block
  double s1[8],s2[8],energy;
  float coeff[8];
  char last;                   // the digit of the last block, or 0
  int run;                     // blocks it has lasted
  int quiet;                   // blocks since a key was last confirmed held
  bool taken;                  // already read (one per press)
  char digits[24];
  int ndigits;
};

struct unitid_detect {
  float fs;
  long n;                      // samples seen
  // a high-pass (2nd order, 300 Hz): sub-audible tones and DCS out. (No
  // low-pass: its phase shift moves the zero crossings MDC is read by, and
  // it would cut FleetSync II's 2400 Hz)
  float b0,b1,b2,a1,a2,x1,x2,y1,y2;
  float prev;                  // the last filtered sample (interpolation)
  struct uid_mdc_lane mdc[UID_LANES];
  struct uid_fs_lane fs1[UID_LANES],fs2[UID_LANES];
  struct uid_dtmf dtmf;
  int nids;
  struct { char text[32]; long at; bool emergency; } ids[UID_MAX];
};

static inline void uid_init(struct unitid_detect *u,float fs){
  memset(u,0,sizeof *u);
  u->fs = fs;
  double const w = 2 * M_PI * 300 / fs,c = cos(w),al = sin(w) / (2 * 0.7071);
  double const a0 = 1 + al;
  u->b0 = (float)((1 + c) / 2 / a0);
  u->b1 = (float)(-(1 + c) / a0);
  u->b2 = u->b0;
  u->a1 = (float)(-2 * c / a0);
  u->a2 = (float)((1 - al) / a0);
  for(int j = 0; j < UID_LANES; j++){
    u->mdc[j].phase = (double)j / UID_LANES;
    u->mdc[j].count = -1;
    struct uid_fs_lane *a = &u->fs1[j],*b = &u->fs2[j];
    a->phase = b->phase = (double)j / UID_LANES;
    a->baud = 1200; a->f1 = 1200; a->f0 = 1800;
    b->baud = 2400; b->f1 = 1200; b->f0 = 2400;
    a->count = b->count = -1;
    struct uid_fs_lane *both[2] = {a,b};
    for(int k = 0; k < 2; k++){
      struct uid_fs_lane *l = both[k];
      l->c1 = l->c0 = 1;
      l->r1c = cos(2 * M_PI * l->f1 / fs); l->r1s = sin(2 * M_PI * l->f1 / fs);
      l->r0c = cos(2 * M_PI * l->f0 / fs); l->r0s = sin(2 * M_PI * l->f0 / fs);
    }
  }
  static float const tones[8] = {697,770,852,941,1209,1336,1477,1633};
  for(int k = 0; k < 8; k++)
    u->dtmf.coeff[k] = (float)(2 * cos(2 * M_PI * tones[k] / fs));
}

// An ID found: kept once (several lanes find the same burst; a radio
// sends it at key-up and again at the end); emergency, if any of its
// packets was one (the ID the same: the radio's, not another's)
static inline void uid_found_flag(struct unitid_detect *u,char const *text,bool emergency){
  for(int k = 0; k < u->nids; k++)
    if(strcmp(u->ids[k].text,text) == 0){
      u->ids[k].emergency |= emergency;
      return;
    }
  if(u->nids < UID_MAX){
    snprintf(u->ids[u->nids].text,sizeof u->ids[0].text,"%s",text);
    u->ids[u->nids].emergency = emergency;
    u->ids[u->nids++].at = u->n;
  }
}
static inline void uid_found(struct unitid_detect *u,char const *text){
  uid_found_flag(u,text,false);
}

static inline int uid_popcount(uint64_t v){
  int n = 0;
  for(; v; v &= v - 1)
    n++;
  return n;
}

// --- MDC-1200 ---

static inline uint16_t uid_mdc_crc(uint8_t const *p,int len){
  uint16_t crc = 0;
  for(int i = 0; i < len; i++){
    crc ^= p[i];
    for(int b = 0; b < 8; b++)
      crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0x8408) : (uint16_t)(crc >> 1);
  }
  return (uint16_t)~crc;
}

static inline void uid_mdc_packet(struct unitid_detect *u,struct uid_mdc_lane *l){
  uint8_t data[14] = {0};
  for(int i = 0; i < 16; i++)       // de-interleave: column i, row j
    for(int j = 0; j < 7; j++){
      int const k = i * 7 + j;      // the bit's place in the packet
      if(l->bits[j * 16 + i])
	data[k / 8] |= (uint8_t)(1 << (k % 8));
    }
  if(uid_mdc_crc(data,4) != (uint16_t)(data[4] | data[5] << 8))
    return;
  if(data[0] != 0x01 && data[0] != 0x00)
    return;                         // (a command: its ID is the addressee's)
  char text[32];
  snprintf(text,sizeof text,"MDC %04X",(unsigned)(data[2] << 8 | data[3]));
  uid_found_flag(u,text,data[0] == 0x00);
}

static inline void uid_mdc_bit(struct unitid_detect *u,struct uid_mdc_lane *l,int bit){
  if(l->count >= 0){
    l->bits[l->count++] = (uint8_t)bit;
    if(l->count == 112){
      uid_mdc_packet(u,l);
      l->count = -1;
      l->sr = 0;
    }
    return;
  }
  l->sr = ((l->sr << 1) | (uint64_t)bit) & 0xFFFFFFFFFFULL;
  int const d = uid_popcount(l->sr ^ UID_MDC_SYNC);
  if(d <= UID_MDC_ERRORS)
    l->count = 0;
  else if(d >= 40 - UID_MDC_ERRORS){
    l->invert = !l->invert;          // the burst upside down: read the rest inverted
    l->count = 0;
  }
}

// --- FleetSync ---

static inline unsigned uid_fs_crc(uint32_t w1,uint32_t w2){
  unsigned sr = 0;
  int parity = 0;
  for(int b = 0; b < 63; b++){
    int const cur = b < 32 ? (int)(w1 >> (31 - b)) & 1 : (int)(w2 >> (63 - b)) & 1;
    parity ^= cur;
    if(b >= 48)
      continue;                      // (the check bits: in the parity only)
    if(cur ^ ((sr >> 15) & 1))
      sr ^= 0x6815;
    sr <<= 1;
  }
  return ((sr ^ 2) + (unsigned)parity) & 0xffff;
}

static inline void uid_fs_block(struct unitid_detect *u,struct uid_fs_lane *l,uint32_t w2){
  if(uid_fs_crc(l->w1,w2) != (w2 & 0xffff))
    return;
  uint8_t const m2 = (uint8_t)(l->w1 >> 8),m3 = (uint8_t)l->w1,m4 = (uint8_t)(w2 >> 24);
  int const fleet = m2 + 99,unit = (m3 << 4 | m4 >> 4) + 999;
  char text[32];
  if(fleet == 99)
    snprintf(text,sizeof text,"FleetSync%s %d",l->baud > 1200 ? " II" : "",unit);
  else
    snprintf(text,sizeof text,"FleetSync%s %d-%d",l->baud > 1200 ? " II" : "",fleet,unit);
  uid_found(u,text);
}

static inline void uid_fs_bit(struct unitid_detect *u,struct uid_fs_lane *l,int bit){
  l->sr = (l->sr << 1) | (uint64_t)bit;
  if(l->count >= 0){
    if(++l->count == 32){
      uid_fs_block(u,l,(uint32_t)l->sr);
      l->count = -1;
    }
    return;
  }
  uint32_t const high = (uint32_t)(l->sr >> 32);
  if(uid_popcount(high ^ 0xAAAA23EBu) <= UID_FS_ERRORS || uid_popcount(high ^ 0xAAAA052Bu) <= UID_FS_ERRORS){
    l->w1 = (uint32_t)l->sr;         // (the first word: the 32 bits after the sync)
    l->count = 0;
  }
}

static inline void uid_fs_sample(struct unitid_detect *u,struct uid_fs_lane *l,float x){
  l->i1 += x * l->c1; l->q1 += x * l->s1;
  l->i0 += x * l->c0; l->q0 += x * l->s0;
  double const c1 = l->c1 * l->r1c - l->s1 * l->r1s,c0 = l->c0 * l->r0c - l->s0 * l->r0s;
  l->s1 = l->s1 * l->r1c + l->c1 * l->r1s;
  l->s0 = l->s0 * l->r0c + l->c0 * l->r0s;
  l->c1 = c1;
  l->c0 = c0;
  l->phase += l->baud / u->fs;
  if(l->phase < 1)
    return;
  l->phase -= 1;
  int const bit = l->i1 * l->i1 + l->q1 * l->q1 > l->i0 * l->i0 + l->q0 * l->q0;
  l->i1 = l->q1 = l->i0 = l->q0 = 0;
  l->c1 = l->c0 = 1;                 // (each bit from phase 0: a few samples, no drift to correct)
  l->s1 = l->s0 = 0;
  uid_fs_bit(u,l,bit);
}

// --- DTMF ---

static inline void uid_dtmf_block(struct uid_dtmf *d){
  static char const keys[4][4] = {{'1','2','3','A'},{'4','5','6','B'},{'7','8','9','C'},{'*','0','#','D'}};
  double p[8];
  for(int k = 0; k < 8; k++)
    p[k] = d->s1[k] * d->s1[k] + d->s2[k] * d->s2[k] - d->coeff[k] * d->s1[k] * d->s2[k];
  int r = 0,c = 4;
  for(int k = 1; k < 4; k++)
    if(p[k] > p[r]) r = k;
  for(int k = 5; k < 8; k++)
    if(p[k] > p[c]) c = k;
  // Two tones, one of each group, holding most of the block's energy
  // (Goertzel power vs the block's: N^2/2 per unit-amplitude tone), each
  // well over the others in its group, within 8 dB of each other
  char key = 0;
  double const n = d->n,tone = n * n / 2;
  if(d->energy > 0){
    double const share = (p[r] + p[c]) / tone / (d->energy / n);
    bool ok = share > 0.7 && p[c] < 6.3 * p[r] && p[r] < 6.3 * p[c];
    for(int k = 0; k < 4 && ok; k++)
      if(k != r && p[k] * 6.3 > p[r])
	ok = false;
    for(int k = 4; k < 8 && ok; k++)
      if(k != c && p[k] * 6.3 > p[c])
	ok = false;
    if(ok && d->energy / n > 1e-6)
      key = keys[r][c - 4];
  }
  // (the gap timer starts again only on a key confirmed, two blocks: a
  // single block like one, voice's talk-off, doesn't keep a sequence open)
  d->quiet = key != 0 && key == d->last && d->run + 1 >= 2 ? 0 : d->quiet + 1;
  if(key != 0 && key == d->last){
    if(++d->run >= 2 && !d->taken && d->ndigits < (int)sizeof d->digits - 1){
      d->digits[d->ndigits++] = key;   // (two blocks, 50 ms: a key press)
      d->taken = true;
    }
  } else {
    d->last = key;
    d->run = 1;
    d->taken = false;
  }
  memset(d->s1,0,sizeof d->s1);
  memset(d->s2,0,sizeof d->s2);
  d->energy = 0;
  d->n = 0;
}

// A sequence of digits ended (half a second without a key, or the
// transmission's end): an ID if 2 digits or more (one alone: likely talk-off)
static inline void uid_dtmf_done(struct unitid_detect *u){
  struct uid_dtmf *d = &u->dtmf;
  if(d->ndigits >= 2){
    char text[32];
    snprintf(text,sizeof text,"DTMF %.*s",d->ndigits,d->digits);
    uid_found(u,text);              // (the same sent again later in it: once)
  }
  d->ndigits = 0;
}

static inline void uid_dtmf_sample(struct uid_dtmf *d,float x){
  for(int k = 0; k < 8; k++){
    double const s = x + d->coeff[k] * d->s1[k] - d->s2[k];
    d->s2[k] = d->s1[k];
    d->s1[k] = s;
  }
  d->energy += (double)x * x;
  if(++d->n == 205)                 // 25.6 ms
    uid_dtmf_block(d);
}

// --- the whole ---

static inline void uid_sample(struct unitid_detect *u,float x){
  float const y = u->b0 * x + u->b1 * u->x1 + u->b2 * u->x2 - u->a1 * u->y1 - u->a2 * u->y2;
  u->x2 = u->x1; u->x1 = x;
  u->y2 = u->y1; u->y1 = y;
  double const step = 1200.0 / u->fs;
  for(int j = 0; j < UID_LANES; j++){
    struct uid_mdc_lane *l = &u->mdc[j];
    l->phase += step;
    if(l->phase >= 1){
      l->phase -= 1;
      // the bit's instant, between the last sample and this one
      double const back = l->phase / step;
      double const v = y + (u->prev - y) * back;
      uid_mdc_bit(u,l,(v > 0) != l->invert);
    }
    uid_fs_sample(u,&u->fs1[j],y);
    uid_fs_sample(u,&u->fs2[j],y);
  }
  uid_dtmf_sample(&u->dtmf,y);
  if(u->dtmf.ndigits > 0 && u->dtmf.quiet >= 20)   // (20 blocks: 0.5 s)
    uid_dtmf_done(u);
  u->prev = y;
  u->n++;
}

// Those of the IDs found that sent an emergency, "; " between, or ""
static inline char const *uid_emergencies(struct unitid_detect const *u,char *out,size_t size){
  out[0] = '\0';
  for(int k = 0; k < u->nids; k++)
    if(u->ids[k].emergency){
      if(out[0])
	strncat(out,"; ",size - strlen(out) - 1);
      strncat(out,u->ids[k].text,size - strlen(out) - 1);
    }
  return out;
}

// What was found, "; " between (MDC 1A2B; FleetSync 100-1001; DTMF 123),
// or "" if nothing (emergencies: uid_emergencies())
static inline char const *uid_result(struct unitid_detect *u,char *out,size_t size){
  out[0] = '\0';
  uid_dtmf_done(u);
  for(int k = 0; k < u->nids; k++){
    if(k)
      strncat(out,"; ",size - strlen(out) - 1);
    strncat(out,u->ids[k].text,size - strlen(out) - 1);
  }
  return out;
}
#endif
