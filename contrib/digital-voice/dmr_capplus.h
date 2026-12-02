// dmr_capplus.h: Motorola Capacity Plus's channel status (a CSBK, feature
// set 0x10, opcode 0x3E), which the rest channel sends: the rest channel's
// number, and the calls on the system's logical slots.
//
// Capacity Plus has no control channel: idle radios sit on the rest
// channel, which the system moves among its repeaters. Each repeater is a
// logical channel number (LCN, from 1), its two timeslots logical slots
// (LSN, from 1): LSN 2n-1 is LCN n's timeslot 1, LSN 2n its timeslot 2.
//
// The eight data bytes (the CSBK's b[2..9]), as read from the systems
// here and as DSD-FME and SDRTrunk describe them:
//   b[2]: fragment bits (7-6: 11, the whole status in this one), the rest
//         channel's LCN in the low 4 bits
//   then, for logical slots 1-8 and again 9-16: a byte with a bit for each
//   (the most significant bit the first) busy with a group call, and after
//   it each one's talkgroup (one byte: Capacity Plus groups run 1-255)
//   then, if a byte with 0x80 follows: private calls, a byte with a bit for
//   each slot busy with one, and each one's radio ID (two bytes)
// What doesn't fit in eight bytes is in the next fragment (not read).
// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef DMR_CAPPLUS_H
#define DMR_CAPPLUS_H
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

struct capplus_call {
  int lsn,lcn,slot;   // slot 0: timeslot 1
  bool group;         // a group call (id its talkgroup), else private (id a radio's)
  uint32_t id;
};
struct capplus_status {
  int rest;           // the rest channel's LCN (0: not given)
  bool whole;         // the whole status in this fragment
  int ncalls;
  struct capplus_call calls[16];
};

static inline void capplus_add(struct capplus_status *s,int lsn,bool group,uint32_t id){
  if(s->ncalls >= 16)
    return;
  struct capplus_call *c = &s->calls[s->ncalls++];
  c->lsn = lsn;
  c->lcn = (lsn + 1) / 2;
  c->slot = (lsn - 1) % 2;
  c->group = group;
  c->id = id;
}

// b: the CSBK's 10 bytes (opcode, feature set, then the 8 data bytes)
static inline struct capplus_status capplus_parse(uint8_t const *b){
  struct capplus_status s;
  memset(&s,0,sizeof s);
  s.rest = b[2] & 0x0f;
  s.whole = (b[2] >> 6) == 3;
  int i = 3;
  for(int base = 0; base < 16 && i < 10; base += 8){
    uint8_t const map = b[i++];
    for(int k = 0; k < 8; k++){
      if(!(map & (0x80 >> k)))
	continue;
      if(i >= 10)
	return s;   // (its talkgroup in the next fragment)
      capplus_add(&s,base + k + 1,true,b[i++]);
    }
  }
  if(i + 1 < 10 && (b[i] & 0x80)){
    i++;
    uint8_t const map = b[i++];
    for(int k = 0; k < 8; k++){
      if(!(map & (0x80 >> k)))
	continue;
      if(i + 1 >= 10)
	return s;
      capplus_add(&s,k + 1,false,(uint32_t)(b[i] << 8 | b[i + 1]));
      i += 2;
    }
  }
  return s;
}
#endif
