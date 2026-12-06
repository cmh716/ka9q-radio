// same-detect.h: SAME (Specific Area Message Encoding) in NOAA Weather
// Radio's audio (and EAS): the header that starts every alert, and the
// end-of-message marker after it. 47 CFR 11.31, NWS NWR SAME:
//
//  - AFSK at 520.83 bit/s: a 1 is 2083.3 Hz (four cycles a bit), a 0 is
//    1562.5 Hz (three); characters 8-bit ASCII, least significant bit first
//  - each burst: a preamble of sixteen 0xAB bytes, then the header
//      ZCZC-ORG-EEE-PSSCCC-PSSCCC...+TTTT-JJJHHMM-LLLLLLLL-
//    (originator, event, 1 to 31 locations, purge time, issue time,
//    sender's ID), or the end of message, NNNN
//  - each burst sent three times, about a second apart: here combined, two
//    the same or a majority character by character, so one burst damaged
//    still gives the header, and nothing is taken from one burst alone
//    unless no other came
//
// Streaming, at any audio rate from 8 kHz (the code is this file's own).
// Each tone's correlation over the last bit's samples, their difference's
// sign the bit; its zero crossings (a change of bit) keep the bit clock
// centred, so it holds for a whole header (about 2,300 bits).
// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef SAME_DETECT_H
#define SAME_DETECT_H
#include <ctype.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SAME_BAUD (2083.333333 / 4)
#define SAME_MARK 2083.333333      // a 1
#define SAME_SPACE 1562.5          // a 0
#define SAME_MAXLEN 268            // the longest header: 31 locations
#define SAME_MAXWIN 64             // samples a bit, at most (fs up to ~33 kHz)
#define SAME_BURSTS 3
#define SAME_GAP_S 3.0             // a burst within its length and this of the last: one of the three
#define SAME_QUEUE 8

enum same_kind { SAME_NONE, SAME_HEADER, SAME_EOM };

struct same_message {
  enum same_kind kind;
  char text[SAME_MAXLEN + 1];      // the header as sent (or "NNNN")
  int bursts;                      // how many of the three were heard
  bool agreed;                     // two or more bursts the same (else a majority, or one alone)
  // the header's fields (kind SAME_HEADER)
  char originator[4];              // WXR (NWS), EAS, CIV, PEP
  char event[4];                   // TOR, SVR, RWT...
  int nlocations;
  char locations[31][7];           // PSSCCC: part of county (0 all), state FIPS, county FIPS
  int purge_minutes;               // valid for, from issue: +TTTT (hhmm)
  int issued_day,issued_hour,issued_minute; // JJJHHMM: day of the year, UTC
  char sender[9];                  // LLLLLLLL: eg KBUF/NWS
};

struct same_detect {
  double fs,step;                  // samples a second; bits a sample
  int win;                         // samples a bit
  // each tone's mixer, and the last bit's products in a ring
  double mc,ms,sc,ss,mrc,mrs,src,srs;
  double mi[SAME_MAXWIN],mq[SAME_MAXWIN],si[SAME_MAXWIN],sq[SAME_MAXWIN];
  double mI,mQ,sI,sQ;
  int at;
  long long n;                     // samples in
  double phase;                    // in bits: a bit taken where it wraps
  bool last_sign;
  // framing
  uint32_t w;                      // the last 32 bits, newest at the top
  int nbits;                       // bits into a character, or -1 (looking for the preamble)
  char text[SAME_MAXLEN + 1];
  int len;
  // the bursts of one message
  char burst[SAME_BURSTS][SAME_MAXLEN + 1];
  int nburst;
  long long last_at;               // sample at which the group's last burst ended
  long long next_by;               // the next burst of the group due by this sample (its length and a gap)
  int bad;                         // characters in a row not of a header (two: the burst's end)
  // messages made, waiting to be taken
  struct same_message queue[SAME_QUEUE];
  int qhead,qcount;
};

static inline void same_init(struct same_detect *s,double fs){
  memset(s,0,sizeof *s);
  s->fs = fs;
  s->step = SAME_BAUD / fs;
  s->win = (int)lround(fs / SAME_BAUD);
  if(s->win > SAME_MAXWIN)
    s->win = SAME_MAXWIN;
  s->mc = s->sc = 1;
  s->mrc = cos(2 * M_PI * SAME_MARK / fs); s->mrs = sin(2 * M_PI * SAME_MARK / fs);
  s->src = cos(2 * M_PI * SAME_SPACE / fs); s->srs = sin(2 * M_PI * SAME_SPACE / fs);
  s->nbits = -1;
}

// Characters a header can hold (and the preamble's, which ends it if seen)
static inline bool same_char_ok(int c){
  return isupper(c) || isdigit(c) || c == '-' || c == '+' || c == '/' || c == ' ';
}

// A header's fields, if it's well formed (else false)
static inline bool same_parse(char const *t,struct same_message *m){
  memset(m,0,sizeof *m);
  snprintf(m->text,sizeof m->text,"%s",t);
  if(strcmp(t,"NNNN") == 0){
    m->kind = SAME_EOM;
    return true;
  }
  if(strncmp(t,"ZCZC-",5) != 0)
    return false;
  char const *p = t + 5;
  for(int k = 0; k < 3; k++)
    if(!isupper((unsigned char)p[k]))
      return false;
  memcpy(m->originator,p,3);
  p += 3;
  if(*p++ != '-')
    return false;
  for(int k = 0; k < 3; k++)
    if(!isalnum((unsigned char)p[k]))
      return false;
  memcpy(m->event,p,3);
  p += 3;
  if(*p++ != '-')
    return false;
  for(;;){ // locations: PSSCCC, each followed by '-', the last by '+'
    for(int k = 0; k < 6; k++)
      if(!isdigit((unsigned char)p[k]))
	return false;
    if(m->nlocations >= 31)
      return false;
    memcpy(m->locations[m->nlocations++],p,6);
    p += 6;
    if(*p == '+')
      break;
    if(*p++ != '-')
      return false;
  }
  p++; // '+'
  for(int k = 0; k < 4; k++)
    if(!isdigit((unsigned char)p[k]))
      return false;
  int const hh = (p[0] - '0') * 10 + (p[1] - '0'),mm = (p[2] - '0') * 10 + (p[3] - '0');
  if(mm > 59)
    return false;
  m->purge_minutes = 60 * hh + mm;
  p += 4;
  if(*p++ != '-')
    return false;
  for(int k = 0; k < 7; k++)
    if(!isdigit((unsigned char)p[k]))
      return false;
  m->issued_day = (p[0] - '0') * 100 + (p[1] - '0') * 10 + (p[2] - '0');
  m->issued_hour = (p[3] - '0') * 10 + (p[4] - '0');
  m->issued_minute = (p[5] - '0') * 10 + (p[6] - '0');
  if(m->issued_day < 1 || m->issued_day > 366 || m->issued_hour > 23 || m->issued_minute > 59)
    return false;
  p += 7;
  if(*p++ != '-')
    return false;
  for(int k = 0; k < 8; k++)
    if(p[k] == '\0' || !same_char_ok((unsigned char)p[k]) || p[k] == '-' || p[k] == '+')
      return false;
  memcpy(m->sender,p,8);
  p += 8;
  if(*p++ != '-' || *p != '\0')
    return false;
  m->kind = SAME_HEADER;
  return true;
}

// The bursts of one message combined, and queued if they make one
static inline void same_finish(struct same_detect *s){
  int const n = s->nburst;
  s->nburst = 0;
  if(n == 0)
    return;
  struct same_message m;
  char best[SAME_MAXLEN + 1] = "";
  bool agreed = false;
  // two the same (and well formed): that
  for(int a = 0; a < n && !agreed; a++)
    for(int b = a + 1; b < n && !agreed; b++)
      if(strcmp(s->burst[a],s->burst[b]) == 0 && same_parse(s->burst[a],&m)){
	snprintf(best,sizeof best,"%s",s->burst[a]);
	agreed = true;
      }
  // else three: the majority, character by character (of the same length)
  if(!agreed && n == 3 && strlen(s->burst[0]) == strlen(s->burst[1]) && strlen(s->burst[1]) == strlen(s->burst[2])){
    size_t const len = strlen(s->burst[0]);
    for(size_t k = 0; k < len; k++){
      char const a = s->burst[0][k],b = s->burst[1][k],c = s->burst[2][k];
      best[k] = (a == b || a == c) ? a : (b == c ? b : a);
    }
    best[len] = '\0';
    if(!same_parse(best,&m))
      best[0] = '\0';
  }
  // else one alone (no other came), if it's well formed
  if(best[0] == '\0' && n == 1 && same_parse(s->burst[0],&m))
    snprintf(best,sizeof best,"%s",s->burst[0]);
  if(best[0] == '\0' || !same_parse(best,&m))
    return;
  m.bursts = n;
  m.agreed = agreed;
  if(s->qcount < SAME_QUEUE){
    s->queue[(s->qhead + s->qcount++) % SAME_QUEUE] = m;
  }
}

// A burst's text read: kept with the others of its message
static inline void same_burst(struct same_detect *s){
  s->text[s->len] = '\0';
  bool const header = strncmp(s->text,"ZCZC",4) == 0,eom = strncmp(s->text,"NNNN",4) == 0;
  if(!header && !eom)
    return;
  if(eom)
    s->text[4] = '\0'; // (NNNN, whatever followed)
  if(s->nburst > 0 && (s->n > s->next_by || strncmp(s->burst[0],s->text,4) != 0))
    same_finish(s); // (another message: the last one's bursts done)
  snprintf(s->burst[s->nburst++],sizeof s->burst[0],"%s",s->text);
  // The next of the three due within this one's length (preamble and
  // text) and a gap
  s->last_at = s->n;
  s->next_by = s->n + (long long)(((16.0 + s->len) * 8 / SAME_BAUD + SAME_GAP_S) * s->fs);
  if(s->nburst == SAME_BURSTS)
    same_finish(s);
}

static inline void same_bit(struct same_detect *s,int bit){
  s->w = (s->w >> 1) | ((uint32_t)bit << 31);
  if(s->nbits < 0){
    if(s->w == 0xABABABABu){ // (four preamble bytes in a row: characters from here)
      s->nbits = 0;
      s->len = 0;
      s->bad = 0;
    }
    return;
  }
  if(++s->nbits < 8)
    return;
  s->nbits = 0;
  int const c = (int)(s->w >> 24);
  if(c == 0xAB && s->len == 0)
    return; // (the rest of the preamble)
  // A character not of a header: a damaged one kept as '?' (so the burst
  // keeps its length, for the majority to mend); two in a row, the end
  if(!same_char_ok(c)){
    if(++s->bad >= 2 || s->len >= SAME_MAXLEN){
      s->len = s->len > 0 && s->text[s->len - 1] == '?' ? s->len - 1 : s->len;
      same_burst(s);
      s->nbits = -1;
      s->bad = 0;
      return;
    }
    s->text[s->len++] = '?';
    return;
  }
  s->bad = 0;
  if(s->len >= SAME_MAXLEN){
    same_burst(s);
    s->nbits = -1;
    return;
  }
  s->text[s->len++] = (char)c;
  // Its end, where the format puts it: NNNN's fourth character, or a
  // header's 23rd after its '+' (+TTTT-JJJHHMM-LLLLLLLL-), not whatever
  // noise follows
  bool done = s->len == 4 && strncmp(s->text,"NNNN",4) == 0;
  if(!done && s->len > 23){
    char const *plus = memchr(s->text,'+',(size_t)s->len);
    done = plus != NULL && s->text + s->len - plus == 23;
  }
  if(done){
    same_burst(s);
    s->nbits = -1;
  }
}

static inline void same_sample(struct same_detect *s,float x){
  s->n++;
  // each tone's product, the oldest of the bit's dropped
  double const mi = x * s->mc,mq = -x * s->ms,si = x * s->sc,sq = -x * s->ss;
  s->mI += mi - s->mi[s->at]; s->mQ += mq - s->mq[s->at];
  s->sI += si - s->si[s->at]; s->sQ += sq - s->sq[s->at];
  s->mi[s->at] = mi; s->mq[s->at] = mq; s->si[s->at] = si; s->sq[s->at] = sq;
  if(++s->at >= s->win)
    s->at = 0;
  double const mc = s->mc * s->mrc - s->ms * s->mrs,sc = s->sc * s->src - s->ss * s->srs;
  s->ms = s->ms * s->mrc + s->mc * s->mrs;
  s->ss = s->ss * s->src + s->sc * s->srs;
  s->mc = mc;
  s->sc = sc;
  if((s->n & 1023) == 0){ // (the oscillators kept at unit size; the sums made afresh)
    double const a = 1 / hypot(s->mc,s->ms),b = 1 / hypot(s->sc,s->ss);
    s->mc *= a; s->ms *= a; s->sc *= b; s->ss *= b;
    s->mI = s->mQ = s->sI = s->sQ = 0;
    for(int k = 0; k < s->win; k++){
      s->mI += s->mi[k]; s->mQ += s->mq[k]; s->sI += s->si[k]; s->sQ += s->sq[k];
    }
  }
  double const d = (s->mI * s->mI + s->mQ * s->mQ) - (s->sI * s->sI + s->sQ * s->sQ);
  bool const sign = d > 0;
  // A change of bit: the window half over each, so the bit clock should be
  // half way; nudged towards it
  if(sign != s->last_sign){
    double err = s->phase - 0.5;
    s->phase -= 0.3 * err;
  }
  s->last_sign = sign;
  s->phase += s->step;
  if(s->phase >= 1){
    s->phase -= 1;
    same_bit(s,sign);
  }
  // A group's next burst overdue: done with what came
  if(s->nburst > 0 && s->n > s->next_by)
    same_finish(s);
}

// A message made, if one is waiting (true): taken into m
static inline bool same_take(struct same_detect *s,struct same_message *m){
  if(s->qcount == 0)
    return false;
  *m = s->queue[s->qhead];
  s->qhead = (s->qhead + 1) % SAME_QUEUE;
  s->qcount--;
  return true;
}

// The end of the audio: what's waiting combined now
static inline void same_flush(struct same_detect *s){
  same_finish(s);
}

// An event code's name (the common ones; NULL if not known)
static inline char const *same_event_name(char const *e){
  static char const *const names[][2] = {
    {"EAN","Emergency Action Notification"},{"NPT","National Periodic Test"},
    {"RMT","Required Monthly Test"},{"RWT","Required Weekly Test"},{"DMO","Practice/Demo Warning"},
    {"ADR","Administrative Message"},{"AVA","Avalanche Watch"},{"AVW","Avalanche Warning"},
    {"BZW","Blizzard Warning"},{"BLU","Blue Alert"},{"CAE","Child Abduction Emergency"},
    {"CDW","Civil Danger Warning"},{"CEM","Civil Emergency Message"},{"CFA","Coastal Flood Watch"},
    {"CFW","Coastal Flood Warning"},{"DSW","Dust Storm Warning"},{"EQW","Earthquake Warning"},
    {"EVI","Evacuation Immediate"},{"EWW","Extreme Wind Warning"},{"FRW","Fire Warning"},
    {"FFA","Flash Flood Watch"},{"FFW","Flash Flood Warning"},{"FFS","Flash Flood Statement"},
    {"FLA","Flood Watch"},{"FLW","Flood Warning"},{"FLS","Flood Statement"},
    {"HMW","Hazardous Materials Warning"},{"HWA","High Wind Watch"},{"HWW","High Wind Warning"},
    {"HUA","Hurricane Watch"},{"HUW","Hurricane Warning"},{"HLS","Hurricane Statement"},
    {"LEW","Law Enforcement Warning"},{"LAE","Local Area Emergency"},{"NMN","Network Message Notification"},
    {"TOE","911 Telephone Outage Emergency"},{"NUW","Nuclear Power Plant Warning"},
    {"RHW","Radiological Hazard Warning"},{"SVA","Severe Thunderstorm Watch"},
    {"SVR","Severe Thunderstorm Warning"},{"SVS","Severe Weather Statement"},
    {"SPW","Shelter in Place Warning"},{"SMW","Special Marine Warning"},{"SPS","Special Weather Statement"},
    {"SSA","Storm Surge Watch"},{"SSW","Storm Surge Warning"},{"TOA","Tornado Watch"},
    {"TOR","Tornado Warning"},{"TRA","Tropical Storm Watch"},{"TRW","Tropical Storm Warning"},
    {"TSA","Tsunami Watch"},{"TSW","Tsunami Warning"},{"VOW","Volcano Warning"},
    {"WSA","Winter Storm Watch"},{"WSW","Winter Storm Warning"},
  };
  for(size_t k = 0; k < sizeof names / sizeof names[0]; k++)
    if(strcmp(names[k][0],e) == 0)
      return names[k][1];
  return NULL;
}

#endif
