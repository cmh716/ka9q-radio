// same-detect-test: SAME headers (same-detect.h) made here from the
// standard (47 CFR 11.31: 520.83 bit/s AFSK, 2083.3 Hz a 1, 1562.5 Hz a 0,
// sixteen 0xAB bytes of preamble, ASCII least significant bit first, three
// bursts a second apart) and decoded: at 8, 16 and 24 kHz; in noise; with
// a bit rate 0.3% off; one burst damaged; each burst damaged in a different
// place (the majority); one burst alone; the end of message; a header and
// its end in turn; the longest header (31 locations); noise alone (nothing);
// malformed headers refused. Run from src/ after make same-detect-test.
// SPDX-License-Identifier: GPL-3.0-or-later
#include "same-detect.h"
#include <stdlib.h>

static int Failures;
static void check(bool ok,char const *what){
  printf("%s %s\n",ok ? "ok  " : "FAIL",what);
  Failures += !ok;
}

static unsigned Seed = 7;
static double uniform(void){ Seed = Seed * 1103515245u + 12345u; return (double)(Seed >> 8) / 16777216.0; }
static double gauss(void){
  double u = uniform(),v = uniform();
  if(u < 1e-12)
    u = 1e-12;
  return sqrt(-2 * log(u)) * cos(2 * M_PI * v);
}

struct gen {
  float *x;
  long n,cap;
  double fs,phase,baud,amp,noise;
};
static void put(struct gen *g,float v){
  if(g->n == g->cap){
    g->cap = g->cap ? 2 * g->cap : 1 << 16;
    g->x = realloc(g->x,sizeof *g->x * (size_t)g->cap);
  }
  g->x[g->n++] = v + (float)(g->noise * gauss());
}
static void silence(struct gen *g,double seconds){
  for(long k = 0; k < (long)(seconds * g->fs); k++)
    put(g,0);
}
// Bits as tones, phase continuous, each bit's length from the (perhaps
// wrong) bit rate
static double Bit_clock;
static void bit(struct gen *g,int b){
  double const f = b ? SAME_MARK : SAME_SPACE;
  Bit_clock += g->fs / g->baud;
  while(Bit_clock >= 1){
    Bit_clock -= 1;
    g->phase += 2 * M_PI * f / g->fs;
    put(g,(float)(g->amp * sin(g->phase)));
  }
}
static void byte(struct gen *g,int c){
  for(int k = 0; k < 8; k++)
    bit(g,(c >> k) & 1);
}
// A burst: the preamble and the text; flip: bits to invert (their index in
// the text's bits, -1 ends the list)
static bool High_bit; // (11.31(a)(1): a character's eighth bit either way: set, if this is)
static int Fade_at = -1;  // a character sent at a quarter of the level (a fade), -1 none
static void burst(struct gen *g,char const *text,int const *flip){
  for(int k = 0; k < 16; k++)
    byte(g,0xAB);
  size_t const len = strlen(text);
  double const amp = g->amp;
  for(size_t i = 0; i < len; i++){
    g->amp = (int)i == Fade_at ? amp / 4 : amp;
    int c = (unsigned char)text[i] | (High_bit ? 0x80 : 0);
    for(int f = 0; flip != NULL && flip[f] >= 0; f++)
      if(flip[f] / 8 == (int)i)
	c ^= 1 << (flip[f] % 8);
    byte(g,c);
  }
  g->amp = amp;
}
// Three bursts a second apart (flips[k]: burst k's, or NULL), silence after
static void message(struct gen *g,char const *text,int const *const *flips,int bursts){
  silence(g,0.5);
  for(int k = 0; k < bursts; k++){
    burst(g,text,flips != NULL ? flips[k] : NULL);
    silence(g,1.0);
  }
  silence(g,1.0);
}

// Decoded: every message made, in order
static int decode(struct gen *g,struct same_message *out,int max){
  struct same_detect *s = malloc(sizeof *s);
  same_init(s,g->fs);
  int n = 0;
  for(long k = 0; k < g->n; k++){
    same_sample(s,g->x[k]);
    while(n < max && same_take(s,&out[n]))
      n++;
  }
  same_flush(s);
  while(n < max && same_take(s,&out[n]))
    n++;
  free(s);
  return n;
}
static struct gen make(double fs){
  struct gen g = {.fs = fs,.baud = SAME_BAUD,.amp = 0.5};
  Bit_clock = 0;
  return g;
}

static char const *const Header = "ZCZC-WXR-TOR-036029-036037+0030-3401945-KBUF/NWS-";

// A tone (the attention signal, or a stand-in for speech)
static void tone(struct gen *g,double hz,double seconds,double amp){
  for(long k = 0; k < (long)(seconds * g->fs); k++)
    put(g,(float)(amp * sin(2 * M_PI * hz * (double)k / g->fs)));
}
// A broadcast for same-test.sh, as a 16-bit mono WAV at 44.1 kHz, its
// alerts issued at when (JJJHHMM): a tornado warning for Erie County
// (header, attention signal, message, NNNN); the same again (a repeat); a
// severe thunderstorm warning for 31 counties, not Erie, with no NNNN,
// then 15 s of silence; a weekly test for Erie issued long ago (day 1,
// 00:00), expired; a flood watch for all of New York with no NNNN (ended
// by its length)
static int write_broadcast(char const *path,char const *when){
  if(strlen(when) != 7 || strspn(when,"0123456789") != 7)
    return 2;
  struct gen g = make(44100);
  silence(&g,1.0);
  char tor[128],svr[SAME_MAXLEN + 1],ffa[128];
  snprintf(tor,sizeof tor,"ZCZC-WXR-TOR-036029-036037+0030-%s-KBUF/NWS-",when);
  snprintf(ffa,sizeof ffa,"ZCZC-WXR-FFA-036000+0600-%s-KBUF/NWS-",when);
  int o = snprintf(svr,sizeof svr,"ZCZC-WXR-SVR");
  for(int k = 0; k < 31; k++)
    o += snprintf(svr + o,sizeof svr - (size_t)o,"-036%03d",101 + 2 * k);
  snprintf(svr + o,sizeof svr - (size_t)o,"+0100-%s-KBUF/NWS-",when);
  for(int pass = 0; pass < 2; pass++){
    message(&g,tor,NULL,3);
    tone(&g,1050,8,0.3);
    tone(&g,440,6,0.2);
    message(&g,"NNNN",NULL,3);
    tone(&g,300,3,0.1);
  }
  message(&g,svr,NULL,3);
  tone(&g,440,4,0.2);
  silence(&g,15);
  message(&g,"ZCZC-WXR-RWT-036029+0015-0010000-KBUF/NWS-",NULL,3);
  tone(&g,440,2,0.2);
  message(&g,"NNNN",NULL,3);
  message(&g,ffa,NULL,3);
  tone(&g,440,50,0.2);
  FILE *fp = fopen(path,"wb");
  if(fp == NULL)
    return 1;
  uint32_t const rate = 44100,byterate = 88200,data = (uint32_t)g.n * 2,riff = 36 + data,fmt = 16;
  uint16_t const pcm = 1,channels = 1,align = 2,bits = 16;
  fwrite("RIFF",1,4,fp); fwrite(&riff,4,1,fp); fwrite("WAVE",1,4,fp);
  fwrite("fmt ",1,4,fp); fwrite(&fmt,4,1,fp); fwrite(&pcm,2,1,fp); fwrite(&channels,2,1,fp);
  fwrite(&rate,4,1,fp); fwrite(&byterate,4,1,fp); fwrite(&align,2,1,fp); fwrite(&bits,2,1,fp);
  fwrite("data",1,4,fp); fwrite(&data,4,1,fp);
  for(long k = 0; k < g.n; k++){
    float v = g.x[k] * 32767;
    int16_t const s = (int16_t)lrintf(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
    fwrite(&s,2,1,fp);
  }
  free(g.x);
  return fclose(fp) != 0;
}

int main(int argc,char *argv[]){
  if(argc == 4 && strcmp(argv[1],"-w") == 0)
    return write_broadcast(argv[2],argv[3]);
  struct same_message m[8];
  char what[256];

  // Clean, at three rates: one message, the three bursts agreeing, its fields
  double const rates[] = {8000,16000,24000};
  for(int r = 0; r < 3; r++){
    struct gen g = make(rates[r]);
    message(&g,Header,NULL,3);
    int const n = decode(&g,m,8);
    snprintf(what,sizeof what,"%.0f Hz: the header, from three bursts agreeing",rates[r]);
    check(n == 1 && m[0].kind == SAME_HEADER && strcmp(m[0].text,Header) == 0 && m[0].bursts == 3 && m[0].agreed,what);
    free(g.x);
  }
  {
    struct gen g = make(8000);
    message(&g,Header,NULL,3);
    int const n = decode(&g,m,8);
    check(n == 1 && strcmp(m[0].originator,"WXR") == 0 && strcmp(m[0].event,"TOR") == 0 && m[0].nlocations == 2
	  && strcmp(m[0].locations[0],"036029") == 0 && strcmp(m[0].locations[1],"036037") == 0
	  && m[0].purge_minutes == 30 && m[0].issued_day == 340 && m[0].issued_hour == 19 && m[0].issued_minute == 45
	  && strcmp(m[0].sender,"KBUF/NWS") == 0,
	  "its fields: originator, event, locations, purge, issued, sender");
    check(same_event_name("TOR") && strcmp(same_event_name("TOR"),"Tornado Warning") == 0 && same_event_name("ZZZ") == NULL,
	  "event names");
    free(g.x);
  }

  // Noise, and a bit rate 0.3% off (each way)
  {
    struct gen g = make(8000);
    g.noise = 0.25; // (the tones 0.5: about 6 dB above the noise in the whole band)
    message(&g,Header,NULL,3);
    int const n = decode(&g,m,8);
    check(n == 1 && strcmp(m[0].text,Header) == 0,"in noise: the header");
    free(g.x);
  }
  for(int sign = -1; sign <= 1; sign += 2){
    struct gen g = make(8000);
    g.baud = SAME_BAUD * (1 + sign * 0.003);
    message(&g,Header,NULL,3);
    int const n = decode(&g,m,8);
    snprintf(what,sizeof what,"a bit rate %s0.3%%: the header",sign > 0 ? "+" : "-");
    check(n == 1 && strcmp(m[0].text,Header) == 0,what);
    free(g.x);
  }

  // One burst damaged: the other two agree
  {
    int const bad[] = {120,121,122,130,200,-1};
    int const *const flips[3] = {NULL,bad,NULL};
    struct gen g = make(8000);
    message(&g,Header,flips,3);
    int const n = decode(&g,m,8);
    check(n == 1 && strcmp(m[0].text,Header) == 0 && m[0].agreed,"one burst damaged: the header (two agreeing)");
    free(g.x);
  }
  // Each burst damaged somewhere else: the majority, character by character
  {
    int const b0[] = {41,-1},b1[] = {170,-1},b2[] = {300,-1}; // (characters 5, 21 and 37: a location, the time, the sender)
    int const *const flips[3] = {b0,b1,b2};
    struct gen g = make(8000);
    message(&g,Header,flips,3);
    int const n = decode(&g,m,8);
    check(n == 1 && strcmp(m[0].text,Header) == 0 && !m[0].agreed,"each burst damaged elsewhere: the header (the majority)");
    free(g.x);
  }
  // One burst alone (the others lost)
  {
    struct gen g = make(8000);
    message(&g,Header,NULL,1);
    int const n = decode(&g,m,8);
    check(n == 1 && strcmp(m[0].text,Header) == 0 && m[0].bursts == 1,"one burst alone: the header");
    free(g.x);
  }
  // One burst alone and damaged so it doesn't parse: nothing
  {
    int const bad[] = {8 * 9 + 1,-1}; // ('T' of TOR made 'V'... still a letter: make a digit a letter)
    int const bad2[] = {8 * 13 + 6,-1}; // (a location's first digit: '0' to 'p', not a header character)
    int const *const flips[1] = {bad2};
    (void)bad;
    struct gen g = make(8000);
    message(&g,Header,flips,1);
    int const n = decode(&g,m,8);
    check(n == 0,"one burst alone, damaged: nothing taken from it");
    free(g.x);
  }

  // The eighth bit set in every character: the header (7-bit ASCII)
  {
    High_bit = true;
    struct gen g = make(8000);
    message(&g,Header,NULL,3);
    High_bit = false;
    int const n = decode(&g,m,8);
    check(n == 1 && strcmp(m[0].text,Header) == 0,"each character's eighth bit set: the header");
    free(g.x);
  }
  // Three different digits at one position: no majority there, nothing
  {
    // (Header[15] is a location's third digit, '6'; made '2', '4' and '7')
    int const d0[] = {8 * 15 + 2,-1};               // '6' 0x36 -> 0x32 '2'
    int const d1[] = {8 * 15 + 1,-1};               // '6' 0x36 -> 0x34 '4'
    int const d2[] = {8 * 15 + 0,-1};               // '6' 0x36 -> 0x37 '7'
    int const *const flips[3] = {d0,d1,d2};
    struct gen g = make(8000);
    message(&g,Header,flips,3);
    int const n = decode(&g,m,8);
    check(n == 0,"three different digits at one position: no majority, nothing");
    free(g.x);
  }
  // ZCZC damaged in one burst, a location in each of the others: two good
  // copies of every position, the header
  {
    int const z0[] = {8 * 1 + 0,8 * 1 + 1,-1};       // the first C damaged
    int const z1[] = {8 * 14 + 0,-1};                // a location digit
    int const z2[] = {8 * 22 + 1,-1};                // another
    int const *const flips[3] = {z0,z1,z2};
    struct gen g = make(8000);
    message(&g,Header,flips,3);
    int const n = decode(&g,m,8);
    check(n == 1 && strcmp(m[0].text,Header) == 0,"ZCZC damaged in one burst, locations in the others: the header");
    free(g.x);
  }
  // A run of three characters damaged, somewhere else in each burst: kept
  // (the burst not ended there), the majority mends them
  {
    int const r0[] = {8 * 6 + 7,8 * 7 + 7,8 * 8 + 7,8 * 6 + 6,8 * 7 + 6,8 * 8 + 6,-1};      // made not of a header
    int const r1[] = {8 * 20 + 7,8 * 21 + 7,8 * 22 + 7,8 * 20 + 6,8 * 21 + 6,8 * 22 + 6,-1};
    int const r2[] = {8 * 35 + 7,8 * 36 + 7,8 * 37 + 7,8 * 35 + 6,8 * 36 + 6,8 * 37 + 6,-1};
    int const *const flips[3] = {r0,r1,r2};
    struct gen g = make(8000);
    message(&g,Header,flips,3);
    int const n = decode(&g,m,8);
    check(n == 1 && strcmp(m[0].text,Header) == 0 && !m[0].agreed,"three characters damaged in a row, elsewhere in each burst: the header");
    free(g.x);
  }

  // A short fade (one character at a quarter of the level), somewhere else
  // in each burst: the burst not ended there, the header
  {
    struct gen g = make(8000);
    silence(&g,0.5);
    int const at[3] = {16,30,44};
    for(int k = 0; k < 3; k++){
      Fade_at = at[k];
      burst(&g,Header,NULL);
      silence(&g,1.0);
    }
    Fade_at = -1;
    silence(&g,1.0);
    int const n = decode(&g,m,8);
    check(n == 1 && strcmp(m[0].text,Header) == 0,"a short fade, elsewhere in each burst: the header");
    free(g.x);
  }
  // Two of ZCZC damaged in one burst (it can't be told on its own), a
  // location in each of the others: every position has two good copies
  {
    int const z0[] = {8 * 1 + 0,8 * 1 + 1,8 * 2 + 0,8 * 2 + 1,-1};
    int const z1[] = {8 * 14 + 0,-1};
    int const z2[] = {8 * 22 + 1,-1};
    int const *const flips[3] = {z0,z1,z2};
    struct gen g = make(8000);
    message(&g,Header,flips,3);
    int const n = decode(&g,m,8);
    check(n == 1 && strcmp(m[0].text,Header) == 0,"two of ZCZC damaged in one burst, locations in the others: the header");
    free(g.x);
  }
  // A location digit damaged into '+' in one burst (not where a '+' can
  // be), a sender character in each of the others: not taken for the
  // delimiter, the burst read whole, the header
  {
    int const q0[] = {8 * 16 + 0,8 * 16 + 1,8 * 16 + 3,8 * 16 + 4,-1}; // ('0' 0x30 at 16 made '+' 0x2B)
    int const p1[] = {8 * 44 + 1,-1},p2[] = {8 * 46 + 1,-1};          // (sender characters)
    int const *const flips[3] = {q0,p1,p2};
    struct gen g = make(8000);
    message(&g,Header,flips,3);
    int const n = decode(&g,m,8);
    check(Header[16] == '0' && (('0' ^ 0x01 ^ 0x02 ^ 0x08 ^ 0x10) == '+')
	  && n == 1 && strcmp(m[0].text,Header) == 0,
	  "a location digit damaged into '+' in one burst, sender characters in the others: the header");
    free(g.x);
  }
  // NNNN with a different character damaged in each burst: the end of message
  {
    int const e0[] = {8 * 0 + 1,-1},e1[] = {8 * 1 + 1,-1},e2[] = {8 * 2 + 1,-1};
    int const *const flips[3] = {e0,e1,e2};
    struct gen g = make(8000);
    message(&g,"NNNN",flips,3);
    int const n = decode(&g,m,8);
    check(n == 1 && m[0].kind == SAME_EOM && !m[0].agreed,"NNNN damaged differently in each burst: the end of message (the majority)");
    free(g.x);
  }

  // The end of message; a header and its end in turn
  {
    struct gen g = make(8000);
    message(&g,"NNNN",NULL,3);
    int const n = decode(&g,m,8);
    check(n == 1 && m[0].kind == SAME_EOM && m[0].bursts == 3,"the end of message (NNNN)");
    free(g.x);
  }
  {
    struct gen g = make(8000);
    message(&g,Header,NULL,3);
    silence(&g,20); // (the voice message, here silence)
    message(&g,"NNNN",NULL,3);
    int const n = decode(&g,m,8);
    check(n == 2 && m[0].kind == SAME_HEADER && m[1].kind == SAME_EOM,"a header, then its end of message, in turn");
    free(g.x);
  }

  // The longest header: 31 locations
  {
    char longest[SAME_MAXLEN + 1] = "ZCZC-WXR-SVR-";
    for(int k = 0; k < 31; k++){
      char loc[8];
      snprintf(loc,sizeof loc,"0360%02d%c",k + 1,k == 30 ? '+' : '-');
      strcat(longest,loc);
    }
    strcat(longest,"0100-3402010-KBUF/NWS-");
    struct gen g = make(8000);
    message(&g,longest,NULL,3);
    int const n = decode(&g,m,8);
    snprintf(what,sizeof what,"the longest header (31 locations, %zu characters)",strlen(longest));
    check(n == 1 && m[0].nlocations == 31 && strcmp(m[0].text,longest) == 0,what);
    free(g.x);
  }

  // Noise alone, a minute: nothing
  {
    struct gen g = make(8000);
    g.noise = 0.5;
    silence(&g,60);
    int const n = decode(&g,m,8);
    check(n == 0,"a minute of noise: nothing");
    free(g.x);
  }

  // The delimiter only at the 31 places one can be (19, 26... 229)
  {
    char t[SAME_MAXLEN + 1];
    memset(t,'0',sizeof t - 1);
    t[sizeof t - 1] = '\0';
    t[236] = '+';                    // (past the 31st location: not one)
    long const past = same_plus(t,strlen(t));
    t[229] = '+';
    long const last = same_plus(t,strlen(t));
    t[229] = '0';
    t[230] = '+';                    // (not on a boundary)
    long const off = same_plus(t,strlen(t));
    check(past == -1 && last == 229 && off == -1,"the delimiter only where a location can end, up to the 31st");
  }

  // Malformed headers refused
  {
    struct same_message t;
    char const *const bad[] = {
      "ZCZC-WXR-TOR-03602-+0030-3401945-KBUF/NWS-",     // a location short
      "ZCZC-WXR-TOR-036029+0060-3401945-KBUF/NWS-",     // 60 minutes
      "ZCZC-WXR-TOR-036029+0030-3672345-KBUF/NWS-",     // day 367
      "ZCZC-WXR-TOR-036029+0030-3401945-KBUF/NW-",      // a sender of 7
      "ZCZC-WXR-TOR-036029+0030-3401945-KBUF/NWS",      // no final '-'
      "ZCZC-WXR-TOR+0030-3401945-KBUF/NWS-",            // no location
      "XCZC-WXR-TOR-036029+0030-3401945-KBUF/NWS-",
      "ZCZC-XYZ-TOR-036029+0030-3401945-KBUF/NWS-",     // no such originator
      "ZCZC-WXR-TOR-036029+0101-3401945-KBUF/NWS-",     // not a 30-minute step past an hour
      "ZCZC-WXR-TOR-036029+0010-3401945-KBUF/NWS-",     // not a 15-minute step
      "ZCZC-WXR-TOR-036029+0000-3401945-KBUF/NWS-",
    };
    bool none = true;
    for(size_t k = 0; k < sizeof bad / sizeof bad[0]; k++)
      none &= !same_parse(bad[k],&t);
    check(none && same_parse(Header,&t),"malformed headers refused, a good one taken");
    char const *const good[] = {"ZCZC-EAS-RMT-036029+0015-3401945-KBUF/NWS-","ZCZC-CIV-CEM-036029+0045-3401945-KBUF/NWS-",
                                "ZCZC-PEP-EAN-000000+0130-3401945-KBUF/NWS-","ZCZC-WXR-WSW-036029+1200-3401945-KBUF/NWS-"};
    bool all = true;
    for(size_t k = 0; k < sizeof good / sizeof good[0]; k++)
      all &= same_parse(good[k],&t);
    check(all,"the four originators, and durations in their steps, taken");
  }

  puts(Failures ? "SAME tests FAILED" : "SAME tests passed");
  return Failures != 0;
}
