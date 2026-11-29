// cw-detect.h: a Morse ID in an FM transmission's audio: a tone (500-1300
// Hz) keyed on and off, as repeaters and many licensed stations send their
// callsigns. Streaming, 8 kHz: a bank of Goertzel filters 50 Hz apart, each
// 8 ms block's power kept (up to 25 s); at the end, the filter whose level
// is most clearly keyed (two levels, many changes between them), its marks
// and spaces timed, sorted into dots, dashes and gaps by their lengths, and
// read as Morse.
// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef CW_DETECT_H
#define CW_DETECT_H
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define CW_BLOCK 64          // 8 ms at 8 kHz
#define CW_FILTERS 17        // 500, 550 ... 1300 Hz
#define CW_MAX_BLOCKS 3125   // 25 s

struct cw_detect {
  float fs;
  float coeff[CW_FILTERS];
  float s1[CW_FILTERS],s2[CW_FILTERS];
  int fill;
  int n;                    // blocks kept
  float *power;             // [CW_MAX_BLOCKS][CW_FILTERS], dB (allocated at the first sample)
};

static inline void cw_init(struct cw_detect *c,float fs){
  float *keep = c->power;
  memset(c,0,sizeof *c);
  c->power = keep;
  c->fs = fs;
  for(int f = 0; f < CW_FILTERS; f++){
    float const hz = 500 + 50 * f;
    c->coeff[f] = 2 * cosf(2 * (float)M_PI * hz / fs);
  }
}
static inline void cw_free(struct cw_detect *c){
  free(c->power);
  c->power = NULL;
}

static inline void cw_sample(struct cw_detect *c,float x){
  if(c->n >= CW_MAX_BLOCKS)
    return;
  if(c->power == NULL && (c->power = malloc(sizeof(float) * CW_MAX_BLOCKS * CW_FILTERS)) == NULL)
    return;
  for(int f = 0; f < CW_FILTERS; f++){
    float const s = x + c->coeff[f] * c->s1[f] - c->s2[f];
    c->s2[f] = c->s1[f];
    c->s1[f] = s;
  }
  if(++c->fill < CW_BLOCK)
    return;
  for(int f = 0; f < CW_FILTERS; f++){
    double const p = (double)c->s1[f] * c->s1[f] + (double)c->s2[f] * c->s2[f] - (double)c->coeff[f] * c->s1[f] * c->s2[f];
    c->power[c->n * CW_FILTERS + f] = (float)(10 * log10(p / ((double)CW_BLOCK * CW_BLOCK) + 1e-15));
    c->s1[f] = c->s2[f] = 0;
  }
  c->fill = 0;
  c->n++;
}

static int cw_cmpf(void const *a,void const *b){
  float const x = *(float const *)a,y = *(float const *)b;
  return x < y ? -1 : x > y;
}
static int cw_cmpi(void const *a,void const *b){
  return *(int const *)a - *(int const *)b;
}

static char cw_letter(char const *code){
  static char const *const table[] = {
    "A.-","B-...","C-.-.","D-..","E.","F..-.","G--.","H....","I..","J.---","K-.-","L.-..","M--",
    "N-.","O---","P.--.","Q--.-","R.-.","S...","T-","U..-","V...-","W.--","X-..-","Y-.--","Z--..",
    "0-----","1.----","2..---","3...--","4....-","5.....","6-....","7--...","8---..","9----.",
    "/-..-.","?..--..",".-.-.-"
  };
  for(size_t i = 0; i < sizeof table / sizeof table[0]; i++)
    if(strcmp(code,table[i] + 1) == 0)
      return table[i][0];
  return '*';
}

// One filter's reading: its marks (blocks over thr, and a narrow tone: 10 dB
// over the median of all the filters then, which voice and noise, spread
// across many, aren't), timed and read as Morse. "" if it isn't keyed
static inline char const *cw_read(struct cw_detect const *c,int f,float thr,float const *median,char *out,size_t size){
  out[0] = '\0';
  int const n = c->n;
  int *len = malloc(sizeof(int) * (size_t)n);
  char *on = malloc((size_t)n);
  int *marks = malloc(sizeof(int) * (size_t)n);
  if(len == NULL || on == NULL || marks == NULL){
    free(len); free(on); free(marks);
    return out;
  }
  int runs = 0;
  for(int i = 0; i < n; i++){
    float const p = c->power[i * CW_FILTERS + f];
    char const s = p > thr && p - median[i] >= 10;
    if(runs > 0 && on[runs - 1] == s)
      len[runs - 1]++;
    else {
      on[runs] = s;
      len[runs++] = 1;
    }
  }
  // a one-block blip joined to its neighbours (noise on the envelope)
  int m = 0;
  for(int i = 0; i < runs; i++){
    if(len[i] == 1 && m > 0 && i + 1 < runs){
      len[m - 1] += 1 + len[i + 1];
      i++;
      continue;
    }
    if(m > 0 && on[m - 1] == on[i])
      len[m - 1] += len[i];
    else {
      on[m] = on[i];
      len[m++] = len[i];
    }
  }
  runs = m;
  // The dot: the marks' lengths in two clusters (the shorter the dots)
  int nm = 0;
  for(int i = 0; i < runs; i++)
    if(on[i])
      marks[nm++] = len[i];
  if(nm < 4)
    goto done;
  qsort(marks,(size_t)nm,sizeof marks[0],cw_cmpi);
  double split = (marks[0] + marks[nm - 1]) / 2.0;
  for(int it = 0; it < 10; it++){
    double a = 0,b = 0;
    int na = 0,nb = 0;
    for(int i = 0; i < nm; i++){
      if(marks[i] <= split){ a += marks[i]; na++; }
      else { b += marks[i]; nb++; }
    }
    if(na == 0 || nb == 0)
      break;
    split = (a / na + b / nb) / 2;
  }
  double dot = 0;
  int nd = 0;
  for(int i = 0; i < nm; i++)
    if(marks[i] <= split){
      dot += marks[i];
      nd++;
    }
  dot = nd > 0 ? dot / nd : marks[0];
  if(marks[nm - 1] < 2 * dot) // all one length: taken as dots
    split = marks[nm - 1];
  // 10 to 40 words a minute: a dot of 30 to 120 ms (4 to 15 blocks)
  if(dot < 3 || dot > 16)
    goto done;
  // Marks into dots and dashes; spaces: within a letter (about a dot),
  // between letters (3 dots), between words (7)
  char code[16];
  int nc = 0;
  size_t o = 0;
  for(int i = 0; i < runs && o + 3 < size; i++){
    if(on[i]){
      if(nc < (int)sizeof code - 1)
	code[nc++] = len[i] > split ? '-' : '.';
      continue;
    }
    if(len[i] < 2 * dot)
      continue;
    if(nc > 0){
      code[nc] = '\0';
      out[o++] = cw_letter(code);
      nc = 0;
    }
    if(len[i] >= 5 * dot && o > 0 && out[o - 1] != ' ')
      out[o++] = ' ';
  }
  if(nc > 0 && o + 1 < size){
    code[nc] = '\0';
    out[o++] = cw_letter(code);
  }
  while(o > 0 && out[o - 1] == ' ')
    o--;
  out[o] = '\0';
 done:
  free(len); free(on); free(marks);
  return out;
}

static inline char const *cw_callsign(char const *text,char *out,size_t size);

// How well a reading reads: its characters, less three for each not read
// and one for each word of a single letter (noise reads as E, T, I...),
// and ten more with a callsign in it
static inline int cw_quality(char const *text){
  int q = 0,word = 0;
  for(char const *p = text;; p++){
    if(*p == ' ' || *p == '\0'){
      if(word == 1)
	q--;
      word = 0;
      if(*p == '\0')
	break;
      continue;
    }
    word++;
    q += *p == '*' ? -3 : 1;
  }
  char call[16];
  if(cw_callsign(text,call,sizeof call)[0] != '\0')
    q += 10;
  return q;
}

// The text keyed in the transmission (letters, digits, spaces between
// words; '*' for a character not read), or "" if none is: of the filters
// whose level is keyed (a spread of 12 dB or more between quiet and marks,
// 8 changes or more), the one whose reading reads best
static inline char const *cw_decode(struct cw_detect const *c,char *out,size_t size){
  out[0] = '\0';
  int const n = c->n;
  if(n < 40 || c->power == NULL)
    return out;
  float *sorted = malloc(sizeof(float) * (size_t)n);
  float *median = malloc(sizeof(float) * (size_t)n);
  char *try = malloc(size);
  if(sorted == NULL || median == NULL || try == NULL){
    free(sorted); free(median); free(try);
    return out;
  }
  for(int i = 0; i < n; i++){ // each block's median over the filters
    float b[CW_FILTERS];
    memcpy(b,&c->power[i * CW_FILTERS],sizeof b);
    qsort(b,CW_FILTERS,sizeof b[0],cw_cmpf);
    median[i] = b[CW_FILTERS / 2];
  }
  int best_q = 0;
  for(int f = 0; f < CW_FILTERS; f++){
    for(int i = 0; i < n; i++)
      sorted[i] = c->power[i * CW_FILTERS + f];
    qsort(sorted,(size_t)n,sizeof sorted[0],cw_cmpf);
    float const lo = sorted[n / 5],hi = sorted[(n * 9) / 10];
    if(hi - lo < 12)
      continue;
    float const thr = lo + (hi - lo) / 2;
    int changes = 0;
    for(int i = 1; i < n; i++)
      changes += (c->power[i * CW_FILTERS + f] > thr) != (c->power[(i - 1) * CW_FILTERS + f] > thr);
    if(changes < 8)
      continue;
    cw_read(c,f,thr,median,try,size);
    int const q = cw_quality(try);
    if(q > best_q){
      best_q = q;
      strcpy(out,try);
    }
  }
  free(sorted); free(median); free(try);
  return out;
}

// Whether word (n characters) is in a US callsign format:
//  - amateur and older GMRS: a prefix (K, N or W, with or without a letter
//    after it; or AA to AL), one digit, 1 to 3 letters (W2ABC, KD2XYZ, AA2B)
//  - land mobile and GMRS: K or W, letters then digits, in the lengths the
//    FCC's licenses have (NY and PA, 2026: 4+3 WPZM377, KNEN375; 3+3
//    KAN885; 3+4 legacy GMRS KAA8142; 2+5 KA96302; 3+2 KAP64; 2+4 KA2738)
// (A misread letter or digit seldom keeps the format: KNEN37S, A201)
static inline int cw_us_format(char const *w,size_t n){
  size_t letters = 0;
  while(letters < n && isupper((unsigned char)w[letters]))
    letters++;
  size_t digits = 0;
  while(letters + digits < n && isdigit((unsigned char)w[letters + digits]))
    digits++;
  size_t const rest = n - letters - digits;
  int const kw = w[0] == 'K' || w[0] == 'W';
  // land mobile and GMRS: all letters then all digits
  if(rest == 0 && kw){
    static int const lengths[][2] = {{4,3},{3,3},{3,4},{2,5},{3,2},{2,4}};
    for(size_t i = 0; i < sizeof lengths / sizeof lengths[0]; i++)
      if(letters == (size_t)lengths[i][0] && digits == (size_t)lengths[i][1])
	return 1;
  }
  // amateur: prefix, one digit, 1-3 letters (and nothing else)
  if(digits != 1 || rest < 1 || rest > 3)
    return 0;
  for(size_t i = letters + 1; i < n; i++)
    if(!isupper((unsigned char)w[i]))
      return 0;
  if(letters == 1)
    return w[0] == 'K' || w[0] == 'N' || w[0] == 'W';
  if(letters == 2)
    return w[0] == 'K' || w[0] == 'N' || w[0] == 'W' || (w[0] == 'A' && w[1] >= 'A' && w[1] <= 'L');
  return 0;
}

// The first word of text in a US callsign format; "" if none
static inline char const *cw_callsign(char const *text,char *out,size_t size){
  out[0] = '\0';
  char const *p = text;
  while(*p){
    while(*p == ' ')
      p++;
    char const *start = p;
    while(*p && *p != ' ')
      p++;
    size_t const n = (size_t)(p - start);
    if(n >= 3 && n <= 7 && n + 1 <= size && cw_us_format(start,n)){
      memcpy(out,start,n);
      out[n] = '\0';
      return out;
    }
  }
  return out;
}
#endif
