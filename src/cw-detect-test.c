// cw-detect-test: Morse IDs keyed at several speeds and tones, over noise,
// after voice-like audio and alone, read back; and no ID where there's none
// SPDX-License-Identifier: GPL-3.0-or-later
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "cw-detect.h"

static unsigned Seed = 7;
static float gauss(void){
  Seed = Seed * 1103515245u + 12345u; float const u1 = ((Seed >> 8) + 1.0f) / 16777217.0f;
  Seed = Seed * 1103515245u + 12345u; float const u2 = (Seed >> 8) / 16777216.0f;
  return sqrtf(-2 * logf(u1)) * cosf(2 * (float)M_PI * u2);
}
static char const *morse(char c){
  static char const *const t[] = {".-","-...","-.-.","-..",".","..-.","--.","....","..",".---","-.-",".-..","--",
    "-.","---",".--.","--.-",".-.","...","-","..-","...-",".--","-..-","-.--","--.."};
  static char const *const d[] = {"-----",".----","..---","...--","....-",".....","-....","--...","---..","----."};
  if(c >= 'A' && c <= 'Z') return t[c - 'A'];
  if(c >= '0' && c <= '9') return d[c - '0'];
  return "";
}
// text keyed at wpm, tone hz, level amp, over noise, after `before` seconds of voice-like audio
static void run(struct cw_detect *c,char const *text,float wpm,float hz,float amp,float noise,float before,float jitter){
  cw_init(c,8000);
  float const dot = 1.2f / wpm; // seconds
  long i = 0;
  float phase = 0;
  for(; i < (long)(before * 8000); i++){
    float const t = i / 8000.0f;
    float const v = 0.1f * sinf(2 * (float)M_PI * 220 * t) * (0.5f + 0.5f * sinf(2 * (float)M_PI * 4 * t)) + 0.05f * sinf(2 * (float)M_PI * 660 * t);
    cw_sample(c,v + noise * gauss());
  }
  for(char const *p = text; *p; p++){
    if(*p == ' '){
      for(long k = 0; k < (long)(4 * dot * 8000); k++) cw_sample(c,noise * gauss());
      continue;
    }
    for(char const *m = morse(*p); *m; m++){
      float const l = (*m == '.' ? 1 : 3) * dot * (1 + jitter * ((rand() % 21) - 10) / 100.0f);
      for(long k = 0; k < (long)(l * 8000); k++, i++){
	phase += 2 * (float)M_PI * hz / 8000;
	cw_sample(c,amp * sinf(phase) + noise * gauss());
      }
      for(long k = 0; k < (long)(dot * 8000); k++) cw_sample(c,noise * gauss());
    }
    for(long k = 0; k < (long)(2 * dot * 8000); k++) cw_sample(c,noise * gauss());
  }
  for(long k = 0; k < 4000; k++) cw_sample(c,noise * gauss());
}

int main(void){
  static struct cw_detect c;
  struct { char const *text; float wpm,hz,amp,noise,before,jitter; char const *call; } const t[] = {
    {"WPGY566",20,1000,0.3f,0.01f,0,0,"WPGY566"},
    {"KA96302",15,800,0.2f,0.02f,3,0.1f,"KA96302"},
    {"DE W2ABC",25,1200,0.3f,0.01f,2,0.1f,"W2ABC"},
    {"WQXY123 ID",18,600,0.15f,0.03f,0,0.15f,"WQXY123"},
    {"KD2XYZ R",12,900,0.3f,0.02f,4,0.1f,"KD2XYZ"},
  };
  int bad = 0;
  char text[128],call[16];
  for(size_t k = 0; k < sizeof t / sizeof t[0]; k++){
    run(&c,t[k].text,t[k].wpm,t[k].hz,t[k].amp,t[k].noise,t[k].before,t[k].jitter);
    cw_decode(&c,text,sizeof text);
    cw_callsign(text,call,sizeof call);
    int const ok = strcmp(call,t[k].call) == 0;
    printf("%-12s %2.0f wpm %4.0f Hz: read \"%s\" -> %s %s\n",t[k].text,t[k].wpm,t[k].hz,text,call[0] ? call : "(none)",ok ? "" : "FAIL");
    bad += !ok;
  }
  // The formats: real ones kept; misreads (heard on the air) and words not
  struct { char const *text,*call; } const f[] = {
    {"KNEN375","KNEN375"},{"WPZM377","WPZM377"},{"KAN885","KAN885"},{"KA96302","KA96302"},{"WRAB123","WRAB123"},
    {"KAA8142","KAA8142"},{"KAB0223","KAB0223"},{"KA2738","KA2738"},{"KAP64","KAP64"},{"WQK68","WQK68"},
    {"W2ABC","W2ABC"},{"KD2XYZ","KD2XYZ"},{"AA2B","AA2B"},{"N2X","N2X"},{"E KNEN375","KNEN375"},
    {"KNEN37S",""},{"A201",""},{"AM2B",""},{"W2ABCD",""},{"WQAB12",""},{"KNENX375",""},{"KA1",""},{"KAAB1234",""},{"WA123456",""},{"K2",""},{"TEST",""},
  };
  for(size_t k = 0; k < sizeof f / sizeof f[0]; k++){
    cw_callsign(f[k].text,call,sizeof call);
    int const ok = strcmp(call,f[k].call) == 0;
    if(!ok)
      printf("format: \"%s\" -> \"%s\", not \"%s\" FAIL\n",f[k].text,call,f[k].call);
    bad += !ok;
  }
  // No ID: voice alone, noise alone
  run(&c,"",20,1000,0,0.02f,6,0);
  cw_decode(&c,text,sizeof text);
  cw_callsign(text,call,sizeof call);
  printf("voice only: read \"%s\" -> %s %s\n",text,call[0] ? call : "(none)",call[0] ? "FAIL" : "");
  bad += call[0] != 0;
  run(&c,"",20,1000,0,0.05f,0,0);
  for(int k = 0; k < 40000; k++) cw_sample(&c,0.05f * gauss());
  cw_decode(&c,text,sizeof text);
  cw_callsign(text,call,sizeof call);
  printf("noise only: read \"%s\" -> %s %s\n",text,call[0] ? call : "(none)",call[0] ? "FAIL" : "");
  bad += call[0] != 0;
  cw_free(&c);
  printf("cw-detect tests %s\n",bad ? "FAILED" : "passed");
  return bad ? 1 : 0;
}
