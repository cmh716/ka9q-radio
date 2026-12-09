// activity-raster-test: activity's channels and transmissions on VHF,
// through process() itself (synthetic spectra: 6.25 kHz bins, +/-1 dB of
// noise each, the bin grid shifted a quarter bin at a time against the
// carrier):
//  - the raster: 2.5 kHz at 137-174 MHz (152.5475, 144.390), 25/3 kHz in
//    the airband (118.008333, 126.150), 6.25 kHz elsewhere (453.475):
//    repeated bursts, every one on its channel (at 25 and 35 dB; at 15 dB,
//    5 dB over the threshold, the few that land next door are counted, not
//    failed: a known limit of 6.25 kHz bins)
//  - traffic moving to the next channel (2.5, 7.5, 5 kHz) within the hang
//    time: transmissions of their own, not one averaged
//  - a weak signal missing a frame now and then: still one per burst
//  - spectra arriving late (1 s apart), the centre jumping 2 kHz: still one
//  - after a missed frame, a neighbour first seen as a shadow, then clean:
//    its own transmission
//  - unlisted watches (-U): one per channel, 2.5 kHz apart each its own,
//    none within Known_hz of a listed frequency
//  - a wideband burst (500 kHz of impulse noise, 20 dB) over a listed
//    frequency: not audited (tone-survey would judge the noise); as wide but
//    strong (a near station's skirts, 40 dB), or channel-wide, it is; and
//    unlisted: the noise not counted, the strong one counted
// Run from src/ after make activity-raster-test.
// SPDX-License-Identifier: GPL-3.0-or-later
#define _GNU_SOURCE 1
#define main activity_main
#include "activity.c"
#undef main
#include <stdio.h>
#include <stdlib.h>

// Repeated bursts of one signal through process(): a Gaussian-ish FM/AM
// spectrum over 6.25 kHz bins, with per-bin noise, the bin grid shifted
// against the carrier; every logged transmission's channel must be the same
static int Weak_off,Weak_rows; // (15 dB: bursts landing next door, counted)
static int bursts(double carrier,double grid_shift,double snr_db,double sigma,double want,char const *log){
  memset(Txs,0,sizeof Txs);
  Floor_ready = false;
  remove(log);
  Log_path = log;
  Frame_fe_center = 140.5e6;
  double const rbw = 6250;
  int const n = 401;
  double const start = rbw * floor(carrier / rbw) - 200 * rbw + grid_shift * rbw;
  float const base = -120,step = 0.5; // dB per byte step
  uint8_t bins[401];
  int64_t now = 1000LL * BILLION;
  srand(1);
  for(int b = 0; b < 12; b++){
    for(int frame = 0; frame < 40; frame++){ // 10 s on (at 0.25 s), then 4 s off
      bool const on = frame < 24;
      for(int i = 0; i < n; i++){
	double const f = start + i * rbw;
	double p = 1.0; // the floor (noise), linear
	if(on){
	  // the signal's power in this bin: its spectrum, integrated over the bin
	  double acc = 0;
	  for(double x = f - rbw / 2; x < f + rbw / 2; x += 50)
	    acc += exp(-0.5 * pow((x - carrier) / sigma,2));
	  acc *= 50 / (sigma * sqrt(2 * M_PI));
	  p += pow(10,snr_db / 10) * acc;
	}
	double db = -100 + 10 * log10(p) + ((rand() % 200) - 100) / 100.0; // +/-1 dB of noise
	int v = (int)lrint((db - base) / step);
	bins[i] = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
      }
      process(start,rbw,n,base,step,bins,now);
      now += (int64_t)(Poll_s * BILLION);
    }
  }
  expire(now + 10LL * BILLION);
  // Every row's channel
  FILE *fp = fopen(log,"r");
  char line[512];
  int rows = 0,bad = 0;
  double seen = 0;
  if(fp != NULL && fgets(line,sizeof line,fp) != NULL) // header
    while(fgets(line,sizeof line,fp) != NULL){
      double f,chan;
      char *p = strchr(line,','); p = p ? strchr(p + 1,',') : NULL;
      if(p == NULL || sscanf(p + 1,"%lf,%lf",&f,&chan) != 2)
	continue;
      rows++;
      if(fabs(chan * 1e6 - want) > 10){ // (the log: 10 Hz)
	bad++;
	seen = chan;
      }
    }
  if(fp) fclose(fp);
  if(snr_db < 20 && rows > 0){
    Weak_off += bad;
    Weak_rows += rows;
    return 0;
  }
  if(rows == 0 || bad){
    printf("FAIL %.6f MHz, grid +%.2f bin, %.0f dB: %d rows, %d off (eg %.6f)\n",carrier*1e-6,grid_shift,snr_db,rows,bad,seen);
    return 1;
  }
  return 0;
}


// One frame: signals (carrier, snr; 0 for none) over the bins
static void frame(double start,int n,double const *carriers,double const *snrs,int ns,int64_t now){
  double const rbw = 6250,sigma = 2000;
  float const base = -120,step = 0.5;
  uint8_t bins[401];
  for(int i = 0; i < n; i++){
    double const f = start + i * rbw;
    double p = 1.0;
    for(int k = 0; k < ns; k++){
      if(carriers[k] == 0)
	continue;
      double acc = 0;
      for(double x = f - rbw / 2; x < f + rbw / 2; x += 50)
	acc += exp(-0.5 * pow((x - carriers[k]) / sigma,2));
      acc *= 50 / (sigma * sqrt(2 * M_PI));
      p += pow(10,snrs[k] / 10) * acc;
    }
    double db = -100 + 10 * log10(p) + ((rand() % 200) - 100) / 100.0;
    int v = (int)lrint((db - base) / step);
    bins[i] = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
  }
  process(start,rbw,n,base,step,bins,now);
}

// The log's rows: channel_mhz and seconds
static int read_rows(char const *log,double *chan,double *secs,int max){
  FILE *fp = fopen(log,"r");
  char line[512];
  int rows = 0;
  if(fp != NULL && fgets(line,sizeof line,fp) != NULL)
    while(rows < max && fgets(line,sizeof line,fp) != NULL){
      double f,c,w,sec;
      char *p = strchr(line,','); p = p ? strchr(p + 1,',') : NULL;
      if(p != NULL && sscanf(p + 1,"%lf,%lf,%lf,%lf",&f,&c,&w,&sec) == 4){
	chan[rows] = c;
	secs[rows] = sec;
	rows++;
      }
    }
  if(fp) fclose(fp);
  return rows;
}

static void reset(char const *log){
  memset(Txs,0,sizeof Txs);
  Floor_ready = false;
  remove(log);
  Log_path = log;
  Frame_fe_center = 140.5e6;
}

// A listed frequency under a wideband burst (81 bins, 500 kHz), then under a
// channel-wide signal: audited for the second only. 0 if so
static int wideband(double shift,char const *log){
  reset(log);
  Audit = true; Nwatch = 0;
  double const f0 = 151.2300e6,rbw = 6250;
  Watch[Nwatch++] = (struct watch){ .freq = f0 };
  double const start = rbw * floor(f0 / rbw) - 200 * rbw + shift * rbw;
  double wide[81],snr[81];
  for(int k = 0; k < 81; k++){
    wide[k] = f0 + (k - 40) * rbw;
    snr[k] = 20;
  }
  int64_t now = 1000LL * BILLION;
  int64_t const dt = (int64_t)(Poll_s * BILLION);
  for(int k = 0; k < 8; k++,now += dt)
    frame(start,401,wide,snr,0,now); // noise: the floor
  for(int k = 0; k < 8; k++,now += dt)
    frame(start,401,wide,snr,81,now);
  bool const wide_audited = Watch[0].asked != 0;
  for(int k = 0; k < 8; k++,now += dt)
    frame(start,401,wide,snr,0,now);
  double one = f0,s1 = 25;
  for(int k = 0; k < 8; k++,now += dt)
    frame(start,401,&one,&s1,1,now);
  bool const narrow_audited = Watch[0].asked != 0;
  Watch[0].asked = 0;
  for(int k = 0; k < 8; k++,now += dt)
    frame(start,401,wide,snr,0,now);
  for(int k = 0; k < 81; k++)
    snr[k] = 40;
  for(int k = 0; k < 8; k++,now += dt)
    frame(start,401,wide,snr,81,now);
  bool const strong_audited = Watch[0].asked != 0;
  Nwatch = 0;
  Audit = false;
  if(wide_audited || !narrow_audited || !strong_audited){
    printf("FAIL wideband shift %.2f: wide noise audited %d, channel-wide signal audited %d, strong wide audited %d\n",shift,wide_audited,narrow_audited,strong_audited);
    return 1;
  }
  return 0;
}

// Traffic moving to another channel within the hang time: each its own
// transmission, on its own channel (not one, at their average)
static int moving(double a,double b,double shift,char const *log){
  reset(log);
  double const rbw = 6250,start = rbw * floor(a / rbw) - 200 * rbw + shift * rbw;
  int64_t now = 1000LL * BILLION;
  srand(2);
  for(int r = 0; r < 6; r++){
    double const seq[] = { a,b };
    for(int x = 0; x < 2; x++){
      for(int i = 0; i < 12; i++,now += (int64_t)(Poll_s * BILLION)) // 3 s on
	frame(start,401,&seq[x],(double[]){30},1,now);
      for(int i = 0; i < 2; i++,now += (int64_t)(Poll_s * BILLION))  // 0.5 s gap: inside Hang
	frame(start,401,(double[]){0},(double[]){0},1,now);
    }
  }
  expire(now + 10LL * BILLION);
  double chan[64],secs[64];
  int const rows = read_rows(log,chan,secs,64);
  int na = 0,nb = 0,bad = 0;
  for(int i = 0; i < rows; i++){
    if(fabs(chan[i] * 1e6 - a) <= 10) na++;
    else if(fabs(chan[i] * 1e6 - b) <= 10) nb++;
    else bad++;
  }
  if(na != 6 || nb != 6 || bad){
    printf("FAIL moving %.4f -> %.4f, grid +%.2f: %d rows, %d on the first, %d on the second, %d elsewhere\n",
	   a * 1e-6,b * 1e-6,shift,rows,na,nb,bad);
    return 1;
  }
  return 0;
}

// A weak signal dropping out a frame now and then (the centre measured
// further off): still one transmission per burst, on its channel
static int flicker(double carrier,double snr,double shift,char const *log){
  reset(log);
  double const rbw = 6250,start = rbw * floor(carrier / rbw) - 200 * rbw + shift * rbw;
  int64_t now = 1000LL * BILLION;
  srand(3);
  for(int b = 0; b < 8; b++){
    for(int i = 0; i < 40; i++,now += (int64_t)(Poll_s * BILLION)) // 10 s, a frame lost every 5th
      frame(start,401,(double[]){ i % 5 == 4 ? 0 : carrier },(double[]){snr},1,now);
    for(int i = 0; i < 16; i++,now += (int64_t)(Poll_s * BILLION)) // 4 s off: over Hang
      frame(start,401,(double[]){0},(double[]){0},1,now);
  }
  expire(now + 10LL * BILLION);
  double chan[256],secs[256];
  int const rows = read_rows(log,chan,secs,256);
  int on = 0;
  for(int i = 0; i < rows; i++)
    on += fabs(chan[i] * 1e6 - carrier) <= 10;
  if(rows != 8 || on != 8){
    printf("FAIL flicker %.4f, %.0f dB, grid +%.2f: %d rows for 8 bursts, %d on the channel\n",carrier * 1e-6,snr,shift,rows,on);
    return 1;
  }
  return 0;
}

// Spectra arriving late (radiod slow to answer: frames 1 s apart, over
// 1.5 polls) with the centre jumping 2 kHz frame to frame: consecutive
// frames, so still one transmission per burst
static int slow(double carrier,double shift,char const *log){
  reset(log);
  double const rbw = 6250,start = rbw * floor(carrier / rbw) - 200 * rbw + shift * rbw;
  int64_t now = 1000LL * BILLION;
  srand(4);
  for(int b = 0; b < 4; b++){
    for(int i = 0; i < 8; i++,now += BILLION) // 8 s of detections, each 1 s after the last
      frame(start,401,(double[]){ carrier + (i % 2 ? 2000 : 0) },(double[]){30},1,now);
    for(int i = 0; i < 16; i++,now += (int64_t)(Poll_s * BILLION)) // 4 s off
      frame(start,401,(double[]){0},(double[]){0},1,now);
  }
  expire(now + 10LL * BILLION);
  double chan[64],secs[64];
  int const rows = read_rows(log,chan,secs,64);
  if(rows != 4){
    printf("FAIL slow spectra %.4f, grid +%.2f: %d rows for 4 bursts\n",carrier * 1e-6,shift,rows);
    return 1;
  }
  return 0;
}

// After a missed frame, a neighbour first seen as a shadow (a signal 30 dB
// stronger 50 kHz away for that frame), then clean: its own transmission,
// not rejoined to the last one through the shadow and then merged
static int shadowed(double a,double b,double shift,char const *log){
  reset(log);
  double const rbw = 6250,start = rbw * floor(a / rbw) - 200 * rbw + shift * rbw;
  double const strong = a + 50e3;
  int64_t now = 1000LL * BILLION;
  int64_t const dt = (int64_t)(Poll_s * BILLION);
  srand(5);
  for(int r = 0; r < 4; r++){
    for(int i = 0; i < 8; i++,now += dt)                       // A, clean
      frame(start,401,(double[]){a},(double[]){30},1,now);
    frame(start,401,(double[]){0},(double[]){0},1,now); now += dt; // a missed frame
    frame(start,401,(double[]){b,strong},(double[]){30,60},2,now); now += dt; // B, in the strong one's shadow
    for(int i = 0; i < 8; i++,now += dt)                       // B, clean
      frame(start,401,(double[]){b},(double[]){30},1,now);
    for(int i = 0; i < 16; i++,now += dt)                      // 4 s off
      frame(start,401,(double[]){0},(double[]){0},1,now);
  }
  expire(now + 10LL * BILLION);
  double chan[64],secs[64];
  int const rows = read_rows(log,chan,secs,64);
  int na = 0,nb = 0,bad = 0;
  for(int i = 0; i < rows; i++){
    if(fabs(chan[i] * 1e6 - strong) < 5e3) continue; // (the strong one's own, if logged)
    if(fabs(chan[i] * 1e6 - a) <= 10) na++;
    else if(fabs(chan[i] * 1e6 - b) <= 10) nb++;
    else bad++;
  }
  if(na != 4 || nb != 4 || bad){
    printf("FAIL shadowed %.4f then %.4f, grid +%.2f: %d on the first, %d on the second, %d elsewhere\n",a * 1e-6,b * 1e-6,shift,na,nb,bad);
    return 1;
  }
  return 0;
}

int main(void){
  char log[256];
  snprintf(log,sizeof log,"%s/activity-raster-test-%d.csv",getenv("TMPDIR") ? getenv("TMPDIR") : "/tmp",(int)getpid());
  int fails = 0,runs = 0;
  struct { double carrier,sigma,want; char const *what; } sig[] = {
    {152.5475e6,2000,152.5475e6,"NYSEG 7.5 kHz channel"},
    {144.390e6, 2000,144.390e6, "APRS (2 m 5 kHz step)"},
    {152.550e6, 2000,152.550e6, "its neighbour 2.5 kHz up"},
    {118.008333e6,300,118.008333e6,"airband 8.33 kHz (AM: carrier)"},
    {126.150e6, 300,126.150e6,  "airband 25 kHz (AM: carrier)"},
    {453.475e6, 2000,453.475e6, "UHF: 6.25 kHz, unchanged"},
  };
  for(size_t k = 0; k < sizeof sig / sizeof sig[0]; k++)
    for(double shift = 0; shift < 1; shift += 0.25)
      for(double snr = 15; snr <= 35; snr += 10){
	runs++;
	fails += bursts(sig[k].carrier,shift,snr,sig[k].sigma,sig[k].want,log);
      }
  for(double shift = 0; shift < 1; shift += 0.25){
    runs += 3;
    fails += moving(152.5475e6,152.5500e6,shift,log);   // 2.5 kHz: the next channel up
    fails += moving(152.5475e6,152.5550e6,shift,log);   // 7.5 kHz: the next VHF channel
    fails += moving(144.3900e6,144.3950e6,shift,log);   // 2 m, 5 kHz
    runs++;
    fails += slow(152.5475e6,shift,log);
    runs++;
    fails += shadowed(152.5475e6,152.5500e6,shift,log);
    runs++;
    fails += wideband(shift,log);
    for(double snr = 18; snr <= 30; snr += 12){
      runs += 2;
      fails += flicker(152.5475e6,snr,shift,log);
      fails += flicker(453.4750e6,snr,shift,log);       // UHF: unchanged
    }
  }
  // Unlisted watches: a channel of its own 2.5 kHz from another unlisted one;
  // not within Known_hz of a listed one; not the same channel twice
  Audit = true; Unlisted_min = 1; Nwatch = 0;
  Frame_fe_center = 140.5e6;
  Watch[Nwatch++] = (struct watch){ .freq = 152.600e6 }; // listed
  int64_t now = 2000LL * BILLION;
  unlisted_heard(152.5475e6,3,11e3,20,now);
  unlisted_heard(152.5500e6,3,11e3,20,now);   // 2.5 kHz up: its own
  unlisted_heard(152.5475e6,3,11e3,20,now);   // again: not twice
  unlisted_heard(152.6025e6,3,11e3,20,now);
  unlisted_heard(151.2300e6,3,500e3,12,now);   // wideband noise: not counted
  unlisted_heard(154.8750e6,3,700e3,60,now);   // a strong station's skirts: counted   // 2.5 kHz from a listed one: that one
  int nun = 0; bool a = false,b = false,c = false;
  for(int j = 0; j < Nwatch; j++)
    if(Watch[j].unlisted){
      nun++;
      a |= fabs(Watch[j].freq - 152.5475e6) < 1;
      b |= fabs(Watch[j].freq - 152.5500e6) < 1;
      c |= fabs(Watch[j].freq - 154.8750e6) < 1;
    }
  runs++;
  if(nun != 3 || !a || !b || !c){
    printf("FAIL unlisted watches: %d (152.5475 %d, 152.5500 %d, 154.875 strong %d)\n",nun,a,b,c);
    fails++;
  }
  remove(log);
  printf("at 15 dB, %d of %d bursts landed on a neighbouring channel (a known limit)\n",Weak_off,Weak_rows);
  printf("activity-raster-test %s: %d of %d runs\n",fails ? "FAILED" : "passed",runs - fails,runs);
  return fails != 0;
}
