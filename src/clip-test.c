// clip-test: voice samples (clip.h): each radio's first few transmissions
// kept, then no more; Ogg Opus decoding back to the audio, its length exact,
// its tags the radio's; WAV; two in one second; an ID with a '/'; a folder
// that can't be written. Run from src/ after make clip-test.
// SPDX-License-Identifier: GPL-3.0-or-later
#define _GNU_SOURCE 1
#include "clip.h"
#include <sys/stat.h>
#include <sys/wait.h>

static int Failures;
static void check(bool ok,char const *what){
  printf("%s %s\n",ok ? "ok  " : "FAIL",what);
  Failures += !ok;
}

// An Ogg Opus file decoded: its samples (pre-skip and padding trimmed by
// the last granule), and its comments joined with '|'
static long decode(char const *path,float *out,long max,char *tags,size_t tsize){
  FILE *fp = fopen(path,"rb");
  if(fp == NULL)
    return -1;
  ogg_sync_state oy;
  ogg_stream_state os;
  ogg_sync_init(&oy);
  bool stream = false;
  OpusDecoder *dec = NULL;
  int rate = 0,preskip = 0;
  long got = 0;
  int64_t last_granule = 0;
  int packets = 0;
  tags[0] = '\0';
  for(;;){
    char *buf = ogg_sync_buffer(&oy,4096);
    size_t const n = fread(buf,1,4096,fp);
    ogg_sync_wrote(&oy,(long)n);
    ogg_page og;
    while(ogg_sync_pageout(&oy,&og) == 1){
      if(!stream){
	ogg_stream_init(&os,ogg_page_serialno(&og));
	stream = true;
      }
      ogg_stream_pagein(&os,&og);
      ogg_packet op;
      while(ogg_stream_packetout(&os,&op) == 1){
	if(packets == 0){
	  preskip = op.packet[10] | op.packet[11] << 8;
	  rate = op.packet[12] | op.packet[13] << 8 | op.packet[14] << 16;
	  int e;
	  dec = opus_decoder_create(rate,1,&e);
	} else if(packets == 1){
	  uint8_t const *p = op.packet + 8;
	  uint32_t const vl = p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
	  p += 4 + vl;
	  uint32_t const nc = p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
	  p += 4;
	  for(uint32_t k = 0; k < nc; k++){
	    uint32_t const l = p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24;
	    p += 4;
	    strncat(tags,(char const *)p,l < tsize - strlen(tags) - 2 ? l : 0);
	    strcat(tags,"|");
	    p += l;
	  }
	} else if(dec != NULL){
	  float pcm[5760];
	  int const k = opus_decode_float(dec,op.packet,(opus_int32)op.bytes,pcm,5760,0);
	  for(int i = 0; i < k && got < max; i++)
	    out[got++] = pcm[i];
	  if(op.granulepos >= 0)
	    last_granule = op.granulepos;
	}
	packets++;
      }
    }
    if(n == 0)
      break;
  }
  fclose(fp);
  if(stream)
    ogg_stream_clear(&os);
  ogg_sync_clear(&oy);
  if(dec != NULL)
    opus_decoder_destroy(dec);
  // (trimmed as a player does: pre-skip off the front, past the last granule off the end)
  long const ratio = rate ? 48000 / rate : 1;
  long const pre = preskip / ratio, end = (long)(last_granule / ratio);
  long const n = end - pre;
  if(n > 0 && pre + n <= got)
    memmove(out,out + pre,sizeof *out * (size_t)n);
  return n;
}

int main(void){
  char dir[] = "/tmp/clip-testXXXXXX";
  if(mkdtemp(dir) == NULL)
    return 1;
  int const rate = 8000;
  long const n = 3 * rate + 123; // (not a whole number of frames)
  float *x = malloc(sizeof *x * (size_t)n);
  for(long i = 0; i < n; i++)
    x[i] = 0.5f * sinf(2 * (float)M_PI * 440 * (float)i / rate) * (0.6f + 0.4f * sinf(2 * (float)M_PI * 3 * (float)i / rate));
  double const f = 453.8e6;
  time_t const t0 = 1796400000;

  // The first three kept, then no more
  int r[5];
  for(int k = 0; k < 5; k++)
    r[k] = clip_save(dir,f,"MDC 5648",x,n,rate,3,true,"151.4 PL",t0 + 60 * k);
  char folder[512];
  snprintf(folder,sizeof folder,"%s/453.8000 MDC 5648",dir);
  check(r[0] == 1 && r[1] == 1 && r[2] == 1 && r[3] == 0 && r[4] == 0 && clip_count(folder) == 3,
	"the first three transmissions of a radio kept, then no more");
  // The path and number of the one kept
  char saved[1200] = "";
  int number = 0;
  int const rp = clip_save_path(dir,f,"MDC 6000",x,n,rate,3,true,"",t0,saved,sizeof saved,&number);
  int number2 = 0;
  clip_save_path(dir,f,"MDC 6000",x,n,rate,3,true,"",t0 + 1,NULL,0,&number2);
  check(rp == 1 && number == 1 && number2 == 2 && strstr(saved,"/453.8000 MDC 6000/") && access(saved,F_OK) == 0,
	"the file kept: its path, and which of the radio's it is");
  // Another radio, another frequency: their own
  check(clip_save(dir,f,"MDC 5649",x,n,rate,3,true,"",t0) == 1 && clip_save(dir,460.1875e6,"MDC 5648",x,n,rate,3,true,"",t0) == 1,
	"another radio, and the same radio on another frequency: kept apart");

  // The Ogg file: decodes to the audio, its length exact, its tags the radio's
  char path[1024];
  struct tm tm;
  gmtime_r(&t0,&tm);
  char stamp[32];
  strftime(stamp,sizeof stamp,"%Y-%m-%dT%H%M%SZ",&tm);
  snprintf(path,sizeof path,"%s/%s.ogg",folder,stamp);
  float *y = malloc(sizeof *y * (size_t)(n + 48000));
  char tags[1024];
  long const m = decode(path,y,n + 48000,tags,sizeof tags);
  check(m == n,"Ogg: decoded to the same length (pre-skip and padding trimmed)");
  double err = 0,sig = 0;
  for(long i = rate / 10; i < n - rate / 10 && m == n; i++){ // (the edges aside)
    err += (y[i] - x[i]) * (y[i] - x[i]);
    sig += x[i] * x[i];
  }
  char what[256];
  snprintf(what,sizeof what,"Ogg: the audio back, close (%.1f dB SNR)",10 * log10(sig / (err + 1e-12)));
  check(m == n && 10 * log10(sig / (err + 1e-12)) > 10,what);
  check(strstr(tags,"RADIO=MDC 5648|") && strstr(tags,"FREQUENCY=453.8000 MHz|") && strstr(tags,"TONE=151.4 PL|")
	&& strstr(tags,"TITLE=MDC 5648 on 453.8000 MHz, ") && strstr(tags,"DATE=20"),
	"Ogg: its tags the radio, frequency, time and tone");

  // WAV
  char wdir[600];
  snprintf(wdir,sizeof wdir,"%s/wav",dir);
  check(clip_save(wdir,f,"FleetSync 114-1058",x,n,rate,3,false,"",t0) == 1,"WAV: kept");
  snprintf(path,sizeof path,"%s/453.8000 FleetSync 114-1058/%s.wav",wdir,stamp);
  struct stat st;
  check(stat(path,&st) == 0 && st.st_size == 44 + 2 * n,"WAV: its size, the header and the samples");

  // Two in one second: both kept; an ID with a '/': a name of its own
  check(clip_save(dir,f,"MDC 7777",x,n,rate,3,true,"",t0) == 1 && clip_save(dir,f,"MDC 7777",x,n,rate,3,true,"",t0) == 1,
	"two in one second: both kept");
  snprintf(folder,sizeof folder,"%s/453.8000 MDC 7777",dir);
  check(clip_count(folder) == 2,"...under names of their own");
  check(clip_save(dir,f,"X/../escape",x,n,rate,3,true,"",t0) == 1 && access(dir,F_OK) == 0,"an ID with a '/': kept inside its folder");
  snprintf(folder,sizeof folder,"%s/453.8000 X_.._escape",dir);
  check(clip_count(folder) == 1,"...as 'X_.._escape'");

  // A folder that can't be written: failed, nothing left behind
  char ro[600];
  snprintf(ro,sizeof ro,"%s/readonly",dir);
  mkdir(ro,0555);
  bool const root = geteuid() == 0;
  int const rr = clip_save(ro,f,"MDC 1",x,n,rate,3,true,"",t0);
  check(root || rr == -1,"a folder that can't be written: failed (-1)");

  // Writers at once (five processes, one radio): no more than the limit kept,
  // nothing left half-written
  for(int k = 0; k < 5; k++)
    if(fork() == 0)
      _exit(clip_save(dir,f,"MDC 4242",x,n,rate,3,true,"",t0) < 0 ? 1 : 0);
  int bad = 0;
  for(int k = 0; k < 5; k++){
    int status;
    wait(&status);
    bad += !WIFEXITED(status) || WEXITSTATUS(status) != 0;
  }
  snprintf(folder,sizeof folder,"%s/453.8000 MDC 4242",dir);
  int temps = 0;
  DIR *dd = opendir(folder);
  struct dirent *de;
  while(dd != NULL && (de = readdir(dd)) != NULL)
    temps += strncmp(de->d_name,".clip-",6) == 0;
  if(dd != NULL)
    closedir(dd);
  check(bad == 0 && clip_count(folder) == 3 && temps == 0,"five writers at once: three kept, none half-written left");

  // A link where a sample would go: not followed, not replaced, not counted;
  // nor a folder of that name
  char target[700],linkp[1200];
  snprintf(target,sizeof target,"%s/outside",dir);
  FILE *tf = fopen(target,"w");
  fputs("untouched",tf);
  fclose(tf);
  snprintf(folder,sizeof folder,"%s/453.8000 MDC 3131",dir);
  mkdir(folder,0755);
  snprintf(linkp,sizeof linkp,"%s/%s.ogg",folder,stamp);
  if(symlink(target,linkp) != 0)
    perror("symlink");
  char odd[1200];
  snprintf(odd,sizeof odd,"%s/odd.ogg",folder);
  mkdir(odd,0755);
  int const rl = clip_save(dir,f,"MDC 3131",x,n,rate,1,true,"",t0);
  char buf[32] = "";
  tf = fopen(target,"r");
  if(fgets(buf,sizeof buf,tf) == NULL)
    buf[0] = '\0';
  fclose(tf);
  struct stat ls;
  check(rl == 1 && strcmp(buf,"untouched") == 0 && lstat(linkp,&ls) == 0 && S_ISLNK(ls.st_mode) && clip_count(folder) == 1,
	"a link with a sample's name: not followed nor replaced, not counted (the sample under another name)");

  // A link in place of a radio's folder: refused (ELOOP), nothing written
  // where it points
  char away[700],lnk[1200];
  snprintf(away,sizeof away,"%s/away",dir);
  mkdir(away,0755);
  snprintf(lnk,sizeof lnk,"%s/453.8000 MDC 8888",dir);
  if(symlink(away,lnk) != 0)
    perror("symlink");
  errno = 0;
  int const rs = clip_save(dir,f,"MDC 8888",x,n,rate,3,true,"",t0);
  int const es = errno;
  DIR *ad = opendir(away);
  int inaway = 0;
  while(ad != NULL && readdir(ad) != NULL)
    inaway++;
  if(ad != NULL)
    closedir(ad);
  check(rs == -1 && es == ELOOP && inaway == 2,"a link in place of a radio's folder: refused, nothing written where it points");

  // A folder that can't be listed (written to, not read): its count
  // unknown, nothing kept (not taken for an empty one)
  snprintf(folder,sizeof folder,"%s/453.8000 MDC 9999",dir);
  mkdir(folder,0755);
  chmod(folder,0300);
  int const ru = clip_save(dir,f,"MDC 9999",x,n,rate,3,true,"",t0);
  chmod(folder,0755);
  check(geteuid() == 0 || (ru == -1 && clip_count(folder) == 0),"a folder that can't be listed: nothing kept");

  // Its lock held by another writer: given up after the wait (EBUSY), not
  // waited on for ever
  snprintf(folder,sizeof folder,"%s/453.8000 MDC 7171",dir);
  mkdir(folder,0755);
  char lockf[1200];
  snprintf(lockf,sizeof lockf,"%s/.lock",folder);
  int const held = open(lockf,O_RDWR | O_CREAT,0644);
  flock(held,LOCK_EX);
  int pipefd[2];
  if(pipe(pipefd) != 0)
    return 1;
  pid_t const child = fork();
  if(child == 0){ // (another process: flock is per open file, not per process, but clearer so)
    errno = 0;
    int const r2 = clip_save(dir,f,"MDC 7171",x,n,rate,3,true,"",t0);
    int const out[2] = {r2,errno};
    if(write(pipefd[1],out,sizeof out) != sizeof out)
      _exit(2);
    _exit(0);
  }
  int res[2] = {0,0};
  struct timespec ts0,ts1;
  clock_gettime(CLOCK_MONOTONIC,&ts0);
  if(read(pipefd[0],res,sizeof res) != sizeof res)
    res[0] = 99;
  clock_gettime(CLOCK_MONOTONIC,&ts1);
  waitpid(child,NULL,0);
  close(held);
  double const took = (double)(ts1.tv_sec - ts0.tv_sec) + 1e-9 * (double)(ts1.tv_nsec - ts0.tv_nsec);
  snprintf(what,sizeof what,"a folder's lock held elsewhere: given up after the wait (%.1f s), EBUSY",took);
  check(res[0] == -1 && res[1] == EBUSY && took < 2 * CLIP_LOCK_WAIT_MS / 1000.0 + 1,what);

  char cmd[700];
  snprintf(cmd,sizeof cmd,"chmod -R u+w '%s'; rm -rf '%s'",dir,dir);
  if(system(cmd) != 0)
    fprintf(stderr,"(couldn't remove %s)\n",dir);
  free(x);
  free(y);
  puts(Failures ? "clip tests FAILED" : "clip tests passed");
  return Failures != 0;
}
