// clip.h: a few transmissions of each radio, kept as voice samples (tone-survey -S)
//
// A radio's own ID (MDC-1200, FleetSync) says which radio keyed up, not
// whose it is; hearing it talk usually does ("Engine 3 to Fire Control").
// clip_save() keeps the first few transmissions of each radio heard on each
// frequency, one file each, in a folder of their own:
//
//   <dir>/453.8000 MDC 5648/2026-12-05T142003Z.ogg
//
// Ogg Opus (or WAV), written in one go when the transmission ends, so the
// Ogg file's own tags carry what's known of it: the radio, the frequency,
// the time, its tone or code (RADIO=, FREQUENCY=, DATE=, TONE=; TITLE= for
// players). Written to a temporary file of its own (created exclusively, so
// nothing already there is followed or truncated) and published under its
// name with link(), which never replaces a file: a file there is complete,
// and no recording is ever overwritten. The count of recordings there (regular
// files) is the record of how many are kept, nothing else; the count and the
// publishing are done under the folder's lock (.lock), so writers at once
// (two tone-surveys on one folder) keep no more than the limit.
// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef KA9Q_CLIP_H
#define KA9Q_CLIP_H

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <sys/file.h>
#include <math.h>
#include <ogg/ogg.h>
#include <opus/opus.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

// A float sample (-1..1) as 16 bits
static inline int16_t clip_s16(float x){
  float v = x * 32767.0f;
  v = v > 32767.0f ? 32767.0f : v < -32768.0f ? -32768.0f : v;
  return (int16_t)lrintf(v);
}

static inline bool clip_put(FILE *fp,void const *p,size_t n){
  return fwrite(p,1,n,fp) == n;
}
static inline void clip_le32(uint8_t *p,uint32_t v){
  p[0] = v & 0xff; p[1] = (v >> 8) & 0xff; p[2] = (v >> 16) & 0xff; p[3] = (v >> 24) & 0xff;
}

static bool clip_wav(FILE *fp,float const *x,long n,int samprate){
  uint8_t h[44];
  uint32_t const data = (uint32_t)n * 2;
  memcpy(h,"RIFF",4); clip_le32(h + 4,36 + data); memcpy(h + 8,"WAVEfmt ",8);
  clip_le32(h + 16,16); h[20] = 1; h[21] = 0; h[22] = 1; h[23] = 0; // PCM, mono
  clip_le32(h + 24,(uint32_t)samprate); clip_le32(h + 28,(uint32_t)samprate * 2);
  h[32] = 2; h[33] = 0; h[34] = 16; h[35] = 0;
  memcpy(h + 36,"data",4); clip_le32(h + 40,data);
  if(!clip_put(fp,h,sizeof h))
    return false;
  for(long i = 0; i < n; i++){
    int16_t const s = clip_s16(x[i]);
    uint8_t const b[2] = {(uint8_t)(s & 0xff),(uint8_t)((uint16_t)s >> 8)};
    if(!clip_put(fp,b,2))
      return false;
  }
  return true;
}

static bool clip_pages(FILE *fp,ogg_stream_state *os,bool flush){
  ogg_page og;
  while(flush ? ogg_stream_flush(os,&og) : ogg_stream_pageout(os,&og))
    if(!clip_put(fp,og.header,(size_t)og.header_len) || !clip_put(fp,og.body,(size_t)og.body_len))
      return false;
  return true;
}

// Ogg Opus (RFC 7845), mono at samprate (8000, 12000, 16000, 24000 or
// 48000); tags: "KEY=value" strings, NULL-terminated
static bool clip_ogg(FILE *fp,float const *x,long n,int samprate,char const *const *tags){
  int error;
  OpusEncoder *enc = opus_encoder_create(samprate,1,OPUS_APPLICATION_VOIP,&error);
  if(enc == NULL)
    return false;
  opus_encoder_ctl(enc,OPUS_SET_BITRATE(16000)); // speech
  opus_int32 lookahead = 0;
  if(opus_encoder_ctl(enc,OPUS_GET_LOOKAHEAD(&lookahead)) != OPUS_OK || lookahead < 0)
    lookahead = 0;
  ogg_stream_state os;
  if(ogg_stream_init(&os,(int)(random() & 0x7fffffff)) != 0){
    opus_encoder_destroy(enc);
    return false;
  }
  bool ok = true;
  int64_t packetno = 0;
  int const ratio = 48000 / samprate, frame = samprate / 50;
  uint16_t const preskip = (uint16_t)(lookahead * ratio);
  // OpusHead
  uint8_t head[19] = {'O','p','u','s','H','e','a','d',1,1,(uint8_t)(preskip & 0xff),(uint8_t)(preskip >> 8)};
  clip_le32(head + 12,(uint32_t)samprate);
  ogg_packet op = {.packet = head,.bytes = sizeof head,.b_o_s = 1,.packetno = packetno++};
  ok = ok && ogg_stream_packetin(&os,&op) == 0 && clip_pages(fp,&os,true);
  // OpusTags: the vendor, then the comments
  static char const vendor[] = "ka9q-radio tone-survey";
  size_t size = 8 + 4 + strlen(vendor) + 4;
  int ntags = 0;
  for(; tags != NULL && tags[ntags] != NULL; ntags++)
    size += 4 + strlen(tags[ntags]);
  uint8_t *t = malloc(size);
  if(t == NULL)
    ok = false;
  else {
    size_t at = 0;
    memcpy(t,"OpusTags",8); at = 8;
    clip_le32(t + at,(uint32_t)strlen(vendor)); at += 4;
    memcpy(t + at,vendor,strlen(vendor)); at += strlen(vendor);
    clip_le32(t + at,(uint32_t)ntags); at += 4;
    for(int k = 0; k < ntags; k++){
      clip_le32(t + at,(uint32_t)strlen(tags[k])); at += 4;
      memcpy(t + at,tags[k],strlen(tags[k])); at += strlen(tags[k]);
    }
    op = (ogg_packet){.packet = t,.bytes = (long)size,.packetno = packetno++};
    ok = ok && ogg_stream_packetin(&os,&op) == 0 && clip_pages(fp,&os,true);
    free(t);
  }
  // The audio, 20 ms frames, the last padded; its last page's granule the
  // true end (pre-skip and every sample), so players trim the padding
  int64_t const end = (int64_t)(lookahead + n) * ratio;
  int64_t granule = 0;
  opus_int16 *pcm = malloc(sizeof *pcm * (size_t)frame);
  if(pcm == NULL)
    ok = false;
  for(long i = 0; ok; i += frame){
    for(int k = 0; k < frame; k++)
      pcm[k] = i + k < n ? clip_s16(x[i + k]) : 0;
    uint8_t packet[1500];
    int const bytes = opus_encode(enc,pcm,frame,packet,sizeof packet);
    if(bytes < 0){
      ok = false;
      break;
    }
    granule += frame * ratio;
    bool const last = granule >= end;
    op = (ogg_packet){.packet = packet,.bytes = bytes,.e_o_s = last,.granulepos = last ? end : granule,
		      .packetno = packetno++};
    ok = ogg_stream_packetin(&os,&op) == 0 && clip_pages(fp,&os,last);
    if(last)
      break;
  }
  free(pcm);
  ogg_stream_clear(&os);
  opus_encoder_destroy(enc);
  return ok;
}

// A name safe for a file: '/' and control characters made '_'
static void clip_safe(char *out,size_t size,char const *in){
  size_t o = 0;
  for(; *in != '\0' && o + 1 < size; in++)
    out[o++] = (*in == '/' || (unsigned char)*in < ' ') ? '_' : *in;
  out[o] = '\0';
}

// How many samples a folder (its descriptor) holds: its .ogg and .wav
// files, regular ones only (not a directory or link of that name); -1 if it
// can't be listed (errno): not taken for none
static int clip_count_at(int folder_fd){
  int const fd = dup(folder_fd);
  DIR *d = fd >= 0 ? fdopendir(fd) : NULL;
  if(d == NULL){
    int const e = errno;
    if(fd >= 0)
      close(fd);
    errno = e;
    return -1;
  }
  int n = 0;
  struct dirent *e;
  errno = 0;
  while((e = readdir(d)) != NULL){
    size_t const l = strlen(e->d_name);
    if(e->d_name[0] == '.' || l <= 4 || (strcmp(e->d_name + l - 4,".ogg") != 0 && strcmp(e->d_name + l - 4,".wav") != 0))
      continue;
    struct stat st;
    if(fstatat(dirfd(d),e->d_name,&st,AT_SYMLINK_NOFOLLOW) != 0){
      int const err = errno;
      closedir(d);
      errno = err;
      return -1;
    }
    if(S_ISREG(st.st_mode))
      n++;
    errno = 0;
  }
  int const err = errno;
  closedir(d);
  if(err != 0){
    errno = err;
    return -1;
  }
  return n;
}
// The same, for a folder by name (not followed if it's a link): -1 if it
// can't be opened or listed
static inline int clip_count(char const *folder){
  int const fd = open(folder,O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC);
  if(fd < 0)
    return -1;
  int const n = clip_count_at(fd);
  int const e = errno;
  close(fd);
  errno = e;
  return n;
}

// How long to wait for a radio folder's lock that another writer holds,
// before giving that sample up (the writer's other samples go on)
#ifndef CLIP_LOCK_WAIT_MS
#define CLIP_LOCK_WAIT_MS 2000
#endif

// A transmission of radio id on freq (Hz) at when, its audio x (n samples
// at samprate), kept if its folder holds fewer than keep: 1 kept, 0 not
// (enough already), -1 failed (errno). tone: its tone or code, "" if none.
// The file kept (saved: its path; number: which of the radio's samples it
// is, 1 the first), when one is (either may be NULL). The radio's folder is
// opened once, a link there not followed, and the lock, the count, the
// temporary file and the publishing are all done in it, by its descriptor:
// nothing can redirect them elsewhere
static int clip_save_path(char const *dir,double freq,char const *id,float const *x,long n,int samprate,
			  int keep,bool ogg,char const *tone,time_t when,char *saved,size_t size,int *number){
  char name[96],folder[200];
  clip_safe(name,sizeof name,id);
  snprintf(folder,sizeof folder,"%.4f %s",freq * 1e-6,name);
  if(mkdir(dir,0755) != 0 && errno != EEXIST)
    return -1;
  int const root = open(dir,O_RDONLY | O_DIRECTORY | O_CLOEXEC);
  if(root < 0)
    return -1;
  if(mkdirat(root,folder,0755) != 0 && errno != EEXIST){
    int const e = errno;
    close(root);
    errno = e;
    return -1;
  }
  int const fd = openat(root,folder,O_RDONLY | O_DIRECTORY | O_NOFOLLOW | O_CLOEXEC); // (a link: refused, ELOOP)
  int e0 = errno;
  close(root);
  if(fd < 0){
    errno = e0 == ENOTDIR ? ELOOP : e0;
    return -1;
  }
  // The folder's lock: the count and the publishing, one writer at a time;
  // held elsewhere past CLIP_LOCK_WAIT_MS: this sample not kept (EBUSY)
  int const lock = openat(fd,".lock",O_RDWR | O_CREAT | O_NOFOLLOW | O_CLOEXEC,0644);
  if(lock < 0){
    e0 = errno;
    close(fd);
    errno = e0;
    return -1;
  }
  int waited = 0;
  while(flock(lock,LOCK_EX | LOCK_NB) != 0){
    if((errno != EWOULDBLOCK && errno != EINTR) || waited >= CLIP_LOCK_WAIT_MS){
      e0 = errno == EWOULDBLOCK ? EBUSY : errno;
      close(lock);
      close(fd);
      errno = e0;
      return -1;
    }
    usleep(20000);
    waited += 20;
  }
  int result = -1,err = 0;
  FILE *fp = NULL;
  char tmp[64] = "";
  char path[sizeof folder + 64] = "";
  int const have = clip_count_at(fd);
  if(have < 0){
    err = errno; // (not listed: how many there are is unknown, so none kept)
    goto done;
  }
  if(have >= keep){
    result = 0;
    goto done;
  }
  // A temporary file of a name of its own, created exclusively in the
  // folder: nothing there followed or truncated
  int tfd = -1;
  for(int k = 0; k < 100 && tfd < 0; k++){
    snprintf(tmp,sizeof tmp,".clip-%08lx%04x",(unsigned long)random(),k);
    tfd = openat(fd,tmp,O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC,0644);
    if(tfd < 0 && errno != EEXIST)
      break;
  }
  if(tfd < 0 || (fp = fdopen(tfd,"wb")) == NULL){
    err = errno;
    if(tfd >= 0){
      close(tfd);
      unlinkat(fd,tmp,0);
    }
    tmp[0] = '\0';
    goto done;
  }
  struct tm tm;
  gmtime_r(&when,&tm);
  char stamp[32],date[32];
  strftime(stamp,sizeof stamp,"%Y-%m-%dT%H%M%SZ",&tm);
  strftime(date,sizeof date,"%Y-%m-%dT%H:%M:%SZ",&tm);
  char t_radio[300],t_freq[64],t_date[64],t_tone[300],t_title[400];
  snprintf(t_radio,sizeof t_radio,"RADIO=%s",id);
  snprintf(t_freq,sizeof t_freq,"FREQUENCY=%.4f MHz",freq * 1e-6);
  snprintf(t_date,sizeof t_date,"DATE=%s",date);
  snprintf(t_tone,sizeof t_tone,"TONE=%s",tone);
  snprintf(t_title,sizeof t_title,"TITLE=%s on %.4f MHz, %s",id,freq * 1e-6,date);
  char const *tags[] = {t_title,t_radio,t_freq,t_date,tone[0] != '\0' ? t_tone : NULL,NULL};
  bool ok = ogg ? clip_ogg(fp,x,n,samprate,tags) : clip_wav(fp,x,n,samprate);
  ok = fflush(fp) == 0 && fsync(fileno(fp)) == 0 && ok;
  if(!ok)
    err = errno ? errno : EIO;
  if(fclose(fp) != 0 && ok){
    ok = false;
    err = errno;
  }
  fp = NULL;
  if(!ok)
    goto done;
  // Published under its name: linkat() never replaces a file (another
  // second's name if this one is taken)
  char file[64];
  for(int k = 1; k < 100; k++){
    if(k == 1)
      snprintf(file,sizeof file,"%s.%s",stamp,ogg ? "ogg" : "wav");
    else
      snprintf(file,sizeof file,"%s-%d.%s",stamp,k,ogg ? "ogg" : "wav");
    if(linkat(fd,tmp,fd,file,0) == 0){
      result = 1;
      snprintf(path,sizeof path,"%s/%s",folder,file);
      if(saved != NULL)
	snprintf(saved,size,"%s/%s",dir,path);
      if(number != NULL)
	*number = have + 1;
      break;
    }
    if(errno != EEXIST){
      err = errno;
      break;
    }
    err = EEXIST;
  }
 done:
  if(tmp[0] != '\0')
    unlinkat(fd,tmp,0);
  close(lock); // (the lock with it)
  close(fd);
  if(result < 0)
    errno = err ? err : EIO;
  return result;
}

static inline int clip_save(char const *dir,double freq,char const *id,float const *x,long n,int samprate,
			    int keep,bool ogg,char const *tone,time_t when){
  return clip_save_path(dir,freq,id,x,n,samprate,keep,ogg,tone,when,NULL,0,NULL);
}

#endif
