// same: NOAA Weather Radio (and EAS) alerts. Watches radiod's audio streams
// of weather radio channels (162.400-162.550 MHz) for SAME headers (47 CFR
// 11.31), logs each alert, records its message, and runs a command for
// the locations one wants told of.
//
//   same [options] group ...
//   eg: same -d ~/same -L 036029 -c ~/weather-alert.sh weather.local
//   same -i recording.wav        (a recording decoded, not a stream)
//
// Each alert (a header, all three bursts voted: see same-detect.h):
//  - a line on stdout, and a JSON line in the log (dir/alerts.jsonl), which
//    radio-mqtt publishes;
//  - an Ogg Opus recording (8 kHz) from just before the header to its end
//    of message (NNNN), or the longest an alert may be, named after the
//    event and frequency ("20261209T160012_RWT_162.550.ogg"), its tags the
//    header and its fields;
//  - the command, if the alert is for a location in the -L list (or there
//    is no list), and not a repeat: once on the header (no file yet:
//    warnings shouldn't wait for the message's end), and once the
//    recording is complete, the alert in its environment: SAME_STAGE
//    (header, recorded), SAME_TEXT, SAME_ORIGINATOR, SAME_EVENT,
//    SAME_EVENT_NAME, SAME_LOCATIONS (space separated), SAME_PURGE_MINUTES,
//    SAME_ISSUED (ISO 8601, UTC), SAME_SENDER, SAME_AGREED (yes: two bursts
//    the same, as 11.33 asks of a decoder; no: a majority or one alone),
//    SAME_BURSTS, SAME_REPEAT, SAME_FREQ, SAME_TIME, SAME_FILE.
// A header heard again (the same text, on any channel) while it's still in
// force is logged, marked a repeat: transmitters sharing a county, and
// warnings rebroadcast, are one alert.
// SPDX-License-Identifier: GPL-3.0-or-later
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <locale.h>
#include <math.h>
#include <netinet/in.h>
#include <ogg/ogg.h>
#include <opus/opus.h>
#include <samplerate.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <sysexits.h>
#include <time.h>
#include <unistd.h>

#include "misc.h"
#include "multicast.h"
#include "radio.h"
#include "rtp.h"
#include "status.h"
#include "same-detect.h"

#define SAMPRATE 8000           // the decoder's and the recordings' rate
#define HOP 160                 // 20 ms
#define MAX_GROUPS 16
#define MAX_SESSIONS 16
// Audio kept, to start a recording before its header: the three bursts
// of the longest header (each 16 preamble bytes and 268 characters, 4.4 s,
// a second between) are 14.4 s; with a margin
#define PREROLL_SECONDS 16
#define MAX_RECENT 64           // alerts remembered, to tell repeats

int Verbose;
char const *App_path;

static char const *Dir = "same";
static char const *Log_path;           // default Dir/alerts.jsonl
static char const *Command;
static char const *Locations;          // comma separated PSSCCC codes the command is for, or none: all
static double Max_seconds = 300;       // a recording's longest (an alert's message is at most 2 minutes)
static double Quiet_seconds = 10;      // or its end, the channel quiet so long (weather radio rarely is)
static bool Ogg = true;                // record Ogg Opus, not WAV
static char const *Input;              // a recording decoded, not streams
static time_t Input_start;             // its audio's time, at its start

struct session {
  bool inuse;
  struct sockaddr_storage sender;
  uint32_t ssrc;
  double freq;                         // Hz, from status (0 until known)
  int pt;
  enum encoding encoding;
  int samprate,channels;
  OpusDecoder *opus;
  SRC_STATE *src;                      // PCM to 8 kHz
  struct same_detect det;
  float ring[PREROLL_SECONDS * SAMPRATE];
  uint64_t written;                    // samples into the ring in all
  double last_packet;                  // monotonic seconds, the last audio packet
  bool rtp_init;
  uint16_t next_seq;
  uint32_t next_ts;
  int rejected;
  uint16_t rejected_seq;
  uint32_t rejected_ts;
  bool quiet;                          // the decoder has been told the transmission ended
  // an alert being recorded
  FILE *rec;
  OpusEncoder *enc;
  ogg_stream_state os;
  int16_t frame[SAMPRATE / 50];
  int frame_fill;
  int64_t granule;
  int64_t packetno;
  int preskip;
  char const *failed;
  char path[512];
  uint64_t rec_samples;
  double last_audio;                   // monotonic seconds, the last time it wasn't quiet
  uint64_t last_audio_at;              // and the audio's sample then (decoding a recording: its clock)
  struct same_message msg;             // its header
  char when[32];                       // when it was heard
  bool tell;                           // the command's, when the recording is done
  bool repeat;
  bool expired;                        // heard after its purge time
  time_t until;                        // in force until (Unix seconds)
  time_t heard;                        // when its header was decoded (Unix seconds: the log's "time" is local, and repeats at DST's end)
  char at[32];                         // where, then (status may name the frequency, or retune, before its recording ends)
  char id[96];                         // its ID, made then, the recording's line the same
};
static struct session Sessions[MAX_SESSIONS];

#define MAX_INFO 512
struct stream_info {
  bool inuse;
  struct sockaddr_storage sender;
  uint32_t ssrc;
  double freq;
  int pt;
  enum encoding encoding;
  int samprate,channels;
  double seen;
};
static struct stream_info Info[MAX_INFO];

// Alerts heard, until they expire: a header again is a repeat
static struct {
  char text[SAME_MAXLEN + 1];
  time_t until;
} Recent[MAX_RECENT];

static double monotonic(void){
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC,&ts);
  return ts.tv_sec + ts.tv_nsec * 1e-9;
}

// What time it is in the audio: the clock's, or, decoding a recording, its
// start and how far in
static time_t audio_time(struct session const *sp){
  return Input != NULL ? Input_start + (time_t)(sp->written / SAMPRATE) : time(NULL);
}

static void where(struct session const *sp,char *out,size_t size,bool file){
  if(sp->freq > 0)
    snprintf(out,size,file ? "%.3f" : "%.4f",sp->freq * 1e-6);
  else if(Input != NULL)
    snprintf(out,size,"file");
  else
    snprintf(out,size,"ssrc%u",sp->ssrc);
}

// Whether an alert's location covers a wanted one (both PSSCCC): 000000
// the whole country; a county 000 the whole state; a part 0 the whole
// county. A wanted part 0: any part of the county
static bool covers(char const *alert,char const *want){
  if(strcmp(alert,"000000") == 0)
    return true;
  if(strncmp(alert + 1,want + 1,2) != 0)
    return false; // another state
  if(strcmp(alert + 3,"000") != 0 && strncmp(alert + 3,want + 3,3) != 0)
    return false;
  return alert[0] == '0' || want[0] == '0' || alert[0] == want[0];
}

// Whether an alert is wanted: any of its locations one of -L's (or no
// list: all). The command runs only for those

static bool wanted(struct same_message const *m){
  // (whether or not there's a command: the log's "wanted" is what Home
  // Assistant, through radio-mqtt, notifies on)
  if(Locations == NULL)
    return true;
  char list[1024];
  snprintf(list,sizeof list,"%s",Locations);
  char *save = NULL;
  for(char *w = strtok_r(list,", ",&save); w != NULL; w = strtok_r(NULL,", ",&save))
    for(int i = 0; i < m->nlocations; i++)
      if(strlen(w) == 6 && covers(m->locations[i],w))
	return true;
  return false;
}

// When it was issued (JJJHHMM, UTC, no year: the year it was heard, or the
// one before if that day is still to come)
static time_t issued_time(struct same_message const *m,time_t heard){
  struct tm tm;
  gmtime_r(&heard,&tm);
  int year = tm.tm_year + 1900;
  if(m->issued_day > tm.tm_yday + 1 + 1) // (a day's grace: clocks)
    year--;
  struct tm t = {.tm_year = year - 1900,.tm_mon = 0,.tm_mday = m->issued_day,.tm_hour = m->issued_hour,.tm_min = m->issued_minute};
  return timegm(&t); // (mday past the month's end normalized: the day of the year)
}
// The same, ISO 8601
static void issued(struct same_message const *m,time_t heard,char *out,size_t size){
  time_t const when = issued_time(m,heard);
  struct tm t;
  gmtime_r(&when,&t);
  strftime(out,size,"%Y-%m-%dT%H:%M:00Z",&t);
}

static void locations(struct same_message const *m,char *out,size_t size,char const *sep){
  out[0] = '\0';
  for(int i = 0; i < m->nlocations; i++){
    if(i > 0)
      strlcat(out,sep,size);
    strlcat(out,m->locations[i],size);
  }
}

// A JSON string's characters (a header's are all printable ASCII; quotes
// and backslashes escaped anyway)
static void json_string(FILE *fp,char const *s){
  fputc('"',fp);
  for(; *s != '\0'; s++){
    if(*s == '"' || *s == '\\')
      fputc('\\',fp);
    if((unsigned char)*s >= 0x20)
      fputc(*s,fp);
  }
  fputc('"',fp);
}

// --- Recording (Ogg Opus, or WAV) ---

static void record_failed(struct session *sp,char const *why){
  if(sp->failed == NULL)
    sp->failed = why;
}
static void ogg_pages(struct session *sp,bool flush){
  ogg_page og;
  while(flush ? ogg_stream_flush(&sp->os,&og) : ogg_stream_pageout(&sp->os,&og)){
    if(fwrite(og.header,1,og.header_len,sp->rec) != (size_t)og.header_len
       || fwrite(og.body,1,og.body_len,sp->rec) != (size_t)og.body_len)
      record_failed(sp,"write failed");
  }
}
static void ogg_packet_in(struct session *sp,uint8_t *data,long bytes,bool bos,bool eos,int64_t granule){
  ogg_packet op = {.packet = data,.bytes = bytes,.b_o_s = bos,.e_o_s = eos,.granulepos = granule,.packetno = sp->packetno++};
  if(ogg_stream_packetin(&sp->os,&op) != 0)
    record_failed(sp,"Ogg packet failed");
}
// A tag ("NAME=value") into an OpusTags packet being built
static void tag(uint8_t *tags,size_t *len,size_t size,uint32_t *count,char const *name,char const *value){
  char t[600];
  int const n = snprintf(t,sizeof t,"%s=%s",name,value);
  if(n < 0 || (size_t)n >= sizeof t || *len + 4 + (size_t)n > size)
    return;
  uint32_t const l = (uint32_t)n;
  uint8_t *p = tags + *len;
  p[0] = l & 0xff; p[1] = (l >> 8) & 0xff; p[2] = (l >> 16) & 0xff; p[3] = l >> 24;
  memcpy(p + 4,t,l);
  *len += 4 + l;
  (*count)++;
}
static bool ogg_begin(struct session *sp){
  int error;
  sp->enc = opus_encoder_create(SAMPRATE,1,OPUS_APPLICATION_VOIP,&error);
  if(sp->enc == NULL)
    return false;
  opus_encoder_ctl(sp->enc,OPUS_SET_BITRATE(16000));
  opus_int32 lookahead = 0;
  if(opus_encoder_ctl(sp->enc,OPUS_GET_LOOKAHEAD(&lookahead)) != OPUS_OK || lookahead < 0)
    lookahead = 0;
  if(ogg_stream_init(&sp->os,(int)(random() & 0x7fffffff)) != 0){
    opus_encoder_destroy(sp->enc);
    sp->enc = NULL;
    return false;
  }
  sp->frame_fill = 0;
  sp->packetno = 0;
  sp->preskip = lookahead;
  sp->granule = 0;
  uint16_t const preskip = (uint16_t)(lookahead * (48000 / SAMPRATE));
  uint8_t head[19] = {'O','p','u','s','H','e','a','d',1,1,(uint8_t)(preskip & 0xff),(uint8_t)(preskip >> 8),
		      SAMPRATE & 0xff,(SAMPRATE >> 8) & 0xff,0,0,0,0,0};
  ogg_packet_in(sp,head,sizeof head,true,false,0);
  ogg_pages(sp,true);
  // OpusTags (RFC 7845 5.2): the vendor, then the alert
  static char const vendor[] = "ka9q-radio same";
  uint8_t tags[2048];
  size_t len = 0;
  memcpy(tags,"OpusTags",8);
  uint32_t const vl = sizeof vendor - 1;
  tags[8] = vl & 0xff; tags[9] = (vl >> 8) & 0xff; tags[10] = 0; tags[11] = 0;
  memcpy(tags + 12,vendor,vl);
  len = 12 + vl;
  size_t const count_at = len;
  len += 4;
  uint32_t count = 0;
  struct same_message const *m = &sp->msg;
  char const *name = same_event_name(m->event);
  char title[128],freq[32],locs[256],iss[32],purge[16];
  snprintf(title,sizeof title,"%s",name != NULL ? name : m->event);
  snprintf(freq,sizeof freq,"%s",sp->at); // (the header's: as its log lines, whatever status says meanwhile)
  locations(m,locs,sizeof locs," ");
  issued(m,audio_time(sp),iss,sizeof iss);
  snprintf(purge,sizeof purge,"%d",m->purge_minutes);
  tag(tags,&len,sizeof tags,&count,"TITLE",title);
  tag(tags,&len,sizeof tags,&count,"DATE",sp->when);
  tag(tags,&len,sizeof tags,&count,"SAME",m->text);
  tag(tags,&len,sizeof tags,&count,"SAME_ORIGINATOR",m->originator);
  tag(tags,&len,sizeof tags,&count,"SAME_EVENT",m->event);
  tag(tags,&len,sizeof tags,&count,"SAME_LOCATIONS",locs);
  tag(tags,&len,sizeof tags,&count,"SAME_PURGE_MINUTES",purge);
  tag(tags,&len,sizeof tags,&count,"SAME_ISSUED",iss);
  tag(tags,&len,sizeof tags,&count,"SAME_SENDER",m->sender);
  tag(tags,&len,sizeof tags,&count,"SAME_AGREED",m->agreed ? "yes" : "no");
  tag(tags,&len,sizeof tags,&count,"FREQUENCY",freq);
  tags[count_at] = count & 0xff; tags[count_at + 1] = (count >> 8) & 0xff;
  tags[count_at + 2] = (count >> 16) & 0xff; tags[count_at + 3] = count >> 24;
  ogg_packet_in(sp,tags,(long)len,false,false,0);
  ogg_pages(sp,true);
  if(sp->failed != NULL){
    opus_encoder_destroy(sp->enc);
    sp->enc = NULL;
    ogg_stream_clear(&sp->os);
    return false;
  }
  return true;
}
static void ogg_frame(struct session *sp,bool eos,int64_t granule,bool hold){
  uint8_t packet[1500];
  int const n = opus_encode(sp->enc,sp->frame,SAMPRATE / 50,packet,sizeof packet);
  sp->frame_fill = 0;
  if(n < 0){
    record_failed(sp,"Opus encoding failed");
    return;
  }
  sp->granule += 48000 / 50;
  ogg_packet_in(sp,packet,n,false,eos,granule >= 0 ? granule : sp->granule);
  if(!hold)
    ogg_pages(sp,false);
}
// The end: the lookahead flushed out, the last granule the audio's true
// end (RFC 7845 4.4)
static void ogg_end(struct session *sp){
  int const frame = SAMPRATE / 50,ratio = 48000 / SAMPRATE;
  int64_t const end = (int64_t)(sp->preskip + sp->rec_samples) * ratio;
  ogg_pages(sp,true);
  for(;;){
    while(sp->frame_fill < frame)
      sp->frame[sp->frame_fill++] = 0;
    bool const last = sp->granule + frame * ratio >= end;
    ogg_frame(sp,last,last ? end : -1,true);
    if(last || sp->failed != NULL)
      break;
  }
  ogg_pages(sp,true);
  opus_encoder_destroy(sp->enc);
  sp->enc = NULL;
  ogg_stream_clear(&sp->os);
}
static void wav_header(FILE *fp,uint32_t samples){
  uint32_t const data = samples * 2,rate = SAMPRATE,byterate = SAMPRATE * 2;
  uint32_t const riff = 36 + data,fmt = 16;
  uint16_t const pcm = 1,channels = 1,align = 2,bits = 16;
  fseek(fp,0,SEEK_SET);
  fwrite("RIFF",1,4,fp); fwrite(&riff,4,1,fp); fwrite("WAVE",1,4,fp);
  fwrite("fmt ",1,4,fp); fwrite(&fmt,4,1,fp); fwrite(&pcm,2,1,fp); fwrite(&channels,2,1,fp);
  fwrite(&rate,4,1,fp); fwrite(&byterate,4,1,fp); fwrite(&align,2,1,fp); fwrite(&bits,2,1,fp);
  fwrite("data",1,4,fp); fwrite(&data,4,1,fp);
  fseek(fp,0,SEEK_END);
}
static void rec_write(struct session *sp,float const *x,int n){
  for(int i = 0; i < n; i++){
    float v = x[i] * 32767;
    v = v > 32767 ? 32767 : v < -32768 ? -32768 : v;
    int16_t const s = (int16_t)lrintf(v);
    if(Ogg){
      sp->frame[sp->frame_fill++] = s;
      if(sp->frame_fill == SAMPRATE / 50)
	ogg_frame(sp,false,-1,false);
    } else if(fwrite(&s,2,1,sp->rec) != 1)
      record_failed(sp,"write failed");
  }
  sp->rec_samples += n;
}

// --- Alerts ---

// The command, with the alert in its environment
static void run_command(struct session const *sp,char const *stage,char const *file,char const *failed){
  pid_t const pid = fork();
  if(pid != 0){
    if(pid < 0)
      fprintf(stderr,"fork: %s\n",strerror(errno));
    return;
  }
  struct same_message const *m = &sp->msg;
  char freq[32],locs[256],iss[32],num[16];
  snprintf(freq,sizeof freq,"%s",sp->at); // (the header's: as its log lines, whatever status says meanwhile)
  locations(m,locs,sizeof locs," ");
  issued(m,audio_time(sp),iss,sizeof iss);
  char const *name = same_event_name(m->event);
  setenv("SAME_STAGE",stage,1);
  setenv("SAME_TEXT",m->text,1);
  setenv("SAME_ORIGINATOR",m->originator,1);
  setenv("SAME_EVENT",m->event,1);
  setenv("SAME_EVENT_NAME",name != NULL ? name : m->event,1);
  setenv("SAME_LOCATIONS",locs,1);
  snprintf(num,sizeof num,"%d",m->purge_minutes);
  setenv("SAME_PURGE_MINUTES",num,1);
  setenv("SAME_ISSUED",iss,1);
  setenv("SAME_SENDER",m->sender,1);
  setenv("SAME_AGREED",m->agreed ? "yes" : "no",1);
  snprintf(num,sizeof num,"%d",m->bursts);
  setenv("SAME_BURSTS",num,1);
  setenv("SAME_REPEAT",sp->repeat ? "yes" : "no",1);
  setenv("SAME_FREQ",freq,1);
  setenv("SAME_TIME",sp->when,1);
  setenv("SAME_FILE",file,1);
  if(failed != NULL)
    setenv("SAME_ERROR",failed,1);
  execl("/bin/sh","sh","-c",Command,(char *)NULL);
  _exit(127);
}

static void log_json(struct session const *sp,char const *type,char const *file,char const *failed){
  char path[600];
  if(Log_path != NULL)
    snprintf(path,sizeof path,"%s",Log_path);
  else
    snprintf(path,sizeof path,"%s/alerts.jsonl",Dir);
  FILE *fp = fopen(path,"a");
  if(fp == NULL){
    fprintf(stderr,"%s: %s\n",path,strerror(errno));
    return;
  }
  struct same_message const *m = &sp->msg;
  char iss[32];
  char const *freq = sp->at; // (the header's: the recording's line the same)
  fprintf(fp,"{\"type\":");
  json_string(fp,type);
  fprintf(fp,",\"time\":");
  json_string(fp,sp->when);
  fprintf(fp,",\"frequency\":");
  json_string(fp,freq);
  if(m->kind == SAME_HEADER){
    fprintf(fp,",\"heard\":%lld,\"id\":",(long long)sp->heard);
    json_string(fp,sp->id);
  }
  if(m->kind == SAME_HEADER){
    char const *name = same_event_name(m->event);
    issued(m,audio_time(sp),iss,sizeof iss);
    fprintf(fp,",\"text\":");
    json_string(fp,m->text);
    fprintf(fp,",\"originator\":");
    json_string(fp,m->originator);
    fprintf(fp,",\"event\":");
    json_string(fp,m->event);
    fprintf(fp,",\"event_name\":");
    json_string(fp,name != NULL ? name : m->event);
    fprintf(fp,",\"locations\":[");
    for(int i = 0; i < m->nlocations; i++){
      if(i > 0)
	fputc(',',fp);
      json_string(fp,m->locations[i]);
    }
    fprintf(fp,"],\"purge_minutes\":%d,\"until\":%lld,\"issued\":",m->purge_minutes,
	    (long long)sp->until);
    json_string(fp,iss);
    fprintf(fp,",\"sender\":");
    json_string(fp,m->sender);
    fprintf(fp,",\"agreed\":%s,\"bursts\":%d,\"repeat\":%s,\"expired\":%s,\"wanted\":%s",m->agreed ? "true" : "false",m->bursts,
	    sp->repeat ? "true" : "false",sp->expired ? "true" : "false",wanted(m) ? "true" : "false");
  }
  if(file != NULL){
    fprintf(fp,",\"file\":");
    json_string(fp,file);
    fprintf(fp,",\"seconds\":%.1f",(double)sp->rec_samples / SAMPRATE);
  }
  if(failed != NULL){
    fprintf(fp,",\"error\":");
    json_string(fp,failed);
  }
  fprintf(fp,"}\n");
  fclose(fp);
}

// The recording complete: closed, logged, and the command told
static void finish_recording(struct session *sp,char const *why){
  if(sp->rec == NULL)
    return;
  if(Ogg)
    ogg_end(sp);
  else
    wav_header(sp->rec,(uint32_t)sp->rec_samples);
  if(fflush(sp->rec) != 0 || ferror(sp->rec))
    record_failed(sp,"write failed");
  if(fclose(sp->rec) != 0)
    record_failed(sp,"close failed");
  sp->rec = NULL;
  char const *failed = sp->failed;
  sp->failed = NULL;
  if(failed != NULL)
    printf("%s  recording %s incomplete: %s\n",sp->when,sp->path,failed);
  else
    printf("%s  recorded %s (%.0f s, %s)\n",sp->when,sp->path,(double)sp->rec_samples / SAMPRATE,why);
  fflush(stdout);
  log_json(sp,"recorded",sp->path,failed);
  if(sp->tell)
    run_command(sp,"recorded",failed == NULL ? sp->path : "",failed);
}

static void safe_name(char *out,size_t size,char const *in){
  size_t o = 0;
  for(; *in != '\0' && o + 1 < size; in++)
    out[o++] = (isalnum((unsigned char)*in) || *in == '-' || *in == '.') ? *in : '_';
  out[o] = '\0';
}

// Until when a header is in force: its issue time and its purge time (a
// few minutes' grace: clocks). A recording decoded (-i) is of the past:
// from when it's heard in it, as if then issued
static time_t in_force_until(struct same_message const *m,time_t heard){
  if(Input != NULL)
    return heard + m->purge_minutes * 60;
  return issued_time(m,heard) + m->purge_minutes * 60 + 5 * 60;
}

// Whether a header was heard already while in force (a repeat); if not,
// it's remembered until it expires
static bool repeat(struct same_message const *m,time_t now){
  int oldest = 0;
  for(int i = 0; i < MAX_RECENT; i++){
    if(Recent[i].until >= now && strcmp(Recent[i].text,m->text) == 0)
      return true;
    if(Recent[i].until < Recent[oldest].until)
      oldest = i;
  }
  snprintf(Recent[oldest].text,sizeof Recent[oldest].text,"%s",m->text);
  Recent[oldest].until = in_force_until(m,now);
  return false;
}

// A header: logged, recorded (a recording going on ends: another alert)
static void header(struct session *sp,struct same_message const *m){
  finish_recording(sp,"another alert");
  sp->msg = *m;
  // (the sender's field is padded with spaces to eight: as a name, not)
  for(size_t k = strlen(sp->msg.sender); k > 0 && sp->msg.sender[k - 1] == ' '; k--)
    sp->msg.sender[k - 1] = '\0';
  time_t const now = audio_time(sp);
  struct tm tm;
  localtime_r(&now,&tm);
  char stamp[32];
  strftime(sp->when,sizeof sp->when,"%Y-%m-%d %H:%M:%S",&tm);
  strftime(stamp,sizeof stamp,"%Y%m%dT%H%M%S",&tm);
  sp->heard = now;
  // Where and its ID, fixed now (the recording's line the same, whatever
  // status says meanwhile): when its header was decoded (Unix seconds),
  // where and what (one channel decodes one header a second at most)
  where(sp,sp->at,sizeof sp->at,false);
  snprintf(sp->id,sizeof sp->id,"%lld-%s-%s",(long long)sp->heard,sp->at,m->event);
  sp->until = in_force_until(m,now);
  sp->expired = now > sp->until; // (heard after its time: logged and recorded, nobody told)
  sp->repeat = !sp->expired && repeat(m,now);
  sp->tell = Command != NULL && !sp->repeat && !sp->expired && wanted(m);
  m = &sp->msg;
  char at[32],locs[256],iss[32];
  where(sp,at,sizeof at,false);
  locations(m,locs,sizeof locs,",");
  issued(m,now,iss,sizeof iss);
  char const *name = same_event_name(m->event);
  printf("%s  %s  %s %s  %s  +%02d%02d  issued %s  %s  [%s, %d burst%s%s]\n",sp->when,at,m->event,
	 name != NULL ? name : "",locs,m->purge_minutes / 60,m->purge_minutes % 60,iss,m->sender,
	 m->agreed ? "agreed" : m->bursts > 1 ? "majority" : "one alone",m->bursts,m->bursts == 1 ? "" : "s",
	 sp->repeat ? ", repeat" : sp->expired ? ", expired" : "");
  fflush(stdout);
  log_json(sp,"alert",NULL,NULL);
  if(sp->tell)
    run_command(sp,"header","",NULL);
  // The recording: made exclusively (another channel's alert in the same
  // second, the same event, mustn't overwrite it)
  char event[8],at_file[32];
  safe_name(event,sizeof event,m->event);
  where(sp,at_file,sizeof at_file,true);
  int fd = -1;
  for(int k = 1; k < 100 && fd < 0; k++){
    if(k == 1)
      snprintf(sp->path,sizeof sp->path,"%s/%s_%s_%s.%s",Dir,stamp,event,at_file,Ogg ? "ogg" : "wav");
    else
      snprintf(sp->path,sizeof sp->path,"%s/%s_%s_%s-%d.%s",Dir,stamp,event,at_file,k,Ogg ? "ogg" : "wav");
    fd = open(sp->path,O_RDWR | O_CREAT | O_EXCL,0644);
    if(fd < 0 && errno != EEXIST)
      break;
  }
  char const *failed = NULL;
  sp->rec = fd >= 0 ? fdopen(fd,"w+") : NULL;
  sp->failed = NULL;
  if(sp->rec == NULL){
    fprintf(stderr,"%s: %s\n",sp->path,strerror(errno));
    failed = "can't create the recording";
    if(fd >= 0)
      close(fd);
  } else if(Ogg && !ogg_begin(sp)){
    failed = "can't start the Opus encoder";
    fclose(sp->rec);
    sp->rec = NULL;
  } else if(!Ogg)
    wav_header(sp->rec,0);
  if(failed != NULL){
    if(fd >= 0)
      unlink(sp->path);
    printf("%s  recording %s failed: %s\n",sp->when,sp->path,failed);
    fflush(stdout);
    log_json(sp,"recorded",NULL,failed);
    if(sp->tell)
      run_command(sp,"recorded","",failed);
    return;
  }
  sp->rec_samples = 0;
  sp->last_audio = monotonic();
  sp->last_audio_at = sp->written;
  // From the ring: the header's bursts, as far back as it reaches
  uint64_t const ring = sizeof sp->ring / sizeof sp->ring[0];
  uint64_t const from = sp->written > ring ? sp->written - ring : 0;
  for(uint64_t i = from; i < sp->written; i++)
    rec_write(sp,&sp->ring[i % ring],1);
}

// An end of message: the recording ends
static void eom(struct session *sp,struct same_message const *m){
  char at[32];
  where(sp,at,sizeof at,false);
  time_t const now = audio_time(sp);
  struct tm tm;
  localtime_r(&now,&tm);
  char when[32];
  strftime(when,sizeof when,"%Y-%m-%d %H:%M:%S",&tm);
  printf("%s  %s  end of message [%s, %d burst%s]\n",when,at,m->agreed ? "agreed" : m->bursts > 1 ? "majority" : "one alone",
	 m->bursts,m->bursts == 1 ? "" : "s");
  fflush(stdout);
  finish_recording(sp,"end of message");
}

static void messages(struct session *sp){
  struct same_message m;
  while(same_take(&sp->det,&m)){
    if(m.kind == SAME_HEADER)
      header(sp,&m);
    else if(m.kind == SAME_EOM)
      eom(sp,&m);
  }
}

// 8 kHz audio of a session, sample by sample: to the ring, the decoder
// and any recording; what the decoder makes handled at once (a header
// starts the recording there, from the ring; an end of message ends it)
static void audio(struct session *sp,float const *x,int n){
  uint64_t const ring = sizeof sp->ring / sizeof sp->ring[0];
  sp->quiet = false;
  double energy = 0;
  for(int i = 0; i < n; i++){
    sp->ring[sp->written++ % ring] = x[i];
    energy += (double)x[i] * x[i];
    same_sample(&sp->det,x[i]);
    if(sp->rec != NULL)
      rec_write(sp,&x[i],1);
    if(sp->det.qcount > 0)
      messages(sp); // (a header's recording begins with the ring, this sample in it)
  }
  if(sp->rec != NULL && n > 0 && energy / n > 1e-6){
    sp->last_audio = monotonic();
    sp->last_audio_at = sp->written;
  }
  if(sp->rec != NULL && (double)sp->rec_samples / SAMPRATE > Max_seconds)
    finish_recording(sp,"the longest");
  // A recording decoded: quiet by its own clock (streams: by the wall's, in main)
  if(Input != NULL && sp->rec != NULL && (double)(sp->written - sp->last_audio_at) / SAMPRATE > Quiet_seconds)
    finish_recording(sp,"the channel quiet");
}

// The stream has gone quiet (radiod sends nothing while squelched): a
// burst being read ends (silence to the decoder alone), and a message's
// bursts heard so far are combined
static void quiet(struct session *sp){
  if(sp->quiet)
    return;
  sp->quiet = true;
  static float const silence[HOP] = {0};
  for(int k = 0; k < SAMPRATE / HOP; k++) // (a second)
    for(int i = 0; i < HOP; i++)
      same_sample(&sp->det,silence[i]);
  same_flush(&sp->det);
  messages(sp);
  sp->rtp_init = false;
  sp->rejected = 0;
}

static void end_session(struct session *sp){
  finish_recording(sp,"stopped");
  if(sp->opus != NULL)
    opus_decoder_destroy(sp->opus);
  if(sp->src != NULL)
    src_delete(sp->src);
  memset(sp,0,sizeof *sp);
}

// --- Streams (as tones.c) ---

static double const Idle_seconds = 60;
static double const Rtp_gap = 0.3;
static double const Quiet_gap = 1.0;

static struct session *session(struct sockaddr_storage const *sender,uint32_t ssrc,bool create){
  struct session *free_one = NULL;
  for(int i = 0; i < MAX_SESSIONS; i++){
    struct session *sp = &Sessions[i];
    if(sp->inuse && sp->ssrc == ssrc && address_match(&sp->sender,sender))
      return sp;
    if(!sp->inuse && free_one == NULL)
      free_one = sp;
  }
  if(!create)
    return NULL;
  if(free_one == NULL){
    double const now = monotonic();
    struct session *oldest = NULL;
    for(int i = 0; i < MAX_SESSIONS; i++)
      if(Sessions[i].rec == NULL && (oldest == NULL || Sessions[i].last_packet < oldest->last_packet))
	oldest = &Sessions[i];
    if(oldest != NULL && now - oldest->last_packet > Idle_seconds){
      end_session(oldest);
      free_one = oldest;
    } else {
      static double warned;
      if(now - warned > 60){
	fprintf(stderr,"same: %d streams already, none idle: stream %u ignored\n",MAX_SESSIONS,ssrc);
	warned = now;
      }
      return NULL;
    }
  }
  memset(free_one,0,sizeof *free_one);
  free_one->inuse = true;
  free_one->sender = *sender;
  free_one->ssrc = ssrc;
  free_one->pt = -1;
  free_one->last_packet = monotonic();
  free_one->quiet = true;
  same_init(&free_one->det,SAMPRATE);
  return free_one;
}

static struct stream_info *info(struct sockaddr_storage const *sender,uint32_t ssrc,bool create){
  struct stream_info *oldest = NULL;
  for(int i = 0; i < MAX_INFO; i++){
    struct stream_info *ip = &Info[i];
    if(ip->inuse && ip->ssrc == ssrc && address_match(&ip->sender,sender))
      return ip;
    if(oldest == NULL || !ip->inuse || (oldest->inuse && ip->seen < oldest->seen))
      oldest = ip;
  }
  if(!create)
    return NULL;
  memset(oldest,0,sizeof *oldest);
  oldest->inuse = true;
  oldest->sender = *sender;
  oldest->ssrc = ssrc;
  oldest->pt = -1;
  return oldest;
}

static void status(uint8_t const *buffer,int length,struct sockaddr_storage const *sender){
  if(length < 2 || buffer[0] != STATUS)
    return;
  uint32_t const ssrc = get_ssrc(buffer + 1,length - 1);
  struct stream_info *ip = info(sender,ssrc,true);
  static chan_t chan;
  static struct frontend frontend;
  memset(&chan,0,sizeof chan);
  decode_radio_status(&frontend,&chan,buffer + 1,length - 1);
  if(chan.tune.freq > 0 && ip->freq == 0 && Verbose)
    fprintf(stderr,"stream %u: %.4f MHz, %s %d Hz\n",ssrc,chan.tune.freq * 1e-6,
	    encoding_string(chan.output.encoding),chan.output.samprate);
  ip->seen = monotonic();
  if(chan.tune.freq > 0)
    ip->freq = chan.tune.freq;
  if(chan.output.encoding != NO_ENCODING && chan.output.samprate > 0){
    ip->pt = chan.output.rtp.type & 0x7f;
    ip->encoding = chan.output.encoding;
    ip->samprate = chan.output.samprate;
    ip->channels = chan.output.channels > 0 ? chan.output.channels : 1;
  }
  struct session *sp = session(sender,ssrc,false);
  if(sp != NULL){
    sp->freq = ip->freq;
    sp->pt = ip->pt;
    sp->encoding = ip->encoding;
    sp->samprate = ip->samprate;
    sp->channels = ip->channels;
  }
}

static void expect(struct session *sp,struct rtp_header const *rtp,uint32_t ts_units){
  sp->next_seq = (uint16_t)(rtp->seq + 1);
  sp->next_ts = rtp->timestamp + ts_units;
  sp->rtp_init = true;
}

// PCM (any rate, the first channel) to 8 kHz, and on
static void pcm(struct session *sp,float const *in,int nin,int samprate){
  if(samprate == SAMPRATE){
    audio(sp,in,nin);
    return;
  }
  if(sp->src == NULL){
    int error;
    sp->src = src_new(SRC_SINC_FASTEST,1,&error);
    if(sp->src == NULL)
      return;
  }
  float out[8192];
  SRC_DATA d = {.data_in = in,.input_frames = nin,.data_out = out,.output_frames = (long)(sizeof out / sizeof out[0]),
		.src_ratio = (double)SAMPRATE / samprate,.end_of_input = 0};
  if(src_process(sp->src,&d) == 0 && d.output_frames_gen > 0)
    audio(sp,out,(int)d.output_frames_gen);
}

static void data(uint8_t *buffer,ssize_t size,struct sockaddr_storage const *sender){
  if(size <= RTP_MIN_SIZE || (buffer[0] >> 6) != 2)
    return;
  ssize_t header_len = RTP_MIN_SIZE + 4 * (buffer[0] & 0x0f);
  if(buffer[0] & 0x10){
    if(header_len + 4 > size)
      return;
    header_len += 4 + 4 * (ssize_t)(buffer[header_len + 2] << 8 | buffer[header_len + 3]);
  }
  if(header_len >= size)
    return;
  ssize_t payload = size - header_len;
  if(buffer[0] & 0x20){
    int const pad = buffer[size - 1];
    if(pad == 0 || pad > payload)
      return;
    payload -= pad;
  }
  if(payload <= 0)
    return;
  struct rtp_header rtp;
  uint8_t const *dp = ntoh_rtp(&rtp,buffer);
  size = payload;
  struct session *sp = session(sender,rtp.ssrc,true);
  if(sp == NULL)
    return;
  if(sp->pt < 0){
    struct stream_info const *ip = info(sender,rtp.ssrc,false);
    if(ip != NULL){
      sp->freq = ip->freq;
      sp->pt = ip->pt;
      sp->encoding = ip->encoding;
      sp->samprate = ip->samprate;
      sp->channels = ip->channels;
    }
  }
  double const now = monotonic();
  if(now - sp->last_packet > Quiet_gap)
    quiet(sp);
  sp->last_packet = now;
  enum encoding encoding = sp->pt == rtp.type ? sp->encoding : encoding_from_pt(rtp.type);
  int samprate = sp->pt == rtp.type ? sp->samprate : samprate_from_pt(rtp.type);
  int channels = sp->pt == rtp.type ? sp->channels : channels_from_pt(rtp.type);
  if(encoding == NO_ENCODING && rtp.type == Opus_pt){
    encoding = OPUS;
    samprate = 48000;
    channels = 1;
  }
  bool const opus = encoding == OPUS || encoding == OPUS_VOIP;
  int const clock = opus ? 48000 : samprate;
  // RTP continuity, as tones: late or repeated packets dropped (a sender
  // restarted is taken after 25 that follow one another); a short loss
  // filled with silence; a jump of more than Rtp_gap a new transmission
  if(sp->rtp_init && clock > 0){
    int16_t const seq_step = (int16_t)(rtp.seq - sp->next_seq);
    int32_t const ts_step = (int32_t)(rtp.timestamp - sp->next_ts);
    if(seq_step < 0 || ts_step < 0){
      if(sp->rejected > 0 && rtp.seq == sp->rejected_seq && rtp.timestamp == sp->rejected_ts)
	return;
      int16_t const seq_on = (int16_t)(rtp.seq - sp->rejected_seq);
      int32_t const ts_on = (int32_t)(rtp.timestamp - sp->rejected_ts);
      if(sp->rejected > 0 && seq_on >= 1 && seq_on <= 8 && ts_on > 0 && ts_on <= Rtp_gap * clock)
	sp->rejected++;
      else
	sp->rejected = 1;
      sp->rejected_seq = rtp.seq;
      sp->rejected_ts = rtp.timestamp;
      if(sp->rejected < 25)
	return;
      quiet(sp);
    } else
      sp->rejected = 0;
  }
  if(sp->rtp_init && clock > 0){
    int32_t const ts_step = (int32_t)(rtp.timestamp - sp->next_ts);
    double const missing = (double)ts_step / clock;
    if(missing > Rtp_gap)
      quiet(sp);
    else if(ts_step > 0){
      static float const silence[HOP] = {0};
      for(long left = lrint(missing * SAMPRATE); left > 0; left -= HOP)
	audio(sp,silence,left < HOP ? (int)left : HOP);
      if(sp->opus != NULL)
	opus_decoder_ctl(sp->opus,OPUS_RESET_STATE);
    }
  }
  if(opus){
    if(sp->opus == NULL){
      int error;
      sp->opus = opus_decoder_create(SAMPRATE,1,&error);
      if(sp->opus == NULL)
	return;
    }
    float out[2880];
    int const n = opus_decode_float(sp->opus,dp,(opus_int32)size,out,2880,0);
    if(n > 0){
      audio(sp,out,n);
      expect(sp,&rtp,(uint32_t)n * (48000 / SAMPRATE));
    } else
      expect(sp,&rtp,0);
    return;
  }
  if(samprate <= 0 || channels <= 0)
    return;
  int bytes;
  switch(encoding){
  case S16BE: case S16LE: bytes = 2; break;
  case F32LE: bytes = 4; break;
  default: return;
  }
  int const frames = (int)(size / (bytes * channels));
  float in[4096];
  int const nin = frames < 4096 ? frames : 4096;
  for(int i = 0; i < nin; i++){
    uint8_t const *p = dp + (size_t)i * bytes * channels;
    if(encoding == S16BE)
      in[i] = (int16_t)(p[0] << 8 | p[1]) * 0x1p-15f;
    else if(encoding == S16LE)
      in[i] = (int16_t)(p[1] << 8 | p[0]) * 0x1p-15f;
    else {
      float f;
      memcpy(&f,p,4);
      in[i] = f;
    }
  }
  expect(sp,&rtp,(uint32_t)frames);
  pcm(sp,in,nin,samprate);
}

// --- A recording decoded (-i): a WAV file, 16-bit or float, any rate ---

static uint32_t le32(uint8_t const *p){ return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
static uint16_t le16(uint8_t const *p){ return (uint16_t)(p[0] | p[1] << 8); }

static int decode_file(char const *path,double freq){
  FILE *fp = strcmp(path,"-") == 0 ? stdin : fopen(path,"rb");
  if(fp == NULL){
    fprintf(stderr,"%s: %s\n",path,strerror(errno));
    return EX_NOINPUT;
  }
  uint8_t h[12];
  if(fread(h,1,12,fp) != 12 || memcmp(h,"RIFF",4) != 0 || memcmp(h + 8,"WAVE",4) != 0){
    fprintf(stderr,"%s: not a WAV file\n",path);
    return EX_DATAERR;
  }
  int format = 0,channels = 0,rate = 0,bits = 0;
  uint32_t data_len = 0;
  for(;;){
    uint8_t c[8];
    if(fread(c,1,8,fp) != 8){
      fprintf(stderr,"%s: no audio\n",path);
      return EX_DATAERR;
    }
    uint32_t const len = le32(c + 4);
    if(memcmp(c,"fmt ",4) == 0){
      uint8_t f[40];
      if(len < 16 || len > sizeof f || fread(f,1,len,fp) != len){
	fprintf(stderr,"%s: bad format\n",path);
	return EX_DATAERR;
      }
      format = le16(f);
      channels = le16(f + 2);
      rate = (int)le32(f + 4);
      bits = le16(f + 14);
      if(format == 0xfffe && len >= 26)
	format = le16(f + 24); // (WAVE_FORMAT_EXTENSIBLE: the subformat's)
      if(len & 1)
	fgetc(fp);
    } else if(memcmp(c,"data",4) == 0){
      data_len = len;
      break;
    }
    else {
      for(uint32_t k = 0; k < len + (len & 1); k++)
	if(fgetc(fp) == EOF)
	  break;
    }
  }
  if(!((format == 1 && bits == 16) || (format == 3 && bits == 32)) || channels < 1 || channels > 8 || rate < 8000 || rate > 384000){
    fprintf(stderr,"%s: 16-bit PCM or 32-bit float WAV, 8 kHz or more, please\n",path);
    return EX_DATAERR;
  }
  struct sockaddr_storage none = {0};
  struct session *sp = session(&none,0,true);
  sp->freq = freq;
  int const frame = bits / 8 * channels;
  uint8_t buf[4096 * 8];
  float in[4096];
  size_t n;
  sp->quiet = false;
  // The data chunk's length bounds the audio (chunks after it aren't); 0 or
  // 0xffffffff, a stream's writer not knowing it, to the file's end
  bool const to_end = data_len == 0 || data_len == 0xffffffffu;
  uint64_t left = data_len / (uint32_t)frame;
  size_t const most = sizeof buf / (size_t)frame < 4096 ? sizeof buf / (size_t)frame : 4096;
  while((to_end || left > 0) && (n = fread(buf,(size_t)frame,to_end || left > most ? most : (size_t)left,fp)) > 0){
    left -= to_end ? 0 : n;
    for(size_t i = 0; i < n; i++){
      uint8_t const *p = buf + i * (size_t)frame;
      if(bits == 16)
	in[i] = (int16_t)le16(p) * 0x1p-15f;
      else {
	uint32_t const u = le32(p);
	float f;
	memcpy(&f,&u,4);
	in[i] = f;
      }
    }
    pcm(sp,in,(int)n,rate);
  }
  bool const truncated = !to_end && left > 0;
  if(truncated)
    fprintf(stderr,"%s: the audio ends early (%llu samples short of its length)\n",path,(unsigned long long)left);
  if(fp != stdin)
    fclose(fp);
  quiet(sp); // (what was still being read)
  end_session(sp);
  return truncated ? EX_DATAERR : EX_OK;
}

static volatile sig_atomic_t Stop;
static void stop(int s){ (void)s; Stop = 1; }

static struct option const Options[] = {
  {"dir",required_argument,NULL,'d'},
  {"log",required_argument,NULL,'l'},
  {"command",required_argument,NULL,'c'},
  {"locations",required_argument,NULL,'L'},
  {"max",required_argument,NULL,'m'},
  {"quiet",required_argument,NULL,'q'},
  {"format",required_argument,NULL,'F'},
  {"input",required_argument,NULL,'i'},
  {"frequency",required_argument,NULL,'f'},
  {"verbose",no_argument,NULL,'v'},
  {"version",no_argument,NULL,'V'},
  {NULL,0,NULL,0},
};

static void usage(void){
  fprintf(stderr,"Usage: %s [-d dir] [-l log.jsonl] [-c command] [-L PSSCCC,...] [-m max-s] [-q quiet-s] [-F ogg|wav] [-v] group ...\n"
	  "       %s [options] -i recording.wav [-f MHz]\n",App_path,App_path);
}

int main(int argc,char *argv[]){
  App_path = argv[0];
  setlocale(LC_ALL,"");
  setlocale(LC_NUMERIC,"C"); // (the log's numbers are JSON's: a decimal point, whatever the locale)
  double input_freq = 0;
  int c;
  while((c = getopt_long(argc,argv,"d:l:c:L:m:q:F:i:f:vV",Options,NULL)) != -1){
    switch(c){
    case 'd': Dir = optarg; break;
    case 'l': Log_path = optarg; break;
    case 'c': Command = optarg; break;
    case 'L': Locations = optarg; break;
    case 'm': Max_seconds = strtod(optarg,NULL); break;
    case 'q': Quiet_seconds = strtod(optarg,NULL); break;
    case 'F':
      if(strcasecmp(optarg,"ogg") == 0 || strcasecmp(optarg,"opus") == 0)
	Ogg = true;
      else if(strcasecmp(optarg,"wav") == 0)
	Ogg = false;
      else {
	fprintf(stderr,"--format ogg or wav\n");
	exit(EX_USAGE);
      }
      break;
    case 'i': Input = optarg; break;
    case 'f': input_freq = strtod(optarg,NULL) * 1e6; break;
    case 'v': Verbose++; break;
    case 'V': VERSION(); exit(EX_OK);
    default: usage(); exit(EX_USAGE);
    }
  }
  if(!(isfinite(Max_seconds) && Max_seconds >= 10 && Max_seconds <= 3600)
     || !(isfinite(Quiet_seconds) && Quiet_seconds > 0 && Quiet_seconds <= 600)){
    fprintf(stderr,"max 10-3600 s, quiet 0-600 s\n");
    exit(EX_USAGE);
  }
  if(Locations != NULL){
    char list[1024];
    snprintf(list,sizeof list,"%s",Locations);
    char *save = NULL;
    for(char *w = strtok_r(list,", ",&save); w != NULL; w = strtok_r(NULL,", ",&save))
      if(strlen(w) != 6 || strspn(w,"0123456789") != 6){
	fprintf(stderr,"--locations: %s isn't a PSSCCC code (six digits, eg 036029)\n",w);
	exit(EX_USAGE);
      }
  }
  if(Input == NULL && optind >= argc){
    usage();
    exit(EX_USAGE);
  }
  if(mkdir(Dir,0755) != 0 && errno != EEXIST){
    fprintf(stderr,"%s: %s\n",Dir,strerror(errno));
    exit(EX_CANTCREAT);
  }
  signal(SIGCHLD,SIG_IGN); // commands' exits reaped
  if(Input != NULL){
    Input_start = time(NULL);
    exit(decode_file(Input,input_freq));
  }
  int fds[2 * MAX_GROUPS];
  bool is_status[2 * MAX_GROUPS];
  int nfds = 0,maxfd = 0;
  for(int i = optind; i < argc && nfds + 2 <= 2 * MAX_GROUPS; i++){
    for(int s = 0; s < 2; s++){
      struct sockaddr_storage sock;
      char iface[1024] = {0};
      if(resolve_mcast(argv[i],&sock,s ? DEFAULT_STAT_PORT : DEFAULT_RTP_PORT,iface,sizeof iface,0) != 0){
	fprintf(stderr,"%s: can't resolve\n",argv[i]);
	break;
      }
      int const fd = listen_mcast(NULL,&sock,iface);
      if(fd < 0){
	fprintf(stderr,"%s: can't listen\n",argv[i]);
	continue;
      }
      fds[nfds] = fd;
      is_status[nfds++] = s;
      if(fd > maxfd)
	maxfd = fd;
    }
  }
  if(nfds == 0)
    exit(EX_UNAVAILABLE);
  signal(SIGINT,stop);
  signal(SIGTERM,stop);
  fprintf(stderr,"same: watching %d group%s; alerts in %s\n",nfds / 2,nfds / 2 == 1 ? "" : "s",Dir);
  uint8_t buffer[PKTSIZE];
  while(!Stop){
    fd_set set;
    FD_ZERO(&set);
    for(int i = 0; i < nfds; i++)
      FD_SET(fds[i],&set);
    struct timeval tv = {.tv_sec = 0,.tv_usec = 250000};
    int const r = select(maxfd + 1,&set,NULL,NULL,&tv);
    if(r < 0 && errno != EINTR)
      break;
    for(int i = 0; r > 0 && i < nfds; i++){
      if(!FD_ISSET(fds[i],&set))
	continue;
      struct sockaddr_storage sender;
      socklen_t len = sizeof sender;
      ssize_t const size = recvfrom(fds[i],buffer,sizeof buffer,0,(struct sockaddr *)&sender,&len);
      if(size <= 0)
	continue;
      if(is_status[i])
	status(buffer,(int)size,&sender);
      else
	data(buffer,size,&sender);
    }
    double const now = monotonic();
    for(int k = 0; k < MAX_SESSIONS; k++){
      struct session *sp = &Sessions[k];
      if(!sp->inuse)
	continue;
      if(now - sp->last_packet > Quiet_gap)
	quiet(sp);
      if(sp->rec != NULL && now - sp->last_audio > Quiet_seconds)
	finish_recording(sp,"the channel quiet");
    }
  }
  for(int k = 0; k < MAX_SESSIONS; k++)
    if(Sessions[k].inuse){
      quiet(&Sessions[k]);
      end_session(&Sessions[k]);
    }
  return 0;
}
