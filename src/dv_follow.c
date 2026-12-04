// Trunking (P25, NXDN Type-C, LTR, DMR Connect Plus): a control channel's
// grants steer further downconverters and voice decoders (P25 Phase 1 FDMA
// or Phase 2 TDMA, NXDN, DMR on a timeslot) on the same channel thread. Each is a lane: one call at a time, on
// a radiod channel of its own (the first lane on the control channel's).
// With voice-channels = 1 (the default) one radiod channel plays whichever
// permitted call is up; with more, that many calls at once: a new call goes
// to a free lane, and with every lane busy a higher priority call takes the
// lane of the lowest priority one. No two lanes follow the same talkgroup
// Copyright 2026 ka9q-radio contributors
// SPDX-License-Identifier: GPL-3.0-or-later
#define _GNU_SOURCE 1
#include <assert.h>
#include <complex.h>
#include <inttypes.h>
#include <math.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "misc.h"
#include "radio.h"
#include "nco.h"
#include "dv.h"
#include "dv_follow.h"

extern int Overlap; // fast convolution overlap factor (radio.c)

#define FOLLOW_GRANTS 16
#define FOLLOW_FRESH (DV_IQ_SAMPRATE_RADIOD * 3 / 2)   // grants or updates this recent are live calls
#define FOLLOW_HANG (DV_IQ_SAMPRATE_RADIOD * 2)        // no voice this long (and no end seen): the call is over
#define FOLLOW_LISTEN (DV_IQ_SAMPRATE_RADIOD * 3)      // give a new channel this long to produce voice
#define FOLLOW_LINGER (DV_IQ_SAMPRATE_RADIOD)          // after an end with such a grant unplaced: wait for voice this long
#define FOLLOW_CC_LOST (DV_IQ_SAMPRATE_RADIOD * 2)     // no good control message this long: the control channel is gone
#define FOLLOW_CC_SEARCH (DV_IQ_SAMPRATE_RADIOD * 5)   // gone this long: look for it on the site's other control channels
#define FOLLOW_CC_DWELL (DV_IQ_SAMPRATE_RADIOD * 2)    // give each this long to produce a control message
#define FOLLOW_CONTROLS 32
// A DMR Capacity Plus rest channel sends its status only now and then while
// the system is idle (a short key-up, silence between): its silences are
// waited out far longer before it's taken as gone, and each candidate given
// longer to speak
#define FOLLOW_CAPPLUS_SEARCH (DV_IQ_SAMPRATE_RADIOD * 90)
#define FOLLOW_CAPPLUS_DWELL (DV_IQ_SAMPRATE_RADIOD * 60)

struct follow_grant {
  bool valid;
  uint64_t freq;
  int slot;                  // TDMA slot, -1 for FDMA
  uint32_t group, source;
  bool unit;
  uint64_t seen;             // sample count of the last grant or update
  uint64_t granted;          // sample count of the last grant (not update): a new transmission
  uint32_t transmission;     // the control channel's number for its explicit grant, 0 if unseen
  // A transmission we followed and left: not rejoined while it's only re-announced
  bool left;
  uint32_t left_source;
  uint32_t left_transmission;
};

// A voice lane: its own downconverter and decoder, one call at a time
struct follow_lane {
  chan_t *chan;              // where it plays (lane 0: the control channel)
  dv_pcm_callback pcm;
  void *pcm_user;

  // Its downconverter, always run so it stays in step with the main one
  struct filter_out out;
  bool have_out;
  int bin_shift;
  uint64_t phase_adjust;
  uint64_t fine_phase;

  // The call being followed
  dv_decoder *voice;
  struct follow_grant cur;
  uint64_t started, last_voice, last_count;
  uint32_t pending;          // a later grant number for our own channel and talkgroup, not yet placed
  uint64_t pending_at;       // when it came
  bool lingering;            // stayed past an end to see whether that grant brings voice
  uint64_t voice_serial;     // the voice decoder's call_serial when we joined
  uint32_t last_group;       // talkgroup of the call last followed: the conversation
  uint64_t calls;            // calls followed
  bool settled;              // this block it lingered or moved to a reply: not preempted in it
};

struct dv_follow {
  chan_t *chan;              // the control channel
  struct follow_grant grants[FOLLOW_GRANTS];
  uint64_t now;              // samples processed
  struct follow_lane lanes[DV_FOLLOW_LANES];
  int nlanes;
  bool tdma_ready;           // the control channel has named the network (WACN): Phase 2 can be followed
  uint64_t cc_good;          // control messages decoded (CRC good), as last counted
  uint64_t cc_seen;          // when that count last rose
  bool cc_ever;              // it has risen at all
  uint16_t cc_nac;           // the control channel's NAC
  // Where the control channel has been or may be: p25-control-channels,
  // the secondaries the site broadcasts, and wherever it has been received
  uint64_t controls[FOLLOW_CONTROLS];
  int ncontrols;
  bool searching;            // the control channel went: trying the others in turn
  uint64_t tried_at;         // when the current one was tuned
  bool capplus;              // a Capacity Plus site (capacity-plus, or its rest channel named): quiet between statuses
  int rest_noted;            // the rest channel (LCN) last logged as not moved to, 0 if none
  uint64_t rest_move;        // a rest channel to move to once this block is counted (Hz), 0 if none
  unsigned rest_move_lcn;
};

static bool is_nxdn(chan_t const *chan){
  return chan->demod_type == NXDN_DEMOD;
}
static bool is_ltr(chan_t const *chan){
  return chan->demod_type == LTR_DEMOD;
}
static bool is_dmr(chan_t const *chan){
  return chan->demod_type == DMR_DEMOD;
}
static char const *system_name(chan_t const *chan){
  return is_nxdn(chan) ? "NXDN" : is_ltr(chan) ? "LTR" : is_dmr(chan) ? "DMR" : "P25";
}

static void add_control(struct dv_follow *f, uint64_t hz){
  if(hz == 0)
    return;
  for(int i = 0; i < f->ncontrols; i++)
    if(f->controls[i] == hz)
      return;
  if(f->ncontrols < FOLLOW_CONTROLS)
    f->controls[f->ncontrols++] = hz;
}

// Whether the front end, as it is tuned now, covers hz for this channel
// (it's never moved for a follower: other channels depend on where it is)
static bool covered(chan_t const *chan,uint64_t hz){
  pthread_mutex_lock(&Frontend.status_mutex);
  double const lo = Frontend.frequency + Frontend.min_IF - chan->filter.min_IF;
  double const hi = Frontend.frequency + Frontend.max_IF - chan->filter.max_IF;
  pthread_mutex_unlock(&Frontend.status_mutex);
  return (double)hz >= lo && (double)hz <= hi;
}

// Tune the control channel to the next frequency it might be on, among those
// the front end covers. Nothing happens if there is no other
static void try_next_control(struct dv_follow *f){
  chan_t * const chan = f->chan;
  uint64_t const here = (uint64_t)llrint(chan->tune.freq);
  if(here == 0)
    return; // the channel is switched off
  int at = -1;
  for(int i = 0; i < f->ncontrols; i++)
    if(f->controls[i] == here)
      at = i;
  for(int n = 1; n <= f->ncontrols; n++){
    uint64_t const hz = f->controls[(at + n) % f->ncontrols];
    if(hz == here || !covered(chan,hz))
      continue;
    if(Verbose > 0)
      fprintf(stderr,"%s %s no control channel on %.4f MHz: trying %.4f MHz\n",chan->name,system_name(chan),here * 1e-6,hz * 1e-6);
    set_freq(chan,(double)hz);
    f->searching = true;
    break;
  }
  f->tried_at = f->now; // even with nowhere to go: look again after a dwell
}


// Position in the talkgroup list (lower is better), or -1 if not wanted
static int priority(struct dv_follow const *f, struct follow_grant const *g){
  chan_t const *chan = f->chan;
  if(chan->p25.ntalkgroups == 0)
    return 0; // everything, first come first served
  if(g->unit)
    return -1;
  for(int i = 0; i < chan->p25.ntalkgroups; i++)
    if(chan->p25.talkgroups[i] == g->group)
      return i;
  return -1;
}

// Each lane's downconverter: the control channel's response
static bool lane_tuner(struct dv_follow *f, struct follow_lane *l){
  chan_t const *chan = f->chan;
  l->bin_shift = -1000000; // force the phase bookkeeping on the first block
  int const blocksize = (int)lrint(DV_IQ_SAMPRATE_RADIOD * Blocktime);
  if(create_filter_output(&l->out,&chan->frontend->in,blocksize,COMPLEX) != 0)
    return false;
  l->have_out = true;
  int const samprate = DV_IQ_SAMPRATE_RADIOD;
  float const nyquist = samprate / 2.0f;
  float const lower = max(chan->filter.min_IF, -nyquist);
  float const upper = min(chan->filter.max_IF, nyquist);
  set_filter(&l->out,lower/samprate,upper/samprate,chan->filter.kaiser_beta);
  return true;
}

struct dv_follow *dv_follow_create(chan_t *chan, int nlanes, chan_t *const *lane_chans,
				   dv_pcm_callback pcm, void *const *pcm_users){
  struct dv_follow *f = calloc(1,sizeof *f);
  if(f == NULL)
    return NULL;
  f->capplus = is_dmr(chan) && chan->p25.capacity_plus; // (capacity-plus: patient from the start)
  f->chan = chan;
  if(nlanes < 1)
    nlanes = 1;
  if(nlanes > DV_FOLLOW_LANES)
    nlanes = DV_FOLLOW_LANES;
  for(int i = 0; i < nlanes; i++){
    struct follow_lane * const l = &f->lanes[i];
    l->chan = i == 0 ? chan : lane_chans[i - 1];
    l->pcm = pcm;
    l->pcm_user = pcm_users != NULL ? pcm_users[i] : NULL;
    if(l->chan == NULL || !lane_tuner(f,l)){
      dv_follow_destroy(f);
      return NULL;
    }
    f->nlanes++;
  }
  for(int i = 0; i < chan->p25.ncontrol; i++)
    add_control(f,(uint64_t)llrint(chan->p25.control[i]));
  return f;
}

int dv_follow_lanes(struct dv_follow const *f){
  return f != NULL ? f->nlanes : 0;
}

static void release(struct dv_follow *f, struct follow_lane *l, char const *why){
  if(l->voice == NULL)
    return;
  if(Verbose > 0){
    char const *name = l->chan->name;
    uint32_t const group = l->cur.group;
    double const mhz = l->cur.freq * 1e-6;
    dv_stats st;
    dv_get_stats(l->voice,&st);
    fprintf(stderr,"%s %s leaving TG %" PRIu32 " on %.4f MHz (%s; %" PRIu64 " voice frames, %" PRIu64 " muted)\n",
	    name,system_name(f->chan),group,mhz,why,st.voice_decoded,st.voice_muted);
  }
  dv_destroy(l->voice);
  l->voice = NULL;
  l->last_group = l->cur.group;
  if(strcmp(why,"preempted") != 0){ // a preempted call may be rejoined later
    // Marked on the channel's own entry, so each transmission left stays
    // left (a conversation leaves several within the time grants stay fresh)
    struct follow_grant *g = NULL;
    int oldest = 0;
    for(int i = 0; i < FOLLOW_GRANTS && g == NULL; i++){
      struct follow_grant * const o = &f->grants[i];
      if(o->valid && o->freq == l->cur.freq && o->slot == l->cur.slot)
	g = o;
      else if(!o->valid || (f->grants[oldest].valid && o->seen < f->grants[oldest].seen))
	oldest = i;
    }
    if(g == NULL){
      g = &f->grants[oldest];
      *g = l->cur;
    }
    if(g->group == l->cur.group){
      g->left = true;
      g->left_source = l->cur.source;
      // A grant of this channel still unplaced when we leave for another
      // reason (the reply elsewhere, a preemption) re-announced this
      // transmission as far as we can know: don't let its updates call us back
      g->left_transmission = l->pending > l->cur.transmission ? l->pending : l->cur.transmission;
    }
  }
}

void dv_follow_destroy(struct dv_follow *f){
  if(f == NULL)
    return;
  for(int i = 0; i < DV_FOLLOW_LANES; i++){
    struct follow_lane * const l = &f->lanes[i];
    release(f,l,"stopped");
    if(l->have_out)
      delete_filter_output(&l->out);
  }
  free(f);
}

// A channel number's frequency in the system's channel plan
// (nxdn-channels, ltr-repeaters, dmr-channels), 0 if it isn't there
static uint64_t nxdn_channel_hz(chan_t const *chan,unsigned number){
  for(int i = 0; i < chan->nxdn.nchannels; i++)
    if(chan->nxdn.channels[i].number == number)
      return (uint64_t)llrint(chan->nxdn.channels[i].freq);
  return 0;
}

void dv_follow_event(struct dv_follow *f, dv_event const *event){
  if(f == NULL || event->type == DV_EVENT_NOTE)
    return;
  // An NXDN site that assigns channel numbers, an LTR repeater number or a
  // DMR logical channel number: only the channel plan knows their frequencies
  dv_event numbered;
  dv_event const *e = event;
  if((e->type == DV_EVENT_GRANT || e->type == DV_EVENT_UPDATE) && e->freq_hz == 0
     && (is_nxdn(f->chan) || is_ltr(f->chan) || is_dmr(f->chan))){
    numbered = *event;
    numbered.freq_hz = nxdn_channel_hz(f->chan,e->channel);
    e = &numbered;
    if(e->freq_hz == 0 && e->type == DV_EVENT_GRANT && Verbose > 0){
      if(is_ltr(f->chan))
	fprintf(stderr,"%s LTR repeater %u isn't in ltr-repeaters: not followed\n",f->chan->name,(unsigned)e->channel);
      else if(is_dmr(f->chan))
	fprintf(stderr,"%s DMR LCN %u isn't in dmr-channels: not followed\n",f->chan->name,(unsigned)e->channel);
      else
	fprintf(stderr,"%s NXDN ch %u isn't in nxdn-channels: not followed\n",f->chan->name,(unsigned)e->channel);
    }
  }
  if(e->type == DV_EVENT_CONTROL){
    add_control(f,e->freq_hz);
    return;
  }
  if(e->type == DV_EVENT_REST){
    // Capacity Plus: the rest channel named (any repeater's status names it).
    // Moved to, if it's one of the control channels this follower may use
    // (control-channels, or where it has been heard): a rest channel left
    // out of control-channels, eg one too weak here, is not chased
    f->capplus = true;
    f->rest_move = 0; // (a newer announcement replaces any move still pending from this block)
    uint64_t const hz = nxdn_channel_hz(f->chan,e->channel);
    uint64_t const here = (uint64_t)llrint(f->chan->tune.freq);
    // (every status's, not only a change: a follower that has drifted off,
    // searching, is steered back by the next one; its "staying" logged once
    // a channel)
    if(hz == 0){
      if(Verbose > 0 && f->rest_noted != e->channel)
	fprintf(stderr,"%s DMR Capacity Plus rest channel LCN %u isn't in dmr-channels: staying\n",f->chan->name,(unsigned)e->channel);
      f->rest_noted = e->channel;
      return;
    }
    if(hz == here){
      f->rest_noted = 0;
      return;
    }
    bool listed = false;
    for(int i = 0; i < f->ncontrols; i++)
      listed = listed || f->controls[i] == hz;
    if(!listed || !covered(f->chan,hz)){
      if(Verbose > 0 && f->rest_noted != e->channel)
	fprintf(stderr,"%s DMR Capacity Plus rest channel now LCN %u (%.4f MHz), %s: staying on %.4f MHz\n",
		f->chan->name,(unsigned)e->channel,hz * 1e-6,!listed ? "not in control-channels" : "outside the front end's coverage",
		here * 1e-6);
      f->rest_noted = e->channel;
      return;
    }
    f->rest_noted = 0;
    // (moved after this block is counted, in dv_follow_block(): the status
    // that named it was heard here, and mustn't count as heard there)
    f->rest_move = hz;
    f->rest_move_lcn = e->channel;
    return;
  }
  if(e->type != DV_EVENT_GRANT && e->type != DV_EVENT_UPDATE)
    return;
  if(e->freq_hz == 0)
    return; // band plan unknown yet
  // DMR: a grant of a lane's channel and slot to another call (wanted or
  // not, encrypted or not): the slot has been reassigned, so the call that
  // lane follows has ended there, whether or not its end was heard (its
  // decoder would play the next call on the slot until that names itself).
  // Not for P25: a grant there can come just before the voice it replaces ends
  if(e->type == DV_EVENT_GRANT && is_dmr(f->chan)){
    for(int i = 0; i < f->nlanes; i++){
      struct follow_lane * const l = &f->lanes[i];
      if(l->voice != NULL && l->cur.freq == e->freq_hz && l->cur.slot == e->slot
	 && (l->cur.group != e->group || l->cur.unit != e->unit))
	release(f,l,"slot granted to another call");
    }
    // ...and a grant of it waiting for a free lane is superseded, whether or
    // not the new call is one to follow (if it is, it takes the entry below)
    for(int i = 0; i < FOLLOW_GRANTS; i++){
      struct follow_grant * const o = &f->grants[i];
      if(o->valid && o->freq == e->freq_hz && o->slot == e->slot
	 && (o->group != e->group || o->unit != e->unit))
	o->valid = false;
    }
  }
  if(e->encrypted)
    return; // nothing to hear
  struct follow_grant g = {
    .valid = true, .freq = e->freq_hz, .slot = e->slot,
    .group = e->group, .source = e->source, .unit = e->unit, .seen = f->now, .granted = f->now,
    .transmission = e->transmission,
  };
  if(priority(f,&g) < 0)
    return;
  // One entry per voice channel and slot
  int slot = -1, oldest = 0;
  for(int i = 0; i < FOLLOW_GRANTS; i++){
    struct follow_grant const *o = &f->grants[i];
    if(o->valid && o->freq == g.freq && o->slot == g.slot){
      slot = i;
      break;
    }
    if(!o->valid || o->seen < f->grants[oldest].seen)
      oldest = i;
  }
  // An update keeps the time of the grant it repeats
  if(slot >= 0 && e->type == DV_EVENT_UPDATE && f->grants[slot].group == g.group)
    g.granted = f->grants[slot].granted;
  // The same call as one we left, still being announced, stays left. A new
  // grant of it (even to the same talker on the same channel), or another
  // talker on it, is a new transmission
  if(slot >= 0){
    struct follow_grant const * const o = &f->grants[slot];
    if(o->left && o->group == g.group && f->now - o->seen <= FOLLOW_FRESH
       && !(e->type == DV_EVENT_GRANT || g.transmission > o->left_transmission
	    || (g.source != 0 && g.source != o->left_source))){
      g.left = true;
      g.left_source = o->left_source;
      g.left_transmission = o->left_transmission;
    }
  }
  f->grants[slot >= 0 ? slot : oldest] = g;
  // A call we follow: still live, and perhaps a new talker (the voice
  // channel's own source ID takes precedence when it has one)
  for(int i = 0; i < f->nlanes; i++){
    struct follow_lane * const l = &f->lanes[i];
    if(l->voice == NULL || g.freq != l->cur.freq || g.slot != l->cur.slot || g.group != l->cur.group)
      continue;
    l->cur.seen = f->now;
    if(g.source != 0)
      l->cur.source = g.source;
    // A later explicit grant of our own channel is either this transmission
    // re-announced, or the next one (a quick re-key on the same channel).
    // Nothing tells which until this transmission ends; then the channel
    // does (see the end of transmission in dv_follow_block)
    if(g.transmission > l->cur.transmission && g.transmission > l->pending){
      l->pending = g.transmission;
      l->pending_at = f->now;
    }
  }
}

// Another lane is on this call, or on its talkgroup (a conversation is one
// lane's: its replies come to it)
static bool taken(struct dv_follow const *f, struct follow_lane const *l, struct follow_grant const *g){
  for(int i = 0; i < f->nlanes; i++){
    struct follow_lane const * const o = &f->lanes[i];
    if(o == l || o->voice == NULL)
      continue;
    if((o->cur.freq == g->freq && o->cur.slot == g->slot) || (o->cur.group == g->group && o->cur.unit == g->unit))
      return true;
  }
  return false;
}

// The best live grant for lane l (none another lane has), or NULL
static struct follow_grant const *best_grant(struct dv_follow const *f, struct follow_lane const *l){
  struct follow_grant const *best = NULL;
  int best_pri = 0;
  for(int i = 0; i < FOLLOW_GRANTS; i++){
    struct follow_grant const *g = &f->grants[i];
    if(!g->valid || f->now - g->seen > FOLLOW_FRESH)
      continue;
    if(g->left || taken(f,l,g))
      continue;
    if(g->slot >= 0 && !f->tdma_ready && !is_dmr(f->chan))
      continue; // (P25 Phase 2) can't descramble it yet: don't let it stand in the way of other calls
    int const p = priority(f,g);
    if(p < 0)
      continue;
    // Equal priority: stay with the conversation, then the newest
    bool const conv = g->group == l->last_group, best_conv = best != NULL && best->group == l->last_group;
    if(best == NULL || p < best_pri || (p == best_pri && (conv != best_conv ? conv : g->seen > best->seen))){
      best = g;
      best_pri = p;
    }
  }
  return best;
}

// A later transmission of the talkgroup we follow, on another channel (the
// reply, under transmission trunking): the newest, or NULL. Ordered by the
// control channel's grant numbers where both have one, else by grant time
static struct follow_grant const *newer_transmission(struct dv_follow const *f, struct follow_lane const *l){
  struct follow_grant const *newest = NULL;
  for(int i = 0; i < FOLLOW_GRANTS; i++){
    struct follow_grant const *g = &f->grants[i];
    if(!g->valid || f->now - g->seen > FOLLOW_FRESH || g->group != l->cur.group || g->unit != l->cur.unit)
      continue;
    if(g->freq == l->cur.freq && g->slot == l->cur.slot)
      continue;
    if(taken(f,l,g))
      continue; // another lane is still on that channel and slot: later
    bool const newer = (g->transmission != 0 && l->cur.transmission != 0)
      ? g->transmission > l->cur.transmission
      : g->transmission != 0 ? g->granted >= l->started  // an explicit grant from our join on
      : g->granted > l->started;
    if(!newer)
      continue;
    if(newest == NULL || g->transmission > newest->transmission || g->granted > newest->granted)
      newest = g;
  }
  return newest;
}

static void join(struct dv_follow *f, struct follow_lane *l, struct follow_grant const *g, dv_stats const *cc){
  chan_t const *chan = f->chan;
  dv_config config = {
    .p25_nac = cc->last_nac,
    .p25_wacn = cc->wacn,
    .p25_sysid = cc->sysid,
    .p25_slot = g->slot < 0 ? 0 : g->slot,
    // A followed Phase 1 call is often joined late, without its HDU: play
    // nothing until an LDU2 says it's clear, rather than an LDU1 of ciphertext
    .p25_wait_clear = true,
  };
  dv_mode mode;
  if(is_nxdn(chan))
    mode = chan->nxdn.nxdn96 ? DV_NXDN96 : DV_NXDN48; // the traffic channels are as the control channel
  else if(is_ltr(chan)){
    mode = DV_LTR;
    config.ltr_group = g->group; // the repeater may carry another group's call next
  } else if(is_dmr(chan)){
    mode = DV_DMR;
    config.dmr_slot = g->slot + 1; // the granted timeslot only (the other carries another call)
    config.dmr_group = g->unit ? 0 : g->group; // and only this call: the slot may be granted to another next
  } else if(g->slot >= 0){
    if(cc->wacn == 0)
      return; // can't descramble until the control channel names the network
    mode = DV_P25P2;
  } else
    mode = chan->p25.modulation == P25_CQPSK ? DV_P25_CQPSK : DV_P25_C4FM;
  l->voice = dv_create(mode,&config,l->pcm,l->pcm_user);
  if(l->voice == NULL)
    return;
  l->cur = *g;
  l->pending = 0;
  l->lingering = false;
  {
    dv_stats st;
    dv_get_stats(l->voice,&st);
    l->voice_serial = st.call_serial;
  }
  l->started = l->last_voice = f->now;
  l->last_count = 0;
  l->calls++;
  if(Verbose > 0){
    char where[24] = "";
    if(g->slot >= 0)
      snprintf(where,sizeof where," slot %d",g->slot);
    fprintf(stderr,"%s %s following %s %" PRIu32 " on %.4f MHz%s\n",l->chan->name,system_name(chan),
	    g->unit ? "unit" : "TG",g->group,g->freq * 1e-6,where);
  }
}

// A lane's downconverter: downconvert()'s tuning, without sweeping or filter2
static float complex const *tune_block(struct follow_lane *f, double freq, int *count){
  pthread_mutex_lock(&Frontend.status_mutex);
  double const offset = freq - Frontend.frequency;
  int shift = 0;
  double remainder = 0;
  int const r = compute_tuning(Frontend.in.ilen + Frontend.in.impulse_length - 1,
			       Frontend.samprate,&shift,&remainder,offset);
  pthread_mutex_unlock(&Frontend.status_mutex);
  if(r != 0)
    shift = 0; // out of the front end's range: keep step, discard the block
  execute_filter_output(&f->out,shift);
  float complex * const output = f->out.output.c;
  int const olen = f->out.olen;
  if(r != 0 || output == NULL)
    return NULL;
  double const samptime = Blocktime / olen;
  uint64_t const increment = set_nco(-(remainder * samptime));
  if(shift != f->bin_shift){
    int m = shift % Overlap;
    if(m < 0)
      m += Overlap;
    f->phase_adjust = (uint64_t)(((__uint128_t)m << 64) / Overlap);
    m = (f->bin_shift - shift) % (2*Overlap);
    if(m < 0)
      m += 2*Overlap;
    f->fine_phase += (uint64_t)(((__uint128_t)m << 64) / (2*Overlap));
    f->bin_shift = shift;
  }
  f->fine_phase += f->phase_adjust;
  f->fine_phase = mixdown(output,olen,f->fine_phase,increment);
  *count = olen;
  return output;
}

static void lane_block(struct dv_follow *f, struct follow_lane *l, dv_stats const *cc);

void dv_follow_block(struct dv_follow *f, dv_stats const *cc, int count){
  f->now += (uint64_t)count;
  f->tdma_ready = cc->wacn != 0;
  uint64_t const good = cc->tsbks; // those that passed their CRC
  if(good != f->cc_good){
    f->cc_good = good;
    f->cc_seen = f->now;
    f->cc_ever = true;
    f->cc_nac = cc->last_nac;
    if(f->searching && Verbose > 0)
      fprintf(stderr,"%s %s control channel found on %.4f MHz\n",f->chan->name,system_name(f->chan),f->chan->tune.freq * 1e-6);
    f->searching = false;
    add_control(f,(uint64_t)llrint(f->chan->tune.freq)); // somewhere to come back to
  } else if(f->searching ? f->now - f->tried_at > (f->capplus ? FOLLOW_CAPPLUS_DWELL : FOLLOW_CC_DWELL)
	    : f->now - (f->cc_seen > f->tried_at ? f->cc_seen : f->tried_at) > (f->capplus ? FOLLOW_CAPPLUS_SEARCH : FOLLOW_CC_SEARCH))
    try_next_control(f);
  if(f->rest_move != 0){
    // A Capacity Plus rest channel named elsewhere: moved to now, with this
    // block's statuses counted as the old frequency's. Not yet heard there:
    // searching (shown "CC search") until a status comes from it, given the
    // patient dwell, after which the others are tried in turn
    if(Verbose > 0)
      fprintf(stderr,"%s DMR Capacity Plus rest channel moved to LCN %u: %.4f MHz\n",f->chan->name,f->rest_move_lcn,f->rest_move * 1e-6);
    set_freq(f->chan,(double)f->rest_move);
    f->rest_move = 0;
    f->searching = true;
    f->tried_at = f->now;
  }
  for(int i = 0; i < f->nlanes; i++)
    lane_block(f,&f->lanes[i],cc);
  // Free lanes take the best calls no lane has, in turn
  for(int i = 0; i < f->nlanes; i++){
    struct follow_lane * const l = &f->lanes[i];
    if(l->voice != NULL)
      continue;
    struct follow_grant const *g = best_grant(f,l);
    if(g != NULL)
      join(f,l,g,cc);
  }
  // Every lane busy: a better call takes the lane of the worst (lowest
  // priority; of equals, the last of them). With one lane, the old rule:
  // a better call preempts the one followed
  struct follow_lane *worst = NULL;
  int worst_pri = -1;
  for(int i = 0; i < f->nlanes; i++){
    struct follow_lane * const l = &f->lanes[i];
    if(l->voice == NULL)
      return; // a lane is free: nothing waiting it could take
    int const p = priority(f,&l->cur);
    if(p >= worst_pri){
      worst_pri = p;
      worst = l;
    }
  }
  // The worst lane lingering at a re-grant or just moved to its reply isn't
  // preempted in this block (as one lane never was), and no better lane is
  // taken instead: the next block decides
  if(worst == NULL || worst->settled)
    return;
  struct follow_grant const *b = best_grant(f,worst);
  if(b != NULL && priority(f,b) < worst_pri && !(b->freq == worst->cur.freq && b->slot == worst->cur.slot)){
    struct follow_grant const better = *b;
    release(f,worst,"preempted");
    join(f,worst,&better,cc);
  }
}

// A lane's block: its voice decoded, and whether its call goes on
static void lane_block(struct dv_follow *f, struct follow_lane *l, dv_stats const *cc){
  double const freq = l->voice != NULL ? (double)l->cur.freq : f->chan->tune.freq;
  int n = 0;
  float complex const *iq = tune_block(l,freq,&n);
  if(l->voice == NULL)
    return;
  if(iq != NULL)
    dv_process(l->voice,(float const *)iq,(size_t)n);
  dv_stats st;
  dv_get_stats(l->voice,&st);
  uint64_t const heard = st.voice_decoded + st.voice_muted;
  if(heard != l->last_count){
    l->last_count = heard;
    l->last_voice = f->now;
    l->lingering = false;
  }
  struct follow_grant const *b = best_grant(f,l);
  struct follow_grant const *r = NULL;
  // A better call waiting holds up the reply (below) only if it would need
  // this lane: with another lane free, that takes it
  bool lane_free = false;
  for(int i = 0; i < f->nlanes; i++)
    lane_free = lane_free || (&f->lanes[i] != l && f->lanes[i].voice == NULL);
  l->settled = false;
  if(st.m17_encrypted)
    release(f,l,"encrypted"); // (Phase 1 waits for a clear ALGID before it plays anything)
  else if(st.call_serial != l->voice_serial){
    if(l->pending != 0){
      // Our channel was granted again during this transmission and the
      // voice didn't settle whether that was this transmission re-announced
      // or the next one. The channel will say: stay up to FOLLOW_LINGER.
      // Voice now is the next transmission (a new call: the decoder's call
      // serial has moved on); silence means it was a re-announcement, and
      // we leave with its number so its updates can't bring us back.
      // A re-key whose voice starts later than that is missed: the price of
      // not having a signal that tells the two apart
      l->cur.transmission = l->pending;
      l->pending = 0;
      l->voice_serial = st.call_serial;
      l->started = l->last_voice = f->now;
      l->lingering = true;
      l->settled = true;
    } else
      release(f,l,"transmission ended"); // MAC_END_PTT, TDU: don't wait out the hang time
  }
  else if(l->lingering && l->last_voice == l->started && f->now - l->started > FOLLOW_LINGER)
    release(f,l,"transmission ended");
  else if((r = newer_transmission(f,l)) != NULL
	  && !(!lane_free && b != NULL && priority(f,b) < priority(f,r) && b->group != l->cur.group)){
    // Transmission trunking: the reply has its own channel. Go straight
    // to it (unless a higher priority call is waiting, which the
    // preemption then takes)
    struct follow_grant const reply = *r;
    release(f,l,"next transmission");
    join(f,l,&reply,cc);
    l->settled = true;
  }
  else if(l->last_voice == l->started && f->now - l->started > FOLLOW_LISTEN)
    release(f,l,"no voice");
  else if(l->last_voice != l->started && f->now - l->last_voice > FOLLOW_HANG)
    release(f,l,"call ended");
}

bool dv_follow_source(struct dv_follow const *f, int lane, char *buf, size_t len){
  if(f == NULL || lane < 0 || lane >= f->nlanes)
    return false;
  struct follow_lane const * const l = &f->lanes[lane];
  // Talkgroup and voice channel: the talker is in the recordings and the -v log.
  // Between calls, whether the control channel is being received (lane 0)
  if(l->voice != NULL)
    snprintf(buf,len,"TG%" PRIu32 " %.4f",l->cur.group,l->cur.freq * 1e-6);
  else if(lane != 0)
    return false;
  else if(is_ltr(f->chan) && f->cc_ever)
    snprintf(buf,len,"LTR R%u",f->cc_nac); // an idle repeater says so only every ten seconds
  else if(!f->searching && f->cc_ever && f->now - f->cc_seen <= (f->capplus ? FOLLOW_CAPPLUS_SEARCH : FOLLOW_CC_LOST))
    snprintf(buf,len,is_nxdn(f->chan) ? "CC R%u" : is_dmr(f->chan) ? "CC CC%u" : "CC N%03X",f->cc_nac);
  else if(f->searching)
    snprintf(buf,len,"CC search");
  else
    snprintf(buf,len,"no CC");
  return true;
}

uint64_t dv_follow_activity(struct dv_follow const *f){
  if(f == NULL)
    return 0;
  uint64_t sum = 0;
  for(int i = 0; i < f->nlanes; i++){
    struct follow_lane const * const l = &f->lanes[i];
    // (what it plays: a retune or a new call is a change even before a frame)
    sum = sum * 1000003u + l->cur.freq + ((uint64_t)l->cur.group << 32) + l->cur.source;
    if(l->voice == NULL)
      continue;
    dv_stats st;
    dv_get_stats(l->voice,&st);
    sum += st.syncs + st.frames + st.voice_decoded + st.voice_muted;
  }
  return sum;
}

void dv_follow_print(struct dv_follow const *f){
  if(f == NULL)
    return;
  for(int i = 0; i < f->nlanes; i++){
    struct follow_lane const * const l = &f->lanes[i];
    if(l->voice == NULL)
      continue;
    dv_stats st;
    dv_get_stats(l->voice,&st);
    fprintf(stderr,"%s %s voice %.4f MHz TG %" PRIu32 " src %s syncs=%" PRIu64 " frames=%" PRIu64
	    " voice=%" PRIu64 " muted=%" PRIu64 "%s errors=%.1f%% offset=%+.1f Hz\n",
	    l->chan->name,system_name(f->chan),l->cur.freq * 1e-6,l->cur.group,st.src_call[0] ? st.src_call : "-",
	    st.syncs,st.frames,st.voice_decoded,st.voice_muted,st.m17_encrypted ? " encrypted" : "",
	    100.0f * st.error_rate,st.freq_offset);
  }
}

bool dv_follow_call(struct dv_follow const *f, int lane, char *dest, size_t dlen, char *src, size_t slen,
		    double *freq, int *slot, uint64_t *generation, uint64_t *serial){
  if(f == NULL || lane < 0 || lane >= f->nlanes)
    return false;
  struct follow_lane const * const l = &f->lanes[lane];
  if(l->voice == NULL)
    return false;
  *freq = (double)l->cur.freq;
  *slot = l->cur.slot;
  dv_stats st;
  dv_get_stats(l->voice,&st);
  *generation = l->calls;
  *serial = st.call_serial;
  // A unit-to-unit call as "U" and the radio, as dv.c files private calls
  snprintf(dest,dlen,"%s%" PRIu32,l->cur.unit ? "U" : "",l->cur.group);
  if(st.src_call[0] != '\0')
    strlcpy(src,st.src_call,slen);
  else if(l->cur.source != 0)
    snprintf(src,slen,"%" PRIu32,l->cur.source);
  else
    src[0] = '\0';
  return true;
}
