// Internal base class behind the dv.h C API
// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef KA9Q_DV_DECODER_H
#define KA9Q_DV_DECODER_H

#include <complex>
#include <cstddef>

#include "dv.h"

struct dv_decoder {
  virtual ~dv_decoder() = default;
  // 48 kHz IQ through the decoder's own front end
  virtual void process(std::complex<float> const *samples, size_t count) = 0;
  // Or 24 kHz samples from a dv_frontend shared with other decoders (DV_AUTO);
  // the decoder's own front end then sits idle (its stats show 0 samples and
  // no FLL offset)
  virtual void process_leveled(std::complex<float> const *samples, size_t count) = 0;
  virtual void get_stats(dv_stats *stats) const = 0;
  virtual void set_event_callback(dv_event_callback, void *) {}
  // The signal is gone (radiod's carrier gate closed): forget the current
  // call (encryption, IDs, partial headers) and sync, keep the counters
  virtual void signal_lost() = 0;
};

dv_decoder *dv_create_p25(bool cqpsk, uint16_t nac, bool wait_clear, dv_pcm_callback callback, void *user_data);
dv_decoder *dv_create_dmr(int slot, uint32_t group, dv_pcm_callback callback, void *user_data);
dv_decoder *dv_create_m17(int can, dv_pcm_callback callback, void *user_data); // can -1 = any
dv_decoder *dv_create_ysf(dv_pcm_callback callback, void *user_data);
dv_decoder *dv_create_dstar(dv_pcm_callback callback, void *user_data);
dv_decoder *dv_create_nxdn(bool nxdn96, dv_pcm_callback callback, void *user_data);
dv_decoder *dv_create_ltr(uint32_t group, dv_pcm_callback callback, void *user_data);
dv_decoder *dv_create_p25p2(dv_config const& config, dv_pcm_callback callback, void *user_data);
dv_decoder *dv_create_auto(dv_config const& config, dv_pcm_callback callback, void *user_data);

#endif
