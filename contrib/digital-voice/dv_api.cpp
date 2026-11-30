// C API for the digital voice receivers
// SPDX-License-Identifier: GPL-3.0-or-later
#include <atomic>
#include <cstdio>
#include <exception>

#include "dv_decoder.h"

extern "C" dv_decoder *dv_create(dv_mode mode, dv_config const *config,
                                 dv_pcm_callback callback, void *user_data)
{
  dv_config const defaults{};
  if (config == nullptr)
    config = &defaults;
  try {
    switch (mode) {
    case DV_P25_C4FM:
    case DV_P25_CQPSK:
      if (config->p25_nac > 0xfff)
        return nullptr;
      return dv_create_p25(mode == DV_P25_CQPSK, config->p25_nac, config->p25_wait_clear, callback, user_data);
    case DV_DMR:
      if (config->dmr_slot < 0 || config->dmr_slot > 2)
        return nullptr;
      return dv_create_dmr(config->dmr_slot, config->dmr_group, callback, user_data);
    case DV_M17:
      if (config->m17_can_filter && (config->m17_can < 0 || config->m17_can > 15))
        return nullptr;
      return dv_create_m17(config->m17_can_filter ? config->m17_can : -1, callback, user_data);
    case DV_YSF:
      return dv_create_ysf(callback, user_data);
    case DV_DSTAR:
      return dv_create_dstar(callback, user_data);
    case DV_NXDN48:
    case DV_NXDN96:
      return dv_create_nxdn(mode == DV_NXDN96, callback, user_data);
    case DV_AUTO:
      return dv_create_auto(*config, callback, user_data);
    case DV_LTR:
      return dv_create_ltr(config->ltr_group, callback, user_data);
    case DV_P25P2:
      if (config->p25_slot < 0 || config->p25_slot > 1 || config->p25_nac > 0xfff
          || config->p25_sysid > 0xfff || config->p25_wacn > 0xfffff)
        return nullptr;
      return dv_create_p25p2(*config, callback, user_data);
    }
  } catch (...) {
  }
  return nullptr;
}

extern "C" void dv_destroy(dv_decoder *decoder)
{
  delete decoder;
}

extern "C" void dv_process(dv_decoder *decoder, float const *iq, size_t count)
{
  // A C++ exception must not unwind into radiod's C code (it would abort
  // the whole process): drop the block instead, and say so once
  try {
    // std::complex<float> is layout-compatible with float[2]
    decoder->process(reinterpret_cast<std::complex<float> const *>(iq), count);
  } catch (std::exception const& e) {
    static std::atomic_flag logged = ATOMIC_FLAG_INIT;
    if (!logged.test_and_set())
      std::fprintf(stderr, "digital voice decoder error, block dropped: %s\n", e.what());
  } catch (...) {
    static std::atomic_flag logged = ATOMIC_FLAG_INIT;
    if (!logged.test_and_set())
      std::fprintf(stderr, "digital voice decoder error, block dropped\n");
  }
}

extern "C" void dv_get_stats(dv_decoder const *decoder, dv_stats *stats)
{
  decoder->get_stats(stats);
}

extern "C" void dv_signal_lost(dv_decoder *decoder)
{
  decoder->signal_lost();
}

extern "C" void dv_set_event_callback(dv_decoder *decoder, dv_event_callback callback, void *user_data)
{
  decoder->set_event_callback(callback, user_data);
}

extern "C" char const *dv_mode_name(int mode)
{
  switch (mode) {
  case DV_P25_C4FM: return "P25";
  case DV_P25_CQPSK: return "P25";
  case DV_DMR: return "DMR";
  case DV_M17: return "M17";
  case DV_YSF: return "YSF";
  case DV_DSTAR: return "DSTAR";
  case DV_NXDN48: return "NXDN";
  case DV_NXDN96: return "NXDN";
  case DV_AUTO: return "AUTO";
  case DV_P25P2: return "P25";
  case DV_LTR: return "LTR";
  default: return "";
  }
}
