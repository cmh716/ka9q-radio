// DMR receiver state per call, through the public API: a repeater's
// transmissions made here (voice LC headers, PI headers, terminators,
// superframes with their EMBs and embedded LCs, valid AMBE voice, both
// timeslots, CACH and all), FM modulated, decoded. A call's IDs from its
// header or a late join's embedded LC; encryption from the LC's privacy bit
// or a PI header whose CRC checks, and not from the EMB's PI bit (the
// pre-emption and power control indicator) nor a PI header that fails; the
// state kept through a short fade and dropped after a long one; a followed
// talkgroup's slot taken by another call with its terminator missed: that
// call not played. Each part built from the standard (ETSI TS 102 361-1),
// independently of dmr_rx.cpp, except the vendored FEC primitives. Two
// synthetic departures from it, deliberately: idle bursts carry all-zero
// information (7.3 and Annex D give a fixed pseudo-random fill; the
// receiver only reads their slot type), and one case sets the EMB's PI bit
// on bursts that still carry this call's embedded LC (9.3.2: PI marks
// reverse-channel signalling, for the other logical channel), to catch a
// false encryption flag, not to model a conforming reverse-channel burst.
// SPDX-License-Identifier: GPL-3.0-or-later
#include "../dv.h"
#include "../dmr_data.h"
#include "../upstream/bptc19696.h"
#include "../upstream/dmr_const.h"
#include "../upstream/ezpwd/rs"
#include "../upstream/frame_sync_magics.h"
#include "../upstream/golay2087.h"
#include "../upstream/hamming.h"
#include "../upstream/p25p2_vf.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

static int failures;
static void check(bool ok, std::string const& what)
{
  std::printf("%s %s\n", ok ? "ok  " : "FAIL", what.c_str());
  failures += !ok;
}

typedef std::vector<uint8_t> bits; // one bit per byte, in order

static void put(bits& b, size_t at, uint64_t v, int n) // n bits of v, MSB first
{
  for (int i = 0; i < n; i++)
    b[at + i] = (v >> (n - 1 - i)) & 1;
}
static bits bytes_to_bits(uint8_t const *p, int n)
{
  bits b(8 * n);
  for (int i = 0; i < 8 * n; i++)
    b[i] = (p[i / 8] >> (7 - i % 8)) & 1;
  return b;
}

// --- the burst: 288 bits, CACH (24), info or voice (108), sync/EMB or slot
// type and sync (48), info or voice (108) ---
static constexpr int kCC = 1;

// CACH: the TACT (AT, TC: the timeslot, LCSS) Hamming(7,4) coded, found as
// the 7-bit word every single-bit error of which decodes to it
static void cach(bits& b, int slot)
{
  int const tact = (1 << 3) | (slot << 2); // AT busy, TC the slot, LCSS 0
  static uint8_t const pos[7] = {0, 4, 8, 12, 14, 18, 22}; // TS 102 361-1 9.1.3 (dmr_const.h's cach_tact_bits)
  for (int w = 0; w < 128; w++) {
    bool code = hamming_7_4_decode[w] == tact;
    for (int e = 0; code && e < 7; e++)
      code = hamming_7_4_decode[w ^ (1 << e)] == tact;
    if (code) {
      for (int i = 0; i < 7; i++)
        b[pos[i]] = (w >> (6 - i)) & 1;
      return;
    }
  }
  std::abort();
}

// A data burst: 196 BPTC bits around the slot type (CC, data type:
// Golay(20,8)) and the BS data sync
static bits data_burst(int slot, int type, bits const& bptc)
{
  bits b(288, 0);
  cach(b, slot);
  for (int i = 0; i < 98; i++) {
    b[24 + i] = bptc[i];
    b[190 + i] = bptc[98 + i];
  }
  bit_vector st(20, false);
  for (int i = 0; i < 4; i++) {
    st[i] = (kCC >> (3 - i)) & 1;
    st[4 + i] = (type >> (3 - i)) & 1;
  }
  CGolay2087::encode(st);
  for (int i = 0; i < 10; i++) {
    b[122 + i] = st[i];
    b[180 + i] = st[10 + i];
  }
  put(b, 132, DMR_BS_DATA_SYNC_MAGIC, 48);
  return b;
}

// BPTC(196,96) (TS 102 361-1 B.1.1): the 96 bits in a 13 x 15 matrix
// (rows Hamming(15,11), columns Hamming(13,9)), interleaved by 181 mod 196
static bits bptc(bits const& info)
{
  bool m[196] = {};
  int pos = 0;
  static int const ranges[9][2] = {{4, 11}, {16, 26}, {31, 41}, {46, 56}, {61, 71}, {76, 86}, {91, 101}, {106, 116}, {121, 131}};
  for (auto const& r : ranges)
    for (int a = r[0]; a <= r[1]; a++)
      m[a] = info[pos++];
  for (int r = 0; r < 9; r++)
    CHamming::encode15113_2(m + 15 * r + 1);
  for (int c = 0; c < 15; c++) {
    bool col[13];
    for (int a = 0; a < 13; a++)
      col[a] = m[c + 1 + 15 * a];
    CHamming::encode1393(col);
    for (int a = 0; a < 13; a++)
      m[c + 1 + 15 * a] = col[a];
  }
  bits raw(196);
  for (int a = 0; a < 196; a++)
    raw[(a * 181) % 196] = m[a];
  return raw;
}

// A group call's LC: FLCO 0, FID 0, service options (0x40 privacy),
// talkgroup, source
static void lc9(uint8_t lc[9], bool privacy, unsigned group, unsigned source)
{
  uint8_t const v[9] = {0, 0, static_cast<uint8_t>(privacy ? 0x40 : 0),
                        static_cast<uint8_t>(group >> 16), static_cast<uint8_t>(group >> 8), static_cast<uint8_t>(group),
                        static_cast<uint8_t>(source >> 16), static_cast<uint8_t>(source >> 8), static_cast<uint8_t>(source)};
  std::memcpy(lc, v, 9);
}

// A voice LC header (data type 1): the LC, Reed-Solomon(12,9), its parity
// masked 0x969696 (TS 102 361-1 B.3.12)
static bits header(int slot, bool privacy, unsigned group, unsigned source)
{
  std::vector<uint8_t> v(9);
  lc9(v.data(), privacy, group, source);
  ezpwd::RS<255, 252> rs;
  rs.encode(v);
  v[9] ^= 0x96;
  v[10] ^= 0x96;
  v[11] ^= 0x96;
  return data_burst(slot, 1, bptc(bytes_to_bits(v.data(), 12)));
}
// A terminator with LC (data type 2): masked 0x999999
static bits terminator(int slot, unsigned group, unsigned source)
{
  std::vector<uint8_t> v(9);
  lc9(v.data(), false, group, source);
  ezpwd::RS<255, 252> rs;
  rs.encode(v);
  v[9] ^= 0x99;
  v[10] ^= 0x99;
  v[11] ^= 0x99;
  return data_burst(slot, 2, bptc(bytes_to_bits(v.data(), 12)));
}
// A PI header (data type 0): algorithm, key, MI, talkgroup; CRC-CCITT masked
// 0x6969, or not (good = false: what noise gives)
static bits pi_header(int slot, unsigned group, bool good)
{
  uint8_t h[12] = {0x21, 0x01, 0x12, 0x34, 0x56, 0x78, 0, static_cast<uint8_t>(group >> 16),
                   static_cast<uint8_t>(group >> 8), static_cast<uint8_t>(group)};
  uint16_t const crc = dmr_data::crc_ccitt(h, 10) ^ 0x6969 ^ (good ? 0 : 0x0101);
  h[10] = crc >> 8;
  h[11] = crc & 0xff;
  return data_burst(slot, 0, bptc(bytes_to_bits(h, 12)));
}
// An idle burst (data type 9), for the slot not in use (its information all
// zero: synthetic, see the top)
static bits idle(int slot)
{
  bits info(96, 0);
  return data_burst(slot, 9, bptc(info));
}

// The embedded LC (TS 102 361-1 B.2.1): the LC and its 5-bit checksum in a
// 8 x 16 matrix (rows Hamming(16,11,4), the last row column parity),
// read out by columns: 128 bits, 32 to each of bursts B-E
static bits embedded_lc(bool privacy, unsigned group, unsigned source)
{
  uint8_t lc[9];
  lc9(lc, privacy, group, source);
  bits const l = bytes_to_bits(lc, 9);
  unsigned sum = 0;
  for (int i = 0; i < 9; i++)
    sum += lc[i];
  sum %= 31;
  bool d[128] = {};
  int n = 0;
  for (int a = 0; a < 11; a++) d[a] = l[n++];
  for (int a = 16; a < 27; a++) d[a] = l[n++];
  for (int row = 32; row < 112; row += 16)
    for (int a = row; a < row + 10; a++) d[a] = l[n++];
  static int const cs[5] = {42, 58, 74, 90, 106};
  for (int i = 0; i < 5; i++)
    d[cs[i]] = (sum >> (4 - i)) & 1;
  for (int row = 0; row < 112; row += 16)
    CHamming::encode16114(d + row);
  for (int a = 0; a < 16; a++) {
    bool p = false;
    for (int r = 0; r < 112; r += 16)
      p ^= d[a + r];
    d[112 + a] = p;
  }
  bits frag(128);
  for (unsigned a = 0, b = 0; a < 128; a++) {
    frag[a] = d[b];
    b += 16;
    if (b > 127)
      b -= 127;
  }
  return frag;
}

// AMBE+2 voice: one valid codeword (its FEC from the vendored encoder), 36
// dibits, the same in every frame
static std::vector<uint8_t> ambe()
{
  static std::vector<uint8_t> cw;
  if (cw.empty()) {
    int const b[9] = {40, 10, 5, 100, 40, 8, 4, 4, 4}; // a voiced frame's parameters
    uint8_t vf[36] = {};
    p25p2_vf().encode_vcw(vf, b);
    cw.assign(vf, vf + 36);
  }
  return cw;
}
static void put_dibits(bits& b, int at_bit, uint8_t const *dibits, int n)
{
  for (int i = 0; i < n; i++) {
    b[at_bit + 2 * i] = (dibits[i] >> 1) & 1;
    b[at_bit + 2 * i + 1] = dibits[i] & 1;
  }
}
// A voice burst: three codewords (the middle one split by the sync/EMB), and
// burst A's sync, or B-F's EMB (CC, PI, LCSS: QR(16,7)) around 32 bits of
// embedded signalling
static bits voice_burst(int slot, int k, bits const& frag, bool emb_pi)
{
  bits b(288, 0);
  cach(b, slot);
  auto const cw = ambe();
  put_dibits(b, 24, cw.data(), 36);       // dibits 12-47
  put_dibits(b, 96, cw.data(), 18);       // dibits 48-65
  put_dibits(b, 180, cw.data() + 18, 18); // dibits 90-107
  put_dibits(b, 216, cw.data(), 36);      // dibits 108-143
  if (k == 0) {
    put(b, 132, DMR_BS_VOICE_SYNC_MAGIC, 48);
    return b;
  }
  int const lcss = k == 1 ? 1 : k == 4 ? 2 : k < 4 ? 3 : 0;
  bit_vector emb(16, false);
  for (int i = 0; i < 4; i++)
    emb[i] = (kCC >> (3 - i)) & 1;
  emb[4] = emb_pi;
  emb[5] = (lcss >> 1) & 1;
  emb[6] = lcss & 1;
  CQR1676::encode(emb);
  for (int i = 0; i < 8; i++) {
    b[132 + i] = emb[i];
    b[172 + i] = emb[8 + i];
  }
  for (int i = 0; i < 32; i++)
    b[140 + i] = k <= 4 ? frag[32 * (k - 1) + i] : 0; // (F: null)
  return b;
}

// --- the transmitter: bursts to FM, the two slots alternating ---
struct tx {
  std::vector<bits> bursts;
  void add(bits const& b) { bursts.push_back(b); }
  // A burst on the slot in use, the other slot idle between
  void slot(int s, bits const& b)
  {
    if (s == 0) { add(b); add(idle(1)); }
    else { add(idle(0)); add(b); }
  }
  // n superframes of a call's voice on slot s; with last < 6, the last one
  // cut after burst last - 1 (A-D: last 4, before E completes its embedded LC)
  void voice(int s, int n, bool privacy, unsigned group, unsigned source, bool emb_pi = false, int last = 6)
  {
    bits const frag = embedded_lc(privacy, group, source);
    for (int f = 0; f < n; f++)
      for (int k = 0; k < (f == n - 1 ? last : 6); k++)
        slot(s, voice_burst(s, k, frag, emb_pi));
  }
};

struct rx {
  dv_decoder *d;
  double phase = 0;
  std::mt19937 noise{5};
  explicit rx(int dmr_slot = 1, unsigned group = 0)
  {
    dv_config cfg{};
    cfg.dmr_slot = dmr_slot;
    cfg.dmr_group = group;
    d = dv_create(DV_DMR, &cfg, [](void *, int16_t const *) {}, nullptr);
    if (d == nullptr) {
      std::puts("FAIL create");
      std::exit(1);
    }
  }
  ~rx() { dv_destroy(d); }
  void feed(std::vector<float>& iq)
  {
    dv_process(d, iq.data(), iq.size() / 2);
    iq.clear();
  }
  // 4800 symbols/s, 10 samples each, +-648 Hz per level step (as dmr-polarity-test)
  void send(tx& t)
  {
    std::vector<float> iq;
    constexpr float levels[] = {1, 3, -1, -3};
    for (auto const& b : t.bursts)
      for (int i = 0; i < 144; i++) {
        int const dibit = 2 * b[2 * i] + b[2 * i + 1];
        for (int k = 0; k < 10; k++) {
          phase += 2 * M_PI * 648 * levels[dibit] / 48000;
          iq.push_back(0.2f * std::cos(phase));
          iq.push_back(0.2f * std::sin(phase));
        }
        if (iq.size() >= 1920)
          feed(iq);
      }
    if (!iq.empty())
      feed(iq);
    t.bursts.clear();
  }
  // Noise (no signal) for a while: a fade
  void fade(double seconds)
  {
    std::normal_distribution<float> g(0, 0.2f);
    std::vector<float> iq;
    for (int i = 0; i < static_cast<int>(48000 * seconds); i++) {
      iq.push_back(g(noise));
      iq.push_back(g(noise));
      if (iq.size() >= 1920)
        feed(iq);
    }
    if (!iq.empty())
      feed(iq);
  }
  dv_stats stats() const
  {
    dv_stats s{};
    dv_get_stats(d, &s);
    return s;
  }
};

// Idle on both slots first, for the receiver to lock (and learn the CC)
static void lead_in(tx& t)
{
  for (int i = 0; i < 20; i++)
    t.slot(0, idle(0));
}

// A data burst's 96 bits back through the vendored BPTC decoder, then its
// LC through Reed-Solomon with a mask removed: whether it checks, and the
// talkgroup and source in it
static bool unmasked_lc(bits const& burst, uint8_t mask, unsigned& group, unsigned& source)
{
  unsigned char in[264], out[96];
  for (int i = 0; i < 264; i++)
    in[i] = burst[24 + i];
  CBPTC19696 dec;
  if (!dec.decode(in, out))
    return false;
  std::vector<uint8_t> v(12, 0);
  for (int i = 0; i < 96; i++)
    v[i / 8] = static_cast<uint8_t>(v[i / 8] << 1 | out[i]);
  for (int i = 9; i < 12; i++)
    v[i] ^= mask;
  ezpwd::RS<255, 252> rs;
  if (rs.decode(v) != 0)
    return false; // (corrections made, or failed: a clean burst needs none)
  group = v[3] << 16 | v[4] << 8 | v[5];
  source = v[6] << 16 | v[7] << 8 | v[8];
  return true;
}

int main()
{
  unsigned const TG = 101, SRC = 2004, OTHER = 202;
  std::string const tg = "TG 101";

  { // The encoders checked apart from the receiver (which acts on a
    // terminator's slot type alone): header and terminator decode through
    // BPTC and Reed-Solomon with their own masks (0x96, 0x99), not each
    // other's, the IDs intact
    unsigned g = 0, src = 0, g2, s2;
    bool const h = unmasked_lc(header(0, false, TG, SRC), 0x96, g, src) && g == TG && src == SRC;
    bool const h_other = unmasked_lc(header(0, false, TG, SRC), 0x99, g2, s2);
    check(h && !h_other, "the voice LC header: BPTC and RS check with mask 0x969696, not 0x999999");
    g = src = 0;
    bool const t = unmasked_lc(terminator(0, TG, SRC), 0x99, g, src) && g == TG && src == SRC;
    bool const t_other = unmasked_lc(terminator(0, TG, SRC), 0x96, g2, s2);
    check(t && !t_other, "the terminator: BPTC and RS check with mask 0x999999, not 0x969696");
  }

  { // A clear call with its header: IDs, played, its end
    rx r; tx t;
    lead_in(t);
    t.slot(0, header(0, false, TG, SRC));
    t.slot(0, header(0, false, TG, SRC));
    t.voice(0, 1, false, TG, SRC, false, 4); // (A-D: no embedded LC complete yet)
    r.send(t);
    dv_stats const h = r.stats();
    check(h.dst_call == tg && std::string(h.src_call) == "2004" && h.dmr_lc_flcos == 0,
          "clear call: its IDs from the header, before any embedded LC (" + std::string(h.dst_call) + " from " + h.src_call + ")");
    check(!h.m17_encrypted, "clear call with a header: not encrypted");
    t.voice(0, 4, false, TG, SRC);
    r.send(t);
    dv_stats const s = r.stats();
    check(s.voice_decoded >= 60 && s.voice_muted == 0,
          "clear call: its voice played (" + std::to_string(s.voice_decoded) + " played, " + std::to_string(s.voice_muted) + " muted)");
    uint64_t const serial = s.call_serial;
    t.slot(0, terminator(0, TG, SRC));
    t.slot(0, terminator(0, TG, SRC));
    r.send(t);
    check(r.stats().call_serial != serial, "its terminator: the call ended");
  }

  { // A late join (no header): the IDs from the embedded LC, not encrypted
    rx r; tx t;
    lead_in(t);
    t.voice(0, 3, false, TG, SRC);
    r.send(t);
    dv_stats const s = r.stats();
    check(s.dst_call == tg && std::string(s.src_call) == "2004", "late join: the IDs from the embedded LC (" + std::string(s.dst_call) + ")");
    check(!s.m17_encrypted && s.voice_decoded > 0, "late join: clear, played");
  }

  { // Encrypted by the header's privacy bit: nothing played (checked
    // before any embedded LC could say so too)
    rx r; tx t;
    lead_in(t);
    t.slot(0, header(0, true, TG, SRC));
    t.voice(0, 1, true, TG, SRC, false, 4);
    r.send(t);
    dv_stats const s = r.stats();
    check(s.m17_encrypted && s.dmr_lc_flcos == 0 && s.voice_decoded == 0 && s.voice_muted > 0,
          "header's privacy bit alone: encrypted, muted (" + std::to_string(s.voice_decoded) + " played)");
  }

  { // Encrypted, joined late, followed: the embedded LC's privacy bit, and
    // nothing played before it (unconfirmed until the IDs come)
    rx r(1, TG); tx t;
    lead_in(t);
    t.voice(0, 3, true, TG, SRC);
    r.send(t);
    dv_stats const s = r.stats();
    check(s.m17_encrypted && s.voice_decoded == 0, "late join, followed: the embedded LC's privacy bit, nothing played (" +
          std::to_string(s.voice_decoded) + " played)");
  }

  { // A PI header whose CRC checks: encrypted
    rx r; tx t;
    lead_in(t);
    t.slot(0, header(0, false, TG, SRC));
    t.slot(0, pi_header(0, TG, true));
    t.voice(0, 2, false, TG, SRC);
    r.send(t);
    check(r.stats().m17_encrypted, "a PI header with its CRC: encrypted");
  }
  { // ...and one whose CRC fails (noise): not
    rx r; tx t;
    lead_in(t);
    t.slot(0, header(0, false, TG, SRC));
    t.slot(0, pi_header(0, TG, false));
    t.voice(0, 2, false, TG, SRC);
    r.send(t);
    dv_stats const s = r.stats();
    check(!s.m17_encrypted && s.voice_decoded > 0, "a PI header failing its CRC: clear, played");
  }

  { // The EMB's PI bit set throughout (the pre-emption and power control
    // indicator, not privacy) with a clear LC: not encrypted
    rx r; tx t;
    lead_in(t);
    t.slot(0, header(0, false, TG, SRC));
    t.voice(0, 4, false, TG, SRC, true);
    r.send(t);
    dv_stats const s = r.stats();
    check(!s.m17_encrypted && s.voice_decoded >= 60, "EMB PI set in every burst, LC clear: not encrypted, played (" +
          std::to_string(s.voice_decoded) + ")");
  }

  { // A fade long enough to lose sync (0.36 s, 1728 dibits) but short of
    // the call's end (1 s) inside an encrypted call: still encrypted after
    // it, checked before a new embedded LC could restore it (state isn't
    // dropped on a resync)
    rx r(1, TG); tx t;
    lead_in(t);
    t.slot(0, header(0, true, TG, SRC));
    t.voice(0, 2, true, TG, SRC);
    r.send(t);
    uint64_t const serial = r.stats().call_serial;
    r.fade(0.6);
    uint64_t const muted = r.stats().voice_muted;
    t.voice(0, 1, true, TG, SRC, false, 4); // (resumed mid-call, A-D: no LC yet)
    r.send(t);
    dv_stats const s = r.stats();
    check(s.call_serial == serial, "a 0.6 s fade: the call not ended");
    check(s.voice_muted >= muted + 9, "...the resumed bursts reacquired and their voice muted (" +
          std::to_string(s.voice_muted - muted) + " frames)");
    check(s.m17_encrypted && s.voice_decoded == 0, "...still encrypted after the resync, before any new LC, nothing played (" +
          std::to_string(s.voice_decoded) + " played)");
  }

  { // A long fade (over a second without sync) ends the call: the next one
    // on the slot, clear and joined late, isn't taken for encrypted
    rx r; tx t;
    lead_in(t);
    t.slot(0, header(0, true, TG, SRC));
    t.voice(0, 2, true, TG, SRC);
    r.send(t);
    uint64_t const serial = r.stats().call_serial;
    uint64_t const played = r.stats().voice_decoded;
    r.fade(1.5);
    lead_in(t);
    t.voice(0, 3, false, OTHER, 3001);
    r.send(t);
    dv_stats const s = r.stats();
    check(s.call_serial != serial, "a 1.5 s fade: the call ended");
    check(!s.m17_encrypted && s.voice_decoded > played && std::string(s.dst_call) == "TG 202",
          "...the next call clear, played, its own IDs (" + std::string(s.dst_call) + ")");
  }

  { // Followed TG 101; its terminator missed and the slot given to TG 202
    // (a new header): not played, and the followed call over
    rx r(1, TG); tx t;
    lead_in(t);
    t.slot(0, header(0, false, TG, SRC));
    t.voice(0, 2, false, TG, SRC);
    r.send(t);
    dv_stats const a = r.stats();
    t.slot(0, header(0, false, OTHER, 3001));
    t.voice(0, 3, false, OTHER, 3001);
    r.send(t);
    dv_stats const b = r.stats();
    check(a.voice_decoded > 0 && b.voice_decoded == a.voice_decoded,
          "followed TG 101, the slot then TG 202's (terminator missed): not played (" +
          std::to_string(b.voice_decoded - a.voice_decoded) + " more)");
    check(b.call_serial != a.call_serial, "...and the followed call counted over");
  }

  { // The other slot's call isn't played by a receiver on slot 1
    rx r(1, 0); tx t;
    lead_in(t);
    t.slot(1, header(1, false, TG, SRC));
    t.voice(1, 3, false, TG, SRC);
    r.send(t);
    dv_stats const s = r.stats();
    check(s.voice_decoded == 0 && s.voice_muted > 0, "a call on slot 2, the receiver on slot 1: not played (" +
          std::to_string(s.voice_muted) + " muted)");
  }

  std::puts(failures ? "DMR state tests FAILED" : "DMR state tests passed");
  return failures != 0;
}
