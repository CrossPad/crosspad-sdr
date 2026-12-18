// SPDX-License-Identifier: GPL-3.0-or-later
/**
 * @file sdr_radio_sim.cpp
 * @brief The receiver for the simulator and the browser twin: no radio there,
 *        so sdr_radio.h is answered from a model of the 2.4 GHz band.
 *
 * Three Wi-Fi networks on channels 1, 6 and 11 (20 MHz wide, each on the air
 * part of the time), a Bluetooth-like hopper (1 MHz, a new channel every
 * spectrum) and a noise floor. The spectrum follows the LO, the sample rate,
 * the gain and the averaging the app sets, so every chip does what it does on
 * the board; what is received is made up. No thread: a spectrum is worked out
 * when the app reads, 20 a second by the clock.
 */

#include "sdr_radio.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

namespace {

constexpr uint32_t kRateHz[SDR_RATE_COUNT] = {16000000u, 40000000u, 80000000u};
constexpr unsigned kSpectraPerS = 20;
constexpr unsigned kGainMax = 60;
constexpr int kAgcGain = 34;
constexpr double kFloorDb = -96.0;   // per bin, at the AGC's gain

struct Net { double centreMhz; double levelDb; double duty; uint32_t salt; };
constexpr Net kNets[] = {
    {2412.0, -52.0, 0.55, 0x1F3Du},
    {2437.0, -44.0, 0.80, 0x7A11u},
    {2462.0, -61.0, 0.35, 0xC0DEu},
};

sdr_settings_t s_set{2440, SDR_RATE_40M, -1, 0, 1};
bool s_running = false;
bool s_stopped = true;
uint32_t s_rng = 0x2545F491u;

uint32_t rnd() { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 17; s_rng ^= s_rng << 5; return s_rng; }
double uniform() { return (rnd() >> 8) * (1.0 / 16777216.0); }
/// Roughly normal, unit variance.
double gauss() { return (uniform() + uniform() + uniform() + uniform() - 2.0) * 1.7320508; }
uint32_t hash(uint32_t x) { x ^= x >> 16; x *= 0x7FEB352Du; x ^= x >> 15; x *= 0x846CA68Bu; x ^= x >> 16; return x; }

uint32_t seqNow() {
    using namespace std::chrono;
    static const steady_clock::time_point t0 = steady_clock::now();
    return static_cast<uint32_t>(duration_cast<milliseconds>(steady_clock::now() - t0).count() * kSpectraPerS / 1000) + 1;
}

int gainIndex() { return s_set.gain < 0 ? kAgcGain : s_set.gain; }
double gainDb() { return (gainIndex() - kAgcGain) * 0.75; }

/// A network is on the air in runs of a few spectra: one decision per run.
bool onAir(const Net& n, uint32_t seq) { return (hash((seq / 3) * 2654435761u + n.salt) & 0xFFFF) < n.duty * 65536.0; }
double hopperMhz(uint32_t seq) { return 2402.0 + (hash(seq * 40503u + 77u) % 79u); }

}  // namespace

extern "C" bool sdr_radio_start(const sdr_settings_t* s) {
    if (s) s_set = *s;
    s_running = true;
    s_stopped = false;
    return true;
}

extern "C" void sdr_radio_set(const sdr_settings_t* s) { if (s) s_set = *s; }
extern "C" void sdr_radio_stop(void) { s_running = false; s_stopped = true; }
extern "C" bool sdr_radio_stopped(void) { return s_stopped; }
extern "C" void sdr_radio_set_peak_log(bool) {}
extern "C" unsigned sdr_radio_gain_max(void) { return s_running ? kGainMax : 0; }
extern "C" uint32_t sdr_radio_rate_hz(uint8_t rate) { return rate < SDR_RATE_COUNT ? kRateHz[rate] : 0; }

extern "C" bool sdr_radio_read(uint32_t seen_seq, int16_t* out, sdr_status_t* st) {
    if (!s_running) return false;
    const uint32_t seq = seqNow();
    if (seq == seen_seq) return false;
    const uint8_t rate = s_set.rate < SDR_RATE_COUNT ? s_set.rate : SDR_RATE_40M;
    const double spanMhz = kRateHz[rate] / 1e6, binMhz = spanMhz / SDR_BINS;
    const double jitter = 5.5 / std::sqrt(static_cast<double>(std::max<uint8_t>(s_set.average, 1)));
    // the analog filter: its edges fall off past half its width
    const double halfBw = s_set.bandwidth_mhz ? s_set.bandwidth_mhz / 2.0 : spanMhz;
    bool air[sizeof(kNets) / sizeof(kNets[0])];
    for (size_t k = 0; k < sizeof(air); ++k) air[k] = onAir(kNets[k], seq);
    const double hop = hopperMhz(seq);
    for (unsigned b = 0; b < SDR_BINS; ++b) {
        const double off = (static_cast<double>(b) - SDR_BINS / 2) * binMhz, f = s_set.freq_mhz + off;
        double p = std::pow(10.0, kFloorDb / 10.0);
        for (size_t k = 0; k < sizeof(air); ++k) {
            if (!air[k]) continue;
            const double d = std::fabs(f - kNets[k].centreMhz);
            // OFDM: flat over 16.6 MHz, then its skirt
            const double shape = d <= 8.3 ? 0.0 : -(d - 8.3) * 9.0;
            if (shape > -60.0) p += std::pow(10.0, (kNets[k].levelDb + shape) / 10.0);
        }
        const double dh = std::fabs(f - hop);
        if (dh < 3.0) p += std::pow(10.0, (-58.0 - dh * dh * 14.0) / 10.0);
        double db = 10.0 * std::log10(p) + gainDb() + gauss() * jitter;
        const double past = std::fabs(off) - halfBw;
        if (past > 0.0) db -= past * 4.0;
        out[b] = static_cast<int16_t>(std::lround(std::clamp(db, -120.0, 0.0) * 10.0));
    }
    if (st) {
        st->seq = seq;
        st->rate_hz = kRateHz[rate];
        st->freq_mhz = s_set.freq_mhz;
        st->gain_index = static_cast<uint8_t>(gainIndex());
        st->spectra_per_s = kSpectraPerS;
        st->errors = 0;
    }
    return true;
}

extern "C" bool sdr_radio_read_iq(uint32_t* seen_seq, int16_t* iq) {
    if (!s_running || !seen_seq) return false;
    const uint32_t seq = seqNow();
    if (seq == *seen_seq) return false;
    *seen_seq = seq;
    // The strongest network inside the band sets the cloud; under it, the floor.
    const double span = kRateHz[s_set.rate < SDR_RATE_COUNT ? s_set.rate : SDR_RATE_40M] / 2e6;
    double amp = 14.0;
    for (const Net& n : kNets) {
        if (onAir(n, seq) && std::fabs(n.centreMhz - s_set.freq_mhz) < span + 8.0)
            amp = std::max(amp, 512.0 * std::pow(10.0, (n.levelDb + 26.0) / 20.0));
    }
    amp *= std::pow(10.0, gainDb() / 20.0);
    for (unsigned k = 0; k < SDR_IQ_POINTS * 2; ++k)
        iq[k] = static_cast<int16_t>(std::clamp(gauss() * amp, -512.0, 511.0));
    return true;
}
