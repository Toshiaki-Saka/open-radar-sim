// Copyright 2026 The open-radar-sim authors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
// ==========================================================================
// signal/radar_engine.cpp — prototype engine implementation
// ==========================================================================
// Implementation of signal/radar_engine.hpp. It holds the PIMPL internal
// state and runs the pipeline: signal generation ->
// (optional IQ mixing + LPF) -> FFT -> peak detection.
// ==========================================================================

#include "radarcore/signal/radar_engine.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "radarcore/dsp/filter.hpp"
#include "radarcore/dsp/fft.hpp"
#include "radarcore/signal/generator.hpp"

namespace radarcore::signal {

// PIMPL: keeps headers lean and lets us add fields without ABI breakage.
struct RadarEngine::Impl {
    EngineConfig cfg;

    std::vector<float>  signal_time;
    std::vector<float>  signal_amp;
    std::vector<double> fft_re;
    std::vector<double> fft_im;
    std::vector<float>  i_data;
    std::vector<float>  q_data;

    std::vector<float>  fft_freq;
    std::vector<float>  fft_amp;

    std::vector<double> noise_floor;
    double              noise_threshold{0.1};

    std::vector<std::uint32_t> peak_positions;

    dsp::FFT fft{FftNorm::Forward};   // forward = 1/N normalisation
                                      // (matches the original 005/006 prototype)

    void allocate_buffers();
    void run_generate();
    void run_fft();
};

void RadarEngine::Impl::allocate_buffers() {
    const int ws  = cfg.window_size;
    const int fs  = cfg.fft_size();
    const int hfs = fs / 2;

    signal_time.assign(static_cast<std::size_t>(ws), 0.0f);
    signal_amp .assign(static_cast<std::size_t>(ws), 0.0f);

    fft_re.assign(static_cast<std::size_t>(fs), 0.0);
    fft_im.assign(static_cast<std::size_t>(fs), 0.0);
    i_data.assign(static_cast<std::size_t>(fs), 0.0f);
    q_data.assign(static_cast<std::size_t>(fs), 0.0f);

    fft_freq.assign(static_cast<std::size_t>(hfs), 0.0f);
    fft_amp .assign(static_cast<std::size_t>(hfs), 0.0f);

    if (static_cast<int>(noise_floor.size()) != hfs) {
        // Noise floor lives in the same coordinate system as fft_amp
        // (positive-frequency half), not the full bilateral spectrum.
        noise_floor.assign(static_cast<std::size_t>(hfs), 1.0);
    }
}

void RadarEngine::Impl::run_generate() {
    const int ws = cfg.window_size;
    const double Ts = static_cast<double>(cfg.period_s);

    std::fill(fft_re.begin(), fft_re.end(), 0.0);
    std::fill(fft_im.begin(), fft_im.end(), 0.0);
    std::fill(i_data.begin(), i_data.end(), 0.0f);
    std::fill(q_data.begin(), q_data.end(), 0.0f);

    // Sources --------------------------------------------------------------
    std::vector<SineGenerator> gens;
    gens.reserve(cfg.sources.size());
    for (const auto& s : cfg.sources) {
        gens.emplace_back(SineGenerator::Params{
            .freq_hz   = s.freq_hz,
            .amplitude = s.amplitude,
            .offset    = s.offset,
            .phase_deg = s.phase_deg,
            .period_s  = Ts,
        });
    }

    // IQ local oscillator (for optional mixing) ----------------------------
    // Quadrature local oscillator. Using +90 deg on the Q channel makes the
    // mixer act as multiplication by exp(+j*omega_LO*t), so the difference
    // component (signal - LO) lands on the positive side of the spectrum,
    // matching the usual FMCW baseband convention.
    SineGenerator i_lo(SineGenerator::Params{
        .freq_hz = cfg.base_freq_hz, .amplitude = 1.0, .phase_deg =   0.0,
        .period_s = Ts });
    SineGenerator q_lo(SineGenerator::Params{
        .freq_hz = cfg.base_freq_hz, .amplitude = 1.0, .phase_deg =  90.0,
        .period_s = Ts });

    dsp::BiquadFilter lpf_i, lpf_q;
    if (cfg.iq_mix && cfg.iq_filter) {
        lpf_i.set_low_pass(cfg.cutoff_freq_hz, 1.0, Ts);
        lpf_q.set_low_pass(cfg.cutoff_freq_hz, 1.0, Ts);
    }

    for (int i = 0; i < ws; ++i) {
        signal_time[static_cast<std::size_t>(i)] = static_cast<float>(i * Ts);

        double sum = 0.0;
        for (auto& g : gens) sum += g.next();
        signal_amp[static_cast<std::size_t>(i)] = static_cast<float>(sum);

        if (!cfg.iq_mix) {
            fft_re[static_cast<std::size_t>(i)] = sum;
            fft_im[static_cast<std::size_t>(i)] = 0.0;
        } else {
            const double ii = sum * i_lo.next();
            const double qq = sum * q_lo.next();
            if (cfg.iq_filter) {
                fft_re[static_cast<std::size_t>(i)] = lpf_i.process(ii);
                fft_im[static_cast<std::size_t>(i)] = lpf_q.process(qq);
            } else {
                fft_re[static_cast<std::size_t>(i)] = ii;
                fft_im[static_cast<std::size_t>(i)] = qq;
            }
        }
    }

    const int fs = cfg.fft_size();
    for (int i = 0; i < fs; ++i) {
        i_data[static_cast<std::size_t>(i)] = static_cast<float>(fft_re[static_cast<std::size_t>(i)]);
        q_data[static_cast<std::size_t>(i)] = static_cast<float>(fft_im[static_cast<std::size_t>(i)]);
    }
}

void RadarEngine::Impl::run_fft() {
    const int fs  = cfg.fft_size();
    const int hfs = fs / 2;
    const double Ts = static_cast<double>(cfg.period_s);

    std::vector<double> x(fft_re);
    std::vector<double> y(fft_im);
    fft.forward(x, y);

    for (int i = 0; i < hfs; ++i) {
        fft_freq[static_cast<std::size_t>(i)] =
            static_cast<float>(static_cast<double>(i) / (Ts * fs));

        const double mag = std::sqrt(x[static_cast<std::size_t>(i)] * x[static_cast<std::size_t>(i)]
                                   + y[static_cast<std::size_t>(i)] * y[static_cast<std::size_t>(i)]);
        // Note: forward normalisation already divided by N=fs, so multiply
        // back the zero-pad factor so amplitudes are independent of zero_pad.
        fft_amp[static_cast<std::size_t>(i)] =
            static_cast<float>(mag * cfg.zero_pad);
    }

    std::vector<double> amp_d(fft_amp.begin(), fft_amp.end());
    peak_positions = dsp::find_peaks(amp_d, noise_floor, noise_threshold,
                                     static_cast<std::size_t>(cfg.max_peaks));
}

// =========================================================================
// Public RadarEngine surface
// =========================================================================

RadarEngine::RadarEngine() : impl_{std::make_unique<Impl>()} {
    impl_->cfg = EngineConfig{};
    // Defaults pick three sources well inside the FFT pass-band so that the
    // demo CLI shows recognisable peaks without the user having to think
    // about Nyquist. With the default 1 us sample period the Nyquist
    // frequency is 500 kHz; placing peaks at 100/300/700 kHz lets the user
    // see one alias (700 kHz folds to 300 kHz) which is a useful teaching
    // moment in itself.
    impl_->cfg.sources = {
        {100000.0f, 1.0f, 0.0f, 0.0f},
        {300000.0f, 0.5f, 0.0f, 0.0f},
        {700000.0f, 0.3f, 0.0f, 0.0f},
    };
    impl_->allocate_buffers();
}

RadarEngine::RadarEngine(EngineConfig cfg) : impl_{std::make_unique<Impl>()} {
    impl_->cfg = std::move(cfg);
    impl_->allocate_buffers();
}

RadarEngine::~RadarEngine() = default;
RadarEngine::RadarEngine(RadarEngine&&) noexcept            = default;
RadarEngine& RadarEngine::operator=(RadarEngine&&) noexcept = default;

void RadarEngine::set_config(EngineConfig cfg) {
    impl_->cfg = std::move(cfg);
    impl_->allocate_buffers();
}

const EngineConfig& RadarEngine::config() const noexcept { return impl_->cfg; }

void RadarEngine::generate_signal() { impl_->run_generate(); }
void RadarEngine::run_fft()         { impl_->run_fft();      }

std::span<const float> RadarEngine::signal_time() const noexcept { return impl_->signal_time; }
std::span<const float> RadarEngine::signal_amp()  const noexcept { return impl_->signal_amp;  }
std::span<const float> RadarEngine::i_data()      const noexcept { return impl_->i_data;      }
std::span<const float> RadarEngine::q_data()      const noexcept { return impl_->q_data;      }
std::span<const float> RadarEngine::fft_freq()    const noexcept { return impl_->fft_freq;    }
std::span<const float> RadarEngine::fft_amp()     const noexcept { return impl_->fft_amp;     }

std::span<const std::uint32_t> RadarEngine::peak_positions() const noexcept {
    return impl_->peak_positions;
}

void RadarEngine::set_noise_floor_threshold(double t) noexcept {
    impl_->noise_threshold = t;
}
double RadarEngine::noise_floor_threshold() const noexcept {
    return impl_->noise_threshold;
}

void RadarEngine::set_noise_floor_data(std::span<const float> data) {
    const std::size_t n = std::min(data.size(), impl_->noise_floor.size());
    for (std::size_t i = 0; i < n; ++i) {
        impl_->noise_floor[i] = static_cast<double>(data[i]);
    }
}

std::vector<float> RadarEngine::noise_floor_curve() const {
    const std::size_t hfs = static_cast<std::size_t>(impl_->cfg.fft_size() / 2);
    std::vector<float> out(hfs);
    for (std::size_t i = 0; i < hfs; ++i) {
        out[i] = static_cast<float>(impl_->noise_threshold * impl_->noise_floor[i]);
    }
    return out;
}

}  // namespace radarcore::signal
