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
// signal/radar_engine.hpp — Prototype signal-processing engine (v1)
// ==========================================================================
// The "v1" engine, equivalent to the initial prototype. It generates a
// superposition of sinusoids, optionally applies mixing with an IQ local
// oscillator plus a low-pass filter, and performs a 1-D FFT and peak
// detection:
//
//     signal source -> (optional IQ mixer + LPF) -> FFT -> peak detection
//
// [Positioning]
//   Full-scale radar processing (Range-Doppler-Angle) is handled by the
//   processing/ module. This engine is a minimal, educational implementation
//   for experiencing the whole path from "a single sinusoid to peak detection"
//   end to end. The header hides internal state via PIMPL, so adding buffers or
//   parameters in the future requires no recompilation on the user's side.
// ==========================================================================

#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <vector>

#include "radarcore/core/types.hpp"
#include "radarcore/dsp/fft.hpp"

namespace radarcore::signal {

/// Description of one synthetic sinusoidal source.
struct SignalSource {
    float freq_hz       = 0.0f;
    float amplitude     = 1.0f;
    float offset        = 0.0f;
    float phase_deg     = 0.0f;
};

/// Configuration for `RadarEngine`.
///
/// This is the "v1" engine that mirrors the original 005/006 prototype:
/// it generates a sum of sinusoids, optionally mixes with an IQ local
/// oscillator and low-pass filters the IQ signal, then runs a 1D FFT and
/// peak detection.
///
/// Real radar processing (Range-Doppler-Angle) lives in the `processing/`
/// module starting at v0.2.
struct EngineConfig {
    float   period_s         = 1e-6f;  ///< sample period [s]
    int     window_size      = 4096;   ///< samples per frame
    int     zero_pad         = 1;      ///< zero-padding factor for FFT
    float   base_freq_hz     = 100.0f; ///< IQ local-oscillator frequency
    bool    iq_mix           = false;  ///< enable IQ mixing
    float   cutoff_freq_hz   = 50.0f;  ///< LPF cutoff for IQ
    bool    iq_filter        = false;  ///< apply LPF to IQ
    int     max_peaks        = 10;     ///< upper bound for peak detector
    std::vector<SignalSource> sources; ///< arbitrary number of sources

    [[nodiscard]] int fft_size() const noexcept { return window_size * zero_pad; }
};

/// 1D signal-processing engine: sinusoids -> (optional IQ mix + LPF) -> FFT
/// -> peak detection.
///
/// Designed so that the same engine can be driven from a CLI tool, a Python
/// binding or the C ABI without any change in API surface.
class RadarEngine {
public:
    RadarEngine();
    explicit RadarEngine(EngineConfig cfg);
    ~RadarEngine();

    // Movable, non-copyable -- holds an FFT cache that is expensive to copy.
    RadarEngine(const RadarEngine&)            = delete;
    RadarEngine& operator=(const RadarEngine&) = delete;
    RadarEngine(RadarEngine&&) noexcept;
    RadarEngine& operator=(RadarEngine&&) noexcept;

    void set_config(EngineConfig cfg);
    [[nodiscard]] const EngineConfig& config() const noexcept;

    /// Generate the time-domain signal according to the current config.
    void generate_signal();

    /// Run FFT and peak detection on the generated signal.
    /// Must be called after `generate_signal()`.
    void run_fft();

    // Output accessors -----------------------------------------------------
    [[nodiscard]] std::span<const float> signal_time() const noexcept;
    [[nodiscard]] std::span<const float> signal_amp()  const noexcept;
    [[nodiscard]] std::span<const float> i_data()      const noexcept;
    [[nodiscard]] std::span<const float> q_data()      const noexcept;

    [[nodiscard]] std::span<const float> fft_freq()    const noexcept;
    [[nodiscard]] std::span<const float> fft_amp()     const noexcept;

    [[nodiscard]] std::span<const std::uint32_t> peak_positions() const noexcept;

    // Noise-floor controls -------------------------------------------------
    void set_noise_floor_threshold(double t) noexcept;
    [[nodiscard]] double noise_floor_threshold() const noexcept;
    void set_noise_floor_data(std::span<const float> data);
    [[nodiscard]] std::vector<float> noise_floor_curve() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace radarcore::signal
