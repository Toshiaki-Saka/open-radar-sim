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
// signal/fmcw_chirp.hpp — FMCW chirp model
// ==========================================================================
// A struct describing a linear FMCW (Frequency-Modulated Continuous Wave)
// chirp. It models the standard fast-chirp scheme of automotive mmWave radar.
//
// [FMCW fundamentals]
//   A single chirp is a "ramp" whose frequency increases linearly from the
//   start frequency f0 to f0 + bandwidth over chirp_time. Mixing the received
//   echo with the transmitted chirp ("dechirping") yields a beat frequency
//   corresponding to the range R and radial velocity v:
//       f_beat = (2 * slope * R) / c  +  2 * v / lambda
//   where slope = bandwidth / chirp_time, c is the speed of light, and
//   lambda = c / f_center. In addition, the phase advances by
//   2*pi * 2v/lambda * chirp_period between each of the num_chirps chirps,
//   which is recovered as velocity by the Doppler FFT.
//
// [Reference] TI TIDEP-01034 Table 2-1 "Chirp configuration", and the FMCW
// discussion in automotive-radar literature.
// ==========================================================================

#pragma once

#include "radarcore/core/types.hpp"

namespace radarcore::signal {

/// Description of a linear FMCW (Frequency-Modulated Continuous Wave) chirp.
///
/// The simulator follows the standard automotive-radar fast-chirp model:
/// every chirp is a linear ramp from `f0` to `f0 + bandwidth` over
/// `chirp_time`, sampled at `sample_rate`. After mixing the received echo
/// with the transmitted chirp ("dechirping"), the resulting beat tone has
/// frequency
///
///     f_beat = (2 * slope * R) / c   +   2 * v / lambda
///                 |                             |
///                 |                             +-- Doppler shift
///                 +-- range tone
///
/// where `slope = bandwidth / chirp_time`, `R` is the target range,
/// `v` is the radial velocity (closing positive), `c` is the speed of
/// light, and `lambda = c / f_center`.
///
/// Across `num_chirps` chirps, the per-chirp phase advances by
/// `2*pi * 2*v / lambda * chirp_period`, which a Doppler-FFT recovers.
struct FmcwChirp {
    double f0_hz         = 77.0e9;   ///< start frequency of one chirp
    double bandwidth_hz  = 1.0e9;    ///< swept bandwidth
    double chirp_time_s  = 50e-6;    ///< active chirp duration
    double chirp_period_s = 60e-6;   ///< chirp_time + idle/reset (>= chirp_time)
    double sample_rate_hz = 10e6;    ///< IF/ADC sample rate after dechirping
    int    num_chirps     = 128;     ///< chirps per frame
    int    num_samples    = 256;     ///< samples per chirp = sample_rate * chirp_time

    [[nodiscard]] double slope_hz_per_s() const noexcept {
        return bandwidth_hz / chirp_time_s;
    }
    [[nodiscard]] double f_center_hz() const noexcept {
        return f0_hz + 0.5 * bandwidth_hz;
    }
    [[nodiscard]] double wavelength_m() const noexcept {
        return kSpeedOfLight / f_center_hz();
    }

    /// Range axis spacing in metres per Range-FFT bin.
    /// Derived from f_beat = 2 * slope * R / c and bin_freq = fs / N_range.
    [[nodiscard]] double range_resolution_m() const noexcept {
        return kSpeedOfLight / (2.0 * bandwidth_hz);
    }
    /// Maximum unambiguous range. Set by the IF Nyquist limit fs/2.
    /// Derived from f_beat_max = fs/2 = 2 * slope * R_max / c.
    [[nodiscard]] double max_range_m() const noexcept {
        return 0.5 * sample_rate_hz * kSpeedOfLight / (2.0 * slope_hz_per_s());
    }

    /// Velocity axis spacing in m/s per Doppler-FFT bin.
    [[nodiscard]] double velocity_resolution_mps() const noexcept {
        return wavelength_m() / (2.0 * num_chirps * chirp_period_s);
    }
    /// Maximum unambiguous (one-sided) velocity.
    [[nodiscard]] double max_velocity_mps() const noexcept {
        return wavelength_m() / (4.0 * chirp_period_s);
    }
};

}  // namespace radarcore::signal
