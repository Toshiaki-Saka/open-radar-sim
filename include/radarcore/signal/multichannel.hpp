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
// signal/multichannel.hpp — Multi-channel IQ cube and target specification
// ==========================================================================
// A module for analytically synthesising the IQ data of a radar with multiple
// receive antennas (ULA: uniform linear array).
//
// [What it provides]
//   - TargetSpec : The "ground truth" of a single target as seen by the radar
//                  at frame start. Holds range, radial velocity, azimuth, and
//                  RCS (radar cross section).
//   - UlaConfig  : A description of the receive antenna array (number of
//                  channels and element spacing in units of lambda). An element
//                  spacing of 0.5*lambda is standard and can observe +/-90
//                  degrees without aliasing.
//   - IqCube     : A 4-D IQ buffer of [Nrx][Nchirp][Nsample] (complex float).
//
// [Role]
//   Synthesises IQ samples theoretically from a target's range, velocity, and
//   angle without running an actual physics simulation. This allows
//   Range-Doppler-Angle processing to be verified in a form close to real
//   data. In v0.4 the ray-tracing scene generator will fill the same
//   TargetSpec, replacing it with a more physical input.
//   Using multiple receive antennas and combining the data improves the
//   accuracy of the feature points (peak values) (corresponds to "Radar
//   information content and FFT" in the automotive-radar literature).
// ==========================================================================

#pragma once

#include <cstddef>
#include <span>
#include <string>
#include <vector>

#include "radarcore/core/types.hpp"
#include "radarcore/signal/fmcw_chirp.hpp"

namespace radarcore::signal {

/// One target as seen by the radar at frame start.
///
/// This is the analytical "ground truth" used to synthesise IQ samples
/// without doing actual physics. The ray-tracing scene generator
/// (`radarcore::scene`) will fill the same struct in v0.4.
struct TargetSpec {
    double      range_m       = 50.0;   ///< slant range to target
    double      velocity_mps  = 0.0;    ///< radial velocity, +ve = approaching
    double      azimuth_rad   = 0.0;    ///< boresight = 0 rad
    double      rcs_m2        = 1.0;    ///< radar cross section, used as gain
    std::string name;
    double      elevation_rad = 0.0;    ///< horizon = 0 rad, +ve = up
};

/// Description of the receive array: a uniform linear array (ULA), or a
/// uniform rectangular array (URA) when `num_elevation` > 1.
///
/// Channels are ordered with azimuth running fastest:
///     channel = elevation_index * num_rx + azimuth_index
struct UlaConfig {
    int    num_rx        = 4;          ///< receive channels
    double element_spacing_lambda = 0.5;///< d / lambda; 0.5 = standard
    int    num_elevation = 1;           ///< vertical rows; 1 = azimuth-only ULA
    double elevation_spacing_lambda = 0.5;///< vertical d / lambda

    [[nodiscard]] int num_channels() const noexcept {
        return num_rx * num_elevation;
    }
};

/// 4-D IQ buffer in [Nrx][Nchirp][Nsample] order, complex float.
///
/// We store row-major as a flat vector of complexd to avoid nested vector
/// indirection; helper `at()` does the index math. Range-FFT consumes
/// rows of length `num_samples`; Doppler-FFT consumes columns of length
/// `num_chirps` (per Range bin); Angle-FFT consumes the channel dimension.
class IqCube {
public:
    IqCube() = default;
    IqCube(int n_rx, int n_chirp, int n_sample)
        : nrx_{n_rx}, nchirp_{n_chirp}, nsample_{n_sample}
        , data_(static_cast<std::size_t>(n_rx) *
                static_cast<std::size_t>(n_chirp) *
                static_cast<std::size_t>(n_sample),
                complexd{0.0, 0.0}) {}

    [[nodiscard]] int num_rx()      const noexcept { return nrx_; }
    [[nodiscard]] int num_chirps()  const noexcept { return nchirp_; }
    [[nodiscard]] int num_samples() const noexcept { return nsample_; }

    [[nodiscard]] complexd&       at(int rx, int chirp, int sample) noexcept {
        return data_[index(rx, chirp, sample)];
    }
    [[nodiscard]] const complexd& at(int rx, int chirp, int sample) const noexcept {
        return data_[index(rx, chirp, sample)];
    }

    /// Flat access (size = num_rx * num_chirps * num_samples).
    [[nodiscard]] std::span<complexd>       data()       noexcept { return data_; }
    [[nodiscard]] std::span<const complexd> data() const noexcept { return data_; }

    void clear() noexcept {
        std::fill(data_.begin(), data_.end(), complexd{0.0, 0.0});
    }

private:
    [[nodiscard]] std::size_t index(int rx, int chirp, int sample) const noexcept {
        return  (static_cast<std::size_t>(rx)    * static_cast<std::size_t>(nchirp_)
              +  static_cast<std::size_t>(chirp))* static_cast<std::size_t>(nsample_)
              +  static_cast<std::size_t>(sample);
    }

    int nrx_{0}, nchirp_{0}, nsample_{0};
    std::vector<complexd> data_;
};

/// Analytical synthesiser: produces dechirped (beat-frequency) IQ for a
/// sum of point targets, on a ULA with `num_rx` channels.
///
/// "Dechirped" means the output is the IF (intermediate-frequency) signal
/// you would see *after* mixing the receive signal with the transmitted
/// chirp. This is what an FMCW radar's ADC sees in practice, so the
/// downstream Range/Doppler/Angle FFTs can run on it directly.
///
/// Per (rx, chirp, sample) the output for one target is
///
///     s(rx, m, n) = A * exp(j * 2*pi * (
///                       f_beat * n / fs                          // range tone
///                     + 2 * v / lambda * m * Tc                  // Doppler tone
///                     + d * sin(theta) / lambda * rx ))          // array
///
/// For a target at elevation phi on a URA the array term becomes
///     d_az * cos(phi) * sin(theta) / lambda * k + d_el * sin(phi) / lambda * l
/// for the element in column k and row l.
///
/// summed over targets, where Tc = chirp_period_s and fs = sample_rate_hz.
class FmcwSynthesizer {
public:
    void set_chirp(const FmcwChirp& chirp) noexcept { chirp_ = chirp; }
    void set_array(const UlaConfig& ula)   noexcept { ula_   = ula;   }

    [[nodiscard]] const FmcwChirp& chirp() const noexcept { return chirp_; }
    [[nodiscard]] const UlaConfig& array() const noexcept { return ula_;   }

    /// Render `targets` into a fresh IqCube and return it.
    [[nodiscard]] IqCube synthesise(std::span<const TargetSpec> targets) const;

    /// Add complex Gaussian noise of standard deviation `sigma` to every
    /// element. Pass 0.0 to skip. The RNG is seeded from `seed` so the
    /// output is reproducible.
    static void add_white_noise(IqCube& cube, double sigma, std::uint64_t seed);

private:
    FmcwChirp chirp_{};
    UlaConfig ula_{};
};

}  // namespace radarcore::signal
