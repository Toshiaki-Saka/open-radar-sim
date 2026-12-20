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
// core/types.hpp — project-wide basic types and physical constants
// ==========================================================================
// Defines the minimal "foundation" shared across the whole library. Only the
// constants and types referenced by multiple modules are placed here, keeping
// this file from growing unwieldy.
//
// [What it provides]
//   - Physical constants : speed of light kSpeedOfLight, pi kPi, degree/radian
//                          conversion factors
//   - Complex types      : complexd / complexf — the standard sample types for
//                          the entire DSP pipeline
//   - Detection : the "detection" struct that radar signal processing emits per
//                 frame. It is the common interface connecting the tracking side
//                 with the signal/scene synthesis side, and holds range, Doppler
//                 velocity, azimuth angle, and SNR.
//   - FftNorm   : the FFT normalisation convention (matches NumPy's norm argument)
//
// [Position in the radar processing pipeline]
//   Chirp transmission -> IQ reception -> Range/Doppler/Angle FFT -> CFAR
//   detection -> clustering -> tracking (Tracker): a common definition referenced
//   by every stage of this flow (corresponding to Fig. 2-4 "BSD processing data
//   path" in TI TIDEP-01034).
// ==========================================================================

#pragma once

#include <complex>
#include <cstdint>
#include <numbers>
#include <vector>

namespace radarcore {

/// Speed of light in vacuum [m/s]. Standard value used across the project.
inline constexpr double kSpeedOfLight = 299'792'458.0;

/// Convenience constants.
inline constexpr double kPi      = std::numbers::pi_v<double>;
inline constexpr double kTwoPi   = 2.0 * kPi;
inline constexpr double kDegToRad = kPi / 180.0;
inline constexpr double kRadToDeg = 180.0 / kPi;

/// Standard complex sample type used throughout the DSP pipeline.
using complexd = std::complex<double>;
using complexf = std::complex<float>;

/// How far an angle estimate can be trusted, from its expected standard
/// deviation and the quality of the model fit.
enum class AngleConfidence {
    None,     ///< not estimated
    Low,
    MidLow,
    MidHigh,
    High,
};

/// A "detection" is what a radar processing pipeline emits per frame, before
/// any tracker is applied. Used as the common interface between the
/// scene/signal-synthesis side and the tracking side.
struct Detection {
    double range_m{};      ///< slant range [m]
    double doppler_mps{};  ///< radial velocity [m/s], positive = approaching
    double azimuth_rad{};  ///< azimuth angle [rad], 0 = boresight
    double elevation_rad{};///< elevation angle [rad], 0 = boresight (optional)
    double snr_db{};       ///< signal-to-noise ratio [dB]
    double timestamp_s{};  ///< frame timestamp [s]
    AngleConfidence azimuth_confidence{AngleConfidence::None};
    AngleConfidence elevation_confidence{AngleConfidence::None};
};

/// FFT normalisation conventions. Matches NumPy's `norm` argument.
///
///  - Backward: forward unscaled, inverse divides by N (scipy / FFTW default)
///  - Forward : forward divides by N, inverse unscaled
///  - Ortho   : both divide by sqrt(N)  (energy-preserving)
enum class FftNorm {
    Backward,
    Forward,
    Ortho,
};

}  // namespace radarcore
