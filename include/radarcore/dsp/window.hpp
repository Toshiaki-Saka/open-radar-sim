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
// dsp/window.hpp — window functions (side-lobe suppression)
// ==========================================================================
// A set of standard window functions used for FFT side-lobe control and pulse
// compression. Provides Hann / Hamming / Blackman / Blackman-Harris.
//
// [Why windows are needed]
//   Taking the FFT of a finite-length signal as-is spreads the skirts (side
//   lobes) of strong reflections due to the rectangular window, which can bury
//   nearby weak targets. Multiplying the signal by a window function lowers the
//   side lobes; the main lobe broadens slightly, but the detectability of weak
//   targets improves. It is a fundamental tool for trading off range resolution
//   against dynamic range.
//
// [Reference] F. Harris, "On the use of windows for harmonic analysis with the
//             DFT", Proc. IEEE, 1978.
// ==========================================================================

#pragma once

#include <cstddef>
#include <vector>

namespace radarcore::dsp {

/// Standard window functions used for radar pulse compression and FFT
/// side-lobe control.
///
/// All functions return a length-N window with the conventional definition,
/// so multiplying a length-N input element-wise by the window is the standard
/// "apply the window" step.
///
/// References:
///   - F. Harris, "On the use of windows for harmonic analysis with the DFT",
///     Proc. IEEE, 1978.
std::vector<double> hann(std::size_t n);
std::vector<double> hamming(std::size_t n);
std::vector<double> blackman(std::size_t n);
std::vector<double> blackman_harris(std::size_t n);

}  // namespace radarcore::dsp
