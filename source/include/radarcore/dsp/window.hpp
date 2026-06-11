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
// dsp/window.hpp — 窓関数(サイドローブ抑圧)
// ==========================================================================
// FFT のサイドローブ制御・パルス圧縮に用いる標準的な窓関数群。
// Hann / Hamming / Blackman / Blackman-Harris を提供する。
//
// 【なぜ窓が必要か】
//   有限長の信号をそのまま FFT すると、矩形窓の影響で強い反射の裾(サイドローブ)
//   が広がり、近くにある弱い目標を覆い隠してしまう。窓関数を信号に乗じることで
//   サイドローブを下げ、メインローブはわずかに広がるが弱い目標の検出性が向上する。
//   距離分解能とダイナミックレンジのトレードオフを調整するための基本ツール。
//
// 【参考】 F. Harris, "On the use of windows for harmonic analysis with the
//          DFT", Proc. IEEE, 1978.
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
