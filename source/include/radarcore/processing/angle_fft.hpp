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
// processing/angle_fft.hpp — 角度推定(Angle-FFT)
// ==========================================================================
// Range-Doppler マップ上の特定セルにおける受信アンテナ間の位相差から、
// 目標の到来角(方位角)を推定する。
//
// 【原理】
//   等間隔リニアアレイ(ULA)では、目標が正面からずれるほど、隣り合う受信
//   アンテナに届くエコーの位相が一定量ずつずれる。この位相勾配を受信チャネル
//   方向に FFT すると、ピーク位置が到来角に対応する。n_angle_fft をアンテナ数
//   より大きくとるとゼロ詰めとなり、角度スペクトルが滑らかになる(分解能自体は
//   アレイ開口で決まる)。素子間隔 0.5λ なら ±90 度をエイリアスなしで覆える。
//
// 【対応】 TI TIDEP-01034 図2-4 AoA2D DPU の Angle FFT 部分。
// ==========================================================================

#pragma once

#include <cstddef>
#include <span>
#include <vector>

#include "radarcore/core/types.hpp"
#include "radarcore/processing/range_doppler.hpp"
#include "radarcore/signal/multichannel.hpp"

namespace radarcore::processing {

/// Result of an Angle-FFT at a single (range_bin, doppler_bin) cell.
struct AngleSpectrum {
    /// `azimuth_rad[i]` corresponds to spectrum bin `i`. Values cover the
    /// full -pi/2 .. +pi/2 range in monotonically-increasing order so that
    /// the consumer can plot or peak-pick directly.
    std::vector<double> azimuth_rad;
    std::vector<double> magnitude;
};

/// Run an Angle-FFT on the rx vector at one (range, doppler) cell of a
/// Range-Doppler map.
///
/// `n_angle_fft` is the FFT length used for angle estimation. Make it a
/// power of two and >= num_rx; the extra bins act as zero-padding which
/// produces a smoother angular spectrum without changing the underlying
/// resolution. `array.element_spacing_lambda` controls the angular range:
/// at the standard 0.5 it covers exactly +-90 degrees with no aliasing.
[[nodiscard]] AngleSpectrum angle_fft_at_cell(const RangeDopplerMap& rdm,
                                              const signal::UlaConfig& array,
                                              int range_bin,
                                              int doppler_bin,
                                              int n_angle_fft = 64);

/// Convenience: pick the highest-magnitude angle from an `AngleSpectrum`.
[[nodiscard]] double peak_azimuth_rad(const AngleSpectrum& spec) noexcept;

}  // namespace radarcore::processing
