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
// processing/cfar.hpp — 2次元 CA-CFAR 検出器
// ==========================================================================
// セル平均型 CFAR(Cell-Averaging Constant False Alarm Rate)検出器。
// Range-Doppler マップから、ノイズ・クラッタに埋もれた真の目標を切り出す。
//
// 【CFAR の原理】
//   固定しきい値では、雨・路面など環境でノイズ床が変動すると誤警報や検出漏れが
//   起きる。CA-CFAR は注目セル(CUT)の周囲の「トレーニングセル」の平均から
//   局所的なノイズ電力を推定し、「ノイズ推定値 × しきい係数」を超えたセルだけを
//   検出とする。CUT のすぐ隣には「ガードセル」を置き、目標自身のエネルギーが
//   ノイズ推定に漏れ込むのを防ぐ。これにより誤警報率(False Alarm Rate)を
//   環境によらず一定に保てる。
//
//       トレーニング | ガード | CUT | ガード | トレーニング
//
// 【対応】 TI TIDEP-01034 図2-4 の CFAR DPU(距離・ドップラー両次元での検出)。
// ==========================================================================

#pragma once

#include <span>
#include <vector>

namespace radarcore::processing {

/// Configuration for a 2D Cell-Averaging CFAR detector.
///
/// A CA-CFAR estimates the local noise power by averaging "training" cells
/// surrounding the cell under test (CUT), excluding a "guard band" close
/// to it. A detection is declared when the CUT magnitude exceeds the
/// average by `threshold_factor`.
///
///         training | guard | CUT | guard | training
///         ─────────┼───────┼─────┼───────┼─────────
///                  ◀── train ──▶
struct CfarConfig {
    int    train_doppler{4};   ///< training cells on each side along Doppler
    int    train_range  {8};   ///< training cells on each side along Range
    int    guard_doppler{2};   ///< guard cells on each side along Doppler
    int    guard_range  {4};   ///< guard cells on each side along Range
    double threshold_factor{4.0};  ///< multiplier applied to noise estimate
};

/// One detection from CA-CFAR (in bin coordinates, before axis conversion).
struct CfarDetection {
    int    doppler_bin{};
    int    range_bin{};
    double magnitude{};
    double noise_estimate{};
    double snr_linear{};       ///< magnitude / noise_estimate
};

/// Run 2D CA-CFAR on a magnitude map of shape [num_doppler][num_range],
/// stored row-major.
///
/// Detections are reported in arbitrary order (typically scan order).
/// Cells too close to the boundary to fit a full training window are
/// skipped.
[[nodiscard]] std::vector<CfarDetection>
ca_cfar_2d(std::span<const double> magnitude,
           int num_doppler, int num_range,
           const CfarConfig& cfg);

}  // namespace radarcore::processing
