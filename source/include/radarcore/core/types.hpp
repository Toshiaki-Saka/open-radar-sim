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
// core/types.hpp — プロジェクト共通の基本型・物理定数
// ==========================================================================
// ライブラリ全体で共有する最小限の「土台」を定義する。複数のモジュールから
// 参照される定数・型のみをここに置き、肥大化させない方針とする。
//
// 【提供するもの】
//   - 物理定数  : 光速 kSpeedOfLight、円周率 kPi、度⇔ラジアン変換係数
//   - 複素数型  : complexd / complexf — DSP パイプライン全体の標準サンプル型
//   - Detection : レーダー信号処理が 1 フレームごとに出力する「検出」の構造体。
//                 追跡(tracking)側と信号合成(signal/scene)側をつなぐ共通
//                 インターフェイスであり、距離・ドップラー速度・方位角・SNR を持つ。
//   - FftNorm   : FFT の正規化規約(NumPy の norm 引数に対応)
//
// 【レーダー処理パイプラインでの位置づけ】
//   チャープ送信 → IQ 受信 → Range/Doppler/Angle FFT → CFAR 検出 →
//   クラスタリング → 追跡(Tracker)、という一連の流れ(TI TIDEP-01034 図2-4
//   「BSD 処理データパス」に対応)の全段から参照される共通定義。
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
