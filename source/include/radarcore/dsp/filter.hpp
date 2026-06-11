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
// dsp/filter.hpp — 双二次(biquad)IIR フィルタ
// ==========================================================================
// 直接形 I の双二次(2 次 IIR)フィルタ。係数設計は Audio EQ Cookbook
// (R. Bristow-Johnson)の式に従う。
//
// 【レーダー処理での役割】
//   FMCW レーダーでは、送信チャープと受信エコーをミキシングするとビート信号が
//   得られるが、そこには搬送波(高周波)成分が残る。これをローパスフィルタで
//   除去し、目的のビート周波数帯だけを残す前処理に biquad を用いる
//   (車載レーダー資料「ミリ波レーダー信号処理の概要」の手順3に相当)。
//   ローパス/ハイパス/バンドパス/ノッチ/シェルビング等の係数設計関数を備える。
// ==========================================================================

#pragma once

namespace radarcore::dsp {

/// Direct-form-I biquad (second-order IIR) filter.
///
/// Coefficient design follows the formulas from the Audio EQ Cookbook
/// (R. Bristow-Johnson). Sample period is given as `period_s = 1 / fs`.
/// Frequency arguments are in Hertz.
class BiquadFilter {
public:
    BiquadFilter() noexcept = default;

    /// Process one sample.
    [[nodiscard]] double process(double in) noexcept;

    /// Reset the delay line (does not change coefficients).
    void reset() noexcept;

    // Coefficient setters --------------------------------------------------
    void set_low_pass        (double freq_hz, double q,  double period_s) noexcept;
    void set_low_pass_with_init(double freq_hz, double q, double period_s,
                                double init_value) noexcept;
    void set_high_pass       (double freq_hz, double q,  double period_s) noexcept;
    void set_band_pass       (double freq_hz, double bw, double period_s) noexcept;
    void set_notch           (double freq_hz, double bw, double period_s) noexcept;
    void set_low_shelf       (double freq_hz, double q,  double gain_db,
                              double period_s) noexcept;
    void set_high_shelf      (double freq_hz, double q,  double gain_db,
                              double period_s) noexcept;
    void set_peaking         (double freq_hz, double bw, double gain_db,
                              double period_s) noexcept;
    void set_all_pass        (double freq_hz, double q,  double period_s) noexcept;

private:
    double a0_{1.0}, a1_{0.0}, a2_{0.0};
    double b0_{1.0}, b1_{0.0}, b2_{0.0};
    double out1_{0.0}, out2_{0.0};
    double in1_{0.0},  in2_{0.0};
};

}  // namespace radarcore::dsp
