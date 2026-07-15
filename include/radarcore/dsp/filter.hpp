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
// dsp/filter.hpp — biquad IIR filter
// ==========================================================================
// Direct-form-I biquad (second-order IIR) filter. Coefficient design follows the
// formulas from the Audio EQ Cookbook (R. Bristow-Johnson).
//
// [Role in radar processing]
//   In an FMCW radar, mixing the transmitted chirp with the received echo yields
//   a beat signal, but a residual carrier (high-frequency) component remains.
//   The biquad is used as a preprocessing step to remove this with a low-pass
//   filter, keeping only the beat frequency band of interest (corresponding to
//   step 3 in the automotive-radar reference "Overview of mmWave radar signal
//   processing"). It provides coefficient design functions for low-pass /
//   high-pass / band-pass / notch / shelving, and more.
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
