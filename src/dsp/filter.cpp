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
// dsp/filter.cpp — Biquad IIR filter implementation
// ==========================================================================
// Implementation of dsp/filter.hpp. Implements single-sample processing of a
// Direct Form I biquad, along with the design formulas for the various filter
// coefficients based on the Audio EQ Cookbook.
// ==========================================================================

#include "radarcore/dsp/filter.hpp"

#include <cmath>

#include "radarcore/core/types.hpp"

namespace radarcore::dsp {

namespace {

/// Discrete angular frequency of `freq_hz` for a sample period `period_s`.
///
/// Equivalent to omega = 2 * pi * freq / fs.
inline double omega(double freq_hz, double period_s) noexcept {
    return kTwoPi * freq_hz * period_s;
}

}  // namespace

double BiquadFilter::process(double in) noexcept {
    const double out = b0_ / a0_ * in
                     + b1_ / a0_ * in1_
                     + b2_ / a0_ * in2_
                     - a1_ / a0_ * out1_
                     - a2_ / a0_ * out2_;
    in2_  = in1_;   in1_  = in;
    out2_ = out1_;  out1_ = out;
    return out;
}

void BiquadFilter::reset() noexcept {
    in1_ = in2_ = out1_ = out2_ = 0.0;
}

void BiquadFilter::set_low_pass(double freq_hz, double q, double period_s) noexcept {
    const double w     = omega(freq_hz, period_s);
    const double alpha = std::sin(w) / (2.0 * q);
    a0_ =  1.0 + alpha;
    a1_ = -2.0 * std::cos(w);
    a2_ =  1.0 - alpha;
    b0_ = (1.0 - std::cos(w)) / 2.0;
    b1_ =  1.0 - std::cos(w);
    b2_ = (1.0 - std::cos(w)) / 2.0;
}

void BiquadFilter::set_low_pass_with_init(double freq_hz, double q,
                                          double period_s,
                                          double init_value) noexcept {
    set_low_pass(freq_hz, q, period_s);
    in1_ = in2_ = out1_ = out2_ = init_value;
}

void BiquadFilter::set_high_pass(double freq_hz, double q, double period_s) noexcept {
    const double w     = omega(freq_hz, period_s);
    const double alpha = std::sin(w) / (2.0 * q);
    a0_ =  1.0 + alpha;
    a1_ = -2.0 * std::cos(w);
    a2_ =  1.0 - alpha;
    b0_ =  (1.0 + std::cos(w)) / 2.0;
    b1_ = -(1.0 + std::cos(w));
    b2_ =  (1.0 + std::cos(w)) / 2.0;
}

void BiquadFilter::set_band_pass(double freq_hz, double bw, double period_s) noexcept {
    const double w     = omega(freq_hz, period_s);
    const double alpha = std::sin(w) * std::sinh(std::log(2.0) / 2.0 * bw * w / std::sin(w));
    a0_ =  1.0 + alpha;
    a1_ = -2.0 * std::cos(w);
    a2_ =  1.0 - alpha;
    b0_ =  alpha;
    b1_ =  0.0;
    b2_ = -alpha;
}

void BiquadFilter::set_notch(double freq_hz, double bw, double period_s) noexcept {
    const double w     = omega(freq_hz, period_s);
    const double alpha = std::sin(w) * std::sinh(std::log(2.0) / 2.0 * bw * w / std::sin(w));
    a0_ =  1.0 + alpha;
    a1_ = -2.0 * std::cos(w);
    a2_ =  1.0 - alpha;
    b0_ =  1.0;
    b1_ = -2.0 * std::cos(w);
    b2_ =  1.0;
}

void BiquadFilter::set_low_shelf(double freq_hz, double q, double gain_db,
                                 double period_s) noexcept {
    const double w    = omega(freq_hz, period_s);
    const double A    = std::pow(10.0, gain_db / 40.0);
    const double beta = std::sqrt(A) / q;
    a0_ =       (A + 1.0) + (A - 1.0) * std::cos(w) + beta * std::sin(w);
    a1_ = -2.0 * ((A - 1.0) + (A + 1.0) * std::cos(w));
    a2_ =       (A + 1.0) + (A - 1.0) * std::cos(w) - beta * std::sin(w);
    b0_ =  A * ((A + 1.0) - (A - 1.0) * std::cos(w) + beta * std::sin(w));
    b1_ =  2.0 * A * ((A - 1.0) - (A + 1.0) * std::cos(w));
    b2_ =  A * ((A + 1.0) - (A - 1.0) * std::cos(w) - beta * std::sin(w));
}

void BiquadFilter::set_high_shelf(double freq_hz, double q, double gain_db,
                                  double period_s) noexcept {
    const double w    = omega(freq_hz, period_s);
    const double A    = std::pow(10.0, gain_db / 40.0);
    const double beta = std::sqrt(A) / q;
    a0_ =       (A + 1.0) - (A - 1.0) * std::cos(w) + beta * std::sin(w);
    a1_ =  2.0 * ((A - 1.0) - (A + 1.0) * std::cos(w));
    a2_ =       (A + 1.0) - (A - 1.0) * std::cos(w) - beta * std::sin(w);
    b0_ =  A * ((A + 1.0) + (A - 1.0) * std::cos(w) + beta * std::sin(w));
    b1_ = -2.0 * A * ((A - 1.0) + (A + 1.0) * std::cos(w));
    b2_ =  A * ((A + 1.0) + (A - 1.0) * std::cos(w) - beta * std::sin(w));
}

void BiquadFilter::set_peaking(double freq_hz, double bw, double gain_db,
                               double period_s) noexcept {
    const double w     = omega(freq_hz, period_s);
    const double alpha = std::sin(w) * std::sinh(std::log(2.0) / 2.0 * bw * w / std::sin(w));
    const double A     = std::pow(10.0, gain_db / 40.0);
    a0_ =  1.0 + alpha / A;
    a1_ = -2.0 * std::cos(w);
    a2_ =  1.0 - alpha / A;
    b0_ =  1.0 + alpha * A;
    b1_ = -2.0 * std::cos(w);
    b2_ =  1.0 - alpha * A;
}

void BiquadFilter::set_all_pass(double freq_hz, double q, double period_s) noexcept {
    const double w     = omega(freq_hz, period_s);
    const double alpha = std::sin(w) / (2.0 * q);
    a0_ =  1.0 + alpha;
    a1_ = -2.0 * std::cos(w);
    a2_ =  1.0 - alpha;
    b0_ =  1.0 - alpha;
    b1_ = -2.0 * std::cos(w);
    b2_ =  1.0 + alpha;
}

}  // namespace radarcore::dsp
