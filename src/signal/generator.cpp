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
// signal/generator.cpp — sine wave generator implementation
// ==========================================================================
// Implementation of signal/generator.hpp. Advancing a step counter, it
// generates sine wave samples at the specified frequency, amplitude, phase,
// and DC offset.
// ==========================================================================

#include "radarcore/signal/generator.hpp"

#include <cmath>

#include "radarcore/core/types.hpp"

namespace radarcore::signal {

namespace {

/// Instantaneous radian phase at sample `step` for frequency `f` (Hz),
/// sample period `Ts` (s), and an additive phase shift in degrees.
inline double sample_phase(double freq_hz, double period_s,
                           int step, double phase_deg) noexcept {
    const double cycles = freq_hz * period_s * static_cast<double>(step);
    return kTwoPi * cycles + phase_deg * kDegToRad;
}

}  // namespace

// -- SineGenerator ----------------------------------------------------------

void SineGenerator::reset() noexcept { step_ = 0; }

double SineGenerator::next() noexcept {
    if (p_.start_sample > 0) { --p_.start_sample; return 0.0; }
    const double phi = sample_phase(p_.freq_hz, p_.period_s, step_, p_.phase_deg);
    ++step_;
    return p_.amplitude * std::sin(phi) + p_.offset;
}

double SineGenerator::next_with_phase(double extra_phase_deg) noexcept {
    if (p_.start_sample > 0) { --p_.start_sample; return 0.0; }
    const double phi = sample_phase(p_.freq_hz, p_.period_s, step_, extra_phase_deg);
    ++step_;
    return p_.amplitude * std::sin(phi) + p_.offset;
}

void SineGenerator::batch(std::span<double> out) noexcept {
    reset();
    for (auto& v : out) v = next();
}

void SineGenerator::batch(const Params& p, std::span<double> out) noexcept {
    reset(p);
    for (auto& v : out) v = next();
}

// -- StepGenerator ----------------------------------------------------------

double StepGenerator::next() noexcept {
    if (p_.start_sample > 0) { --p_.start_sample; return 0.0; }
    ++step_;
    return p_.amplitude + p_.offset;
}

// -- PulseGenerator ---------------------------------------------------------

double PulseGenerator::next() noexcept {
    if (p_.start_sample > 0) { --p_.start_sample; return 0.0; }
    // Reproduces the original 005/006 behaviour: a 50%-duty square wave whose
    // edges align with the integer-degree grid.
    const int    deg     = static_cast<int>(static_cast<double>(step_)
                              * p_.freq_hz * 360.0 * p_.period_s);
    const double phi_rad = static_cast<double>(deg % 360) * kDegToRad;
    ++step_;
    return (phi_rad >= kPi) ? p_.amplitude : 0.0;
}

}  // namespace radarcore::signal
