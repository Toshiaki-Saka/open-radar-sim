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
// signal/mimo.hpp — MIMO virtual array (the basis of 4D imaging radar)
// ==========================================================================
// With mutually orthogonal transmit waveforms, the path TX i -> target -> RX j
// has the phase of one receiver located at position(TX i) + position(RX j).
// N_tx + N_rx physical antennas therefore behave like N_tx * N_rx receivers.
// Placing dense RX and widely spaced TX fills a uniform rectangular array, so
// 16 TX + 32 RX (48 antennas) yield a 32 x 16 = 512 element aperture.
//
// [Idealisation]
//   Waveforms are assumed perfectly orthogonal and simultaneous. A real
//   TDM-MIMO radar divides v_max by N_tx and needs Doppler phase compensation
//   between transmitters; neither effect is modelled here.
// ==========================================================================

#pragma once

#include <algorithm>
#include <stdexcept>
#include <vector>

#include "radarcore/signal/multichannel.hpp"

namespace radarcore::signal {

/// Antenna position on the array plane, in wavelengths.
struct AntennaElement {
    double y_lambda{};  ///< horizontal (+y = left)
    double z_lambda{};  ///< vertical (+z = up)
};

/// TX grid x RX grid whose virtual array is a filled rectangular array.
struct MimoConfig {
    int    tx_az = 1, tx_el = 1;
    int    rx_az = 4, rx_el = 1;
    double azimuth_spacing_lambda   = 0.5;  ///< spacing of the virtual array
    double elevation_spacing_lambda = 0.5;

    [[nodiscard]] int num_tx()      const noexcept { return tx_az * tx_el; }
    [[nodiscard]] int num_rx()      const noexcept { return rx_az * rx_el; }
    [[nodiscard]] int num_virtual() const noexcept { return num_tx() * num_rx(); }
};

/// Physical RX positions: a dense grid at the virtual-array spacing.
[[nodiscard]] inline std::vector<AntennaElement> rx_elements(const MimoConfig& c) {
    std::vector<AntennaElement> out;
    for (int l = 0; l < c.rx_el; ++l)
        for (int k = 0; k < c.rx_az; ++k)
            out.push_back({k * c.azimuth_spacing_lambda,
                           l * c.elevation_spacing_lambda});
    return out;
}

/// Physical TX positions: spaced by one whole RX aperture.
[[nodiscard]] inline std::vector<AntennaElement> tx_elements(const MimoConfig& c) {
    std::vector<AntennaElement> out;
    for (int l = 0; l < c.tx_el; ++l)
        for (int k = 0; k < c.tx_az; ++k)
            out.push_back({k * c.rx_az * c.azimuth_spacing_lambda,
                           l * c.rx_el * c.elevation_spacing_lambda});
    return out;
}

/// All TX + RX position sums, sorted into channel order (rows of constant
/// elevation, azimuth running fastest).
[[nodiscard]] inline std::vector<AntennaElement>
virtual_elements(const MimoConfig& c) {
    std::vector<AntennaElement> out;
    for (const auto& t : tx_elements(c))
        for (const auto& r : rx_elements(c))
            out.push_back({t.y_lambda + r.y_lambda, t.z_lambda + r.z_lambda});
    std::sort(out.begin(), out.end(),
              [](const AntennaElement& a, const AntennaElement& b) {
                  return a.z_lambda != b.z_lambda ? a.z_lambda < b.z_lambda
                                                  : a.y_lambda < b.y_lambda;
              });
    return out;
}

/// Array description of the virtual array, for FmcwSynthesizer and the
/// angle estimators.
[[nodiscard]] inline UlaConfig virtual_array(const MimoConfig& c) {
    if (c.tx_az < 1 || c.tx_el < 1 || c.rx_az < 1 || c.rx_el < 1)
        throw std::invalid_argument("virtual_array: counts must be >= 1");
    UlaConfig a;
    a.num_rx                   = c.tx_az * c.rx_az;
    a.element_spacing_lambda   = c.azimuth_spacing_lambda;
    a.num_elevation            = c.tx_el * c.rx_el;
    a.elevation_spacing_lambda = c.elevation_spacing_lambda;
    return a;
}

}  // namespace radarcore::signal
