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
// processing/angle_2d.cpp — joint azimuth / elevation estimation
// ==========================================================================
// Implementation of processing/angle_2d.hpp. Internally a direction is a pair
// of spatial frequencies in cycles per element: fa = d_az * u, fe = d_el * w.
// ==========================================================================

#include "radarcore/processing/angle_2d.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <stdexcept>

#include <Eigen/Dense>

#include "radarcore/dsp/fft.hpp"

namespace radarcore::processing {

namespace {

constexpr std::size_t sz(int v) noexcept { return static_cast<std::size_t>(v); }

struct Source {
    double   fa{}, fe{};
    complexd amp{};
};

void check(std::span<const complexd> x, const signal::UlaConfig& a) {
    if (a.num_rx < 1 || a.num_elevation < 1 ||
        a.element_spacing_lambda <= 0.0 || a.elevation_spacing_lambda <= 0.0)
        throw std::invalid_argument("angle_2d: invalid array");
    if (x.size() != sz(a.num_channels()))
        throw std::invalid_argument("angle_2d: snapshot / array size mismatch");
}

/// Least-squares amplitude of a source at (fa, fe): a^H x / N.
complexd correlate(std::span<const complexd> x, int na, int ne,
                   double fa, double fe) {
    const double ca = std::cos(kTwoPi * fa), sa = -std::sin(kTwoPi * fa);
    double sum_re = 0.0, sum_im = 0.0;
    for (int l = 0; l < ne; ++l) {
        // Horner's scheme evaluates the row polynomial without trig calls.
        double re = 0.0, im = 0.0;
        for (int k = na - 1; k >= 0; --k) {
            const complexd& v = x[sz(l * na + k)];
            const double t = re * ca - im * sa + v.real();
            im = re * sa + im * ca + v.imag();
            re = t;
        }
        const double c = std::cos(kTwoPi * fe * l), s = -std::sin(kTwoPi * fe * l);
        sum_re += re * c - im * s;
        sum_im += re * s + im * c;
    }
    return complexd{sum_re, sum_im} / static_cast<double>(na * ne);
}

/// x += scale * source
void accumulate(std::vector<complexd>& x, int na, int ne, const Source& s,
                double scale) {
    for (int l = 0; l < ne; ++l)
        for (int k = 0; k < na; ++k)
            x[sz(l * na + k)] +=
                scale * s.amp * std::polar(1.0, kTwoPi * (s.fa * k + s.fe * l));
}

/// Move a source to the nearby maximum of the beamforming power, fitting a
/// parabola along each axis in turn with a shrinking step.
Source refine(std::span<const complexd> x, int na, int ne, Source s,
              double step_a, double step_e) {
    auto power = [&](double fa, double fe) {
        return std::norm(correlate(x, na, ne, fa, fe));
    };
    double best = power(s.fa, s.fe);
    for (int pass = 0; pass < 5; ++pass, step_a *= 0.25, step_e *= 0.25) {
        for (const bool elevation : {false, true}) {
            if ((elevation ? ne : na) == 1) continue;
            const double da = elevation ? 0.0 : step_a;
            const double de = elevation ? step_e : 0.0;
            const double lo = power(s.fa - da, s.fe - de);
            const double hi = power(s.fa + da, s.fe + de);
            const double curvature = lo - 2.0 * best + hi;
            double shift = hi > lo ? 1.0 : -1.0;  // not concave: step uphill
            if (curvature < 0.0)
                shift = std::clamp(0.5 * (lo - hi) / curvature, -1.0, 1.0);
            const double p = power(s.fa + shift * da, s.fe + shift * de);
            if (p > best) {
                best = p;
                s.fa += shift * da;
                s.fe += shift * de;
            }
        }
    }
    s.amp = correlate(x, na, ne, s.fa, s.fe);
    return s;
}

double cycles_wrapped(double f) { return f - std::round(f); }

/// True if any two sources are closer than `limit` Rayleigh beamwidths
/// (1/N cycles per element on each axis).
bool too_close(const std::vector<Source>& s, int na, int ne, double limit) {
    for (std::size_t i = 0; i < s.size(); ++i)
        for (std::size_t j = i + 1; j < s.size(); ++j)
            if (std::hypot(cycles_wrapped(s[i].fa - s[j].fa) * na,
                           cycles_wrapped(s[i].fe - s[j].fe) * ne) < limit)
                return true;
    return false;
}

/// Turn fitted sources into angles with CRB-based confidence.
std::vector<AngleEstimate>
finish(const std::vector<Source>& sources, std::span<const complexd> x,
       const signal::UlaConfig& array, double noise_power,
       double detection_snr_db) {
    const int na = array.num_rx, ne = array.num_elevation, n = na * ne;

    // If the model leaves much more than noise behind, unresolved scatterers
    // are biasing the fit and the CRB alone would be too optimistic.
    std::vector<complexd> residual(x.begin(), x.end());
    for (const auto& s : sources) accumulate(residual, na, ne, s, -1.0);
    double res_power = 0.0;
    for (const auto& v : residual) res_power += std::norm(v);
    res_power /= n;
    const bool poor_fit = res_power > 4.0 * noise_power;

    auto grade = [&](double std_rad) {
        AngleConfidence c = grade_angle_std(std_rad);
        if (poor_fit && c > AngleConfidence::Low)
            c = static_cast<AngleConfidence>(static_cast<int>(c) - 1);
        return c;
    };

    std::vector<AngleEstimate> out;
    for (const auto& s : sources) {
        const double u = cycles_wrapped(s.fa) / array.element_spacing_lambda;
        const double w = ne > 1
            ? cycles_wrapped(s.fe) / array.elevation_spacing_lambda : 0.0;
        if (u * u + w * w >= 1.0) continue;  // not a physical direction

        const double snr = std::norm(s.amp) * n / noise_power;
        AngleEstimate e;
        e.snr_db = 10.0 * std::log10(std::max(snr, 1e-30));
        if (e.snr_db < detection_snr_db) continue;
        const double cos_el = std::sqrt(1.0 - w * w);
        e.elevation_rad = std::asin(w);
        e.azimuth_rad   = std::asin(std::clamp(u / cos_el, -1.0, 1.0));
        e.amplitude     = s.amp;

        // CRB of a spatial frequency [rad/element]: 6 / (SNR * (M^2 - 1)).
        auto std_cosine = [&](int m, double d) {
            return std::sqrt(6.0 / (snr * (static_cast<double>(m) * m - 1.0)))
                 / (kTwoPi * d);
        };
        if (na > 1) {
            e.azimuth_std_rad = std_cosine(na, array.element_spacing_lambda)
                / std::max(cos_el * std::cos(e.azimuth_rad), 1e-6);
            e.azimuth_confidence = grade(e.azimuth_std_rad);
        }
        if (ne > 1) {
            e.elevation_std_rad =
                std_cosine(ne, array.elevation_spacing_lambda) / cos_el;
            e.elevation_confidence = grade(e.elevation_std_rad);
        }
        out.push_back(e);
    }
    std::sort(out.begin(), out.end(),
              [](const AngleEstimate& a, const AngleEstimate& b) {
                  return a.snr_db > b.snr_db;
              });
    return out;
}

int fft_length(int requested, int elements) {
    const int n = std::max(requested, elements);
    if (!std::has_single_bit(static_cast<unsigned>(n)))
        throw std::invalid_argument("angle_2d: FFT length must be a power of two");
    return n;
}

int pow2_at_least(int n) {
    return static_cast<int>(std::bit_ceil(static_cast<unsigned>(n)));
}

}  // namespace

std::vector<complexd> snapshot_at_cell(const RangeDopplerMap& rdm,
                                       int range_bin, int doppler_bin) {
    if (range_bin < 0 || range_bin >= rdm.num_range() ||
        doppler_bin < 0 || doppler_bin >= rdm.num_doppler())
        throw std::invalid_argument("snapshot_at_cell: bin out of range");
    std::vector<complexd> x(sz(rdm.num_rx()));
    for (int k = 0; k < rdm.num_rx(); ++k)
        x[sz(k)] = rdm.cplx_at(k, doppler_bin, range_bin);
    return x;
}

double noise_power_from_mean_magnitude(double mean) noexcept {
    return 4.0 / kPi * mean * mean;
}

AngleConfidence grade_angle_std(double std_rad) noexcept {
    const double deg = std_rad * kRadToDeg;
    if (deg < 0.25) return AngleConfidence::High;
    if (deg < 0.5)  return AngleConfidence::MidHigh;
    if (deg < 1.0)  return AngleConfidence::MidLow;
    return AngleConfidence::Low;
}

AngleSpectrum2D angle_fft_2d(std::span<const complexd> x,
                             const signal::UlaConfig& array,
                             int n_azimuth_fft, int n_elevation_fft) {
    check(x, array);
    const int na = array.num_rx, ne = array.num_elevation;
    const int fa = fft_length(n_azimuth_fft, na);
    const int fe = ne == 1 ? 1 : fft_length(n_elevation_fft, ne);

    std::vector<double> re(sz(fa) * sz(fe), 0.0), im(re.size(), 0.0);
    dsp::FFT row_fft, col_fft;  // one per length, so each keeps its tables
    for (int l = 0; l < ne; ++l) {
        for (int k = 0; k < na; ++k) {
            re[sz(l * fa + k)] = x[sz(l * na + k)].real();
            im[sz(l * fa + k)] = x[sz(l * na + k)].imag();
        }
        if (fa > 1)
            row_fft.forward(std::span(re).subspan(sz(l * fa), sz(fa)),
                            std::span(im).subspan(sz(l * fa), sz(fa)));
    }
    if (fe > 1) {
        std::vector<double> cr(sz(fe)), ci(sz(fe));
        for (int k = 0; k < fa; ++k) {
            for (int l = 0; l < fe; ++l) {
                cr[sz(l)] = re[sz(l * fa + k)];
                ci[sz(l)] = im[sz(l * fa + k)];
            }
            col_fft.forward(cr, ci);
            for (int l = 0; l < fe; ++l) {
                re[sz(l * fa + k)] = cr[sz(l)];
                im[sz(l * fa + k)] = ci[sz(l)];
            }
        }
    }

    AngleSpectrum2D spec;
    for (int i = 0; i < fa; ++i)
        spec.u.push_back((static_cast<double>(i - fa / 2) / fa)
                         / array.element_spacing_lambda);
    for (int i = 0; i < fe; ++i)
        spec.w.push_back((static_cast<double>(i - fe / 2) / fe)
                         / array.elevation_spacing_lambda);
    spec.magnitude.assign(sz(fa) * sz(fe), 0.0);
    for (int l = 0; l < fe; ++l) {
        for (int k = 0; k < fa; ++k) {
            const double u = spec.u[sz(k)], w = spec.w[sz(l)];
            if (u * u + w * w > 1.0) continue;
            const std::size_t src = sz(((l + fe / 2) % fe) * fa + (k + fa / 2) % fa);
            spec.magnitude[sz(l * fa + k)] = std::hypot(re[src], im[src]);
        }
    }
    return spec;
}

std::vector<AngleEstimate>
estimate_angles_nls(std::span<const complexd> x, const signal::UlaConfig& array,
                    double noise_power, const NlsConfig& cfg) {
    check(x, array);
    if (noise_power <= 0.0)
        throw std::invalid_argument("estimate_angles_nls: noise_power must be > 0");
    const int na = array.num_rx, ne = array.num_elevation;
    const int fa = 2 * pow2_at_least(na);
    const int fe = ne == 1 ? 1 : 2 * pow2_at_least(ne);
    const double step_a = 0.5 / fa, step_e = 0.5 / fe;

    std::vector<complexd> residual(x.begin(), x.end());
    std::vector<Source> sources;
    double strongest = 0.0;
    while (static_cast<int>(sources.size()) < cfg.max_targets) {
        const auto spec = angle_fft_2d(residual, array, fa, fe);
        const auto peak = std::max_element(spec.magnitude.begin(), spec.magnitude.end());
        const auto i = static_cast<std::size_t>(peak - spec.magnitude.begin());
        Source s;
        s.fa = spec.u[i % spec.u.size()] * array.element_spacing_lambda;
        s.fe = ne > 1 ? spec.w[i / spec.u.size()] * array.elevation_spacing_lambda : 0.0;
        s = refine(residual, na, ne, s, step_a, step_e);

        const double power = std::norm(s.amp);
        strongest = std::max(strongest, power);
        if (10.0 * std::log10(std::max(power * na * ne / noise_power, 1e-30))
                < cfg.detection_snr_db ||
            power < strongest * std::pow(10.0, -0.1 * cfg.dynamic_range_db))
            break;
        const std::vector<Source> accepted = sources;
        accumulate(residual, na, ne, s, -1.0);
        sources.push_back(s);

        // RELAX: re-fit each source with all the others removed, which undoes
        // the bias the initial peaks suffered from each other's side lobes.
        for (int pass = 0; sources.size() > 1 && pass < cfg.relax_iterations; ++pass) {
            for (auto& src : sources) {
                accumulate(residual, na, ne, src, +1.0);
                src = refine(residual, na, ne, src, 0.25 * step_a, 0.25 * step_e);
                accumulate(residual, na, ne, src, -1.0);
            }
        }

        // Two sources inside one beam trade amplitude freely and drift to
        // directions where nothing exists. Keep the last resolvable model.
        if (too_close(sources, na, ne, cfg.min_separation)) {
            sources = accepted;
            break;
        }
    }
    return finish(sources, x, array, noise_power, cfg.detection_snr_db);
}

std::vector<AngleEstimate>
estimate_angles_esprit(std::span<const complexd> x, const signal::UlaConfig& array,
                       double noise_power, const EspritConfig& cfg) {
    using Eigen::MatrixXcd;
    using Eigen::VectorXcd;
    check(x, array);
    if (noise_power <= 0.0)
        throw std::invalid_argument("estimate_angles_esprit: noise_power must be > 0");
    const int na = array.num_rx, ne = array.num_elevation;
    if (na < 2) throw std::invalid_argument("estimate_angles_esprit: num_rx must be >= 2");
    auto sub_size = [](int requested, int full) {
        if (full == 1) return 1;
        return std::clamp(requested > 0 ? requested : (2 * full + 2) / 3, 2, full);
    };
    const int sa = sub_size(cfg.subarray_az, na);
    const int se = sub_size(cfg.subarray_el, ne);
    const int dim = sa * se;

    // ---- 1. Spatially smoothed, forward-backward averaged covariance. ----
    const int shifts_a = na - sa + 1, shifts_e = ne - se + 1;
    MatrixXcd data(dim, 2 * shifts_a * shifts_e);
    int col = 0;
    for (int q = 0; q < shifts_e; ++q) {
        for (int p = 0; p < shifts_a; ++p, col += 2) {
            for (int l = 0; l < se; ++l) {
                for (int k = 0; k < sa; ++k) {
                    const complexd v = x[sz((l + q) * na + k + p)];
                    data(l * sa + k, col) = v;
                    data(dim - 1 - (l * sa + k), col + 1) = std::conj(v);
                }
            }
        }
    }
    const MatrixXcd cov = data * data.adjoint() / static_cast<double>(data.cols());
    const Eigen::SelfAdjointEigenSolver<MatrixXcd> eig(cov);

    // ---- 2. Signal subspace = eigenvectors well above the noise power. ---
    const double threshold = noise_power * std::pow(10.0, 0.1 * cfg.detection_snr_db);
    int limit = std::min(cfg.max_targets, (sa - 1) * se);
    if (se > 1) limit = std::min(limit, sa * (se - 1));
    limit = std::min(limit, static_cast<int>(data.cols()));
    int count = 0;
    while (count < limit && eig.eigenvalues()(dim - 1 - count) > threshold) ++count;
    if (count == 0) return {};
    const MatrixXcd us = eig.eigenvectors().rightCols(count);

    // ---- 3. Rotational invariance along each axis. -----------------------
    auto rotation = [&](int step_k, int step_l) {
        const int rows_a = sa - step_k, rows_e = se - step_l;
        MatrixXcd u1(rows_a * rows_e, count), u2(rows_a * rows_e, count);
        for (int l = 0; l < rows_e; ++l) {
            for (int k = 0; k < rows_a; ++k) {
                u1.row(l * rows_a + k) = us.row(l * sa + k);
                u2.row(l * rows_a + k) = us.row((l + step_l) * sa + k + step_k);
            }
        }
        return MatrixXcd(u1.colPivHouseholderQr().solve(u2));
    };
    const MatrixXcd phi_a = rotation(1, 0);
    const MatrixXcd phi_e = se > 1 ? rotation(0, 1)
                                   : MatrixXcd(MatrixXcd::Identity(count, count));

    // Both matrices share eigenvectors. Diagonalising a mix of them pairs the
    // azimuths with the elevations even if one of the two angles coincides.
    const MatrixXcd mix = phi_a + complexd{0.61, 0.37} * phi_e;
    const MatrixXcd t = Eigen::ComplexEigenSolver<MatrixXcd>(mix).eigenvectors();
    const Eigen::PartialPivLU<MatrixXcd> lu(t);
    const VectorXcd za = MatrixXcd(lu.solve(phi_a * t)).diagonal();
    const VectorXcd ze = MatrixXcd(lu.solve(phi_e * t)).diagonal();

    // ---- 4. Joint least-squares amplitudes on the full array. ------------
    std::vector<Source> sources(sz(count));
    MatrixXcd steering(na * ne, count);
    VectorXcd full(na * ne);
    for (int i = 0; i < na * ne; ++i) full(i) = x[sz(i)];
    for (int s = 0; s < count; ++s) {
        Source& src = sources[sz(s)];
        src.fa = std::arg(za(s)) / kTwoPi;
        src.fe = std::arg(ze(s)) / kTwoPi;
        for (int l = 0; l < ne; ++l)
            for (int k = 0; k < na; ++k)
                steering(l * na + k, s) =
                    std::polar(1.0, kTwoPi * (src.fa * k + src.fe * l));
    }
    const VectorXcd amp = steering.colPivHouseholderQr().solve(full);
    for (int s = 0; s < count; ++s) sources[sz(s)].amp = amp(s);
    return finish(sources, x, array, noise_power, cfg.detection_snr_db);
}

}  // namespace radarcore::processing
