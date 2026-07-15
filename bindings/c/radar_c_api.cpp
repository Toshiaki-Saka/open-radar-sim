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
// bindings/c/radar_c_api.cpp — C ABI implementation
// ==========================================================================
// Implementation file that translates the C functions exposed by
// radar_c_api.h into calls on the internal C++ API.
//
// [Responsibilities]
//   - Creation and destruction of the objects behind the opaque handles
//     (the underlying C++ objects).
//   - Conversion between C structs and C++ types.
//   - Exception capture at the language boundary: every entry point uses
//     try/catch so that C++ exceptions never propagate to the C side, and
//     converts them into error codes.
// ==========================================================================

#include "radarcore/radar_c_api.h"

#include <algorithm>
#include <cstring>
#include <new>
#include <string>

#include "radarcore/scene/raytracer.hpp"
#include "radarcore/signal/radar_engine.hpp"

namespace {

constexpr const char* kVersionString = "0.4.0";

/// Wrap RadarEngine in a forward-declared opaque type so we can give the
/// C side a strict, compile-time type without exposing C++ headers.
struct radar_signal_engine_impl {
    radarcore::signal::RadarEngine engine;
};

struct radar_scene_impl {
    radarcore::scene::RadarRayTracer2D tracer;
    radarcore::scene::ScanResult       last_scan;
};

template <typename Span>
int32_t copy_span_to(Span src, float* dst, int32_t cap) {
    if (!dst) return RADAR_E_INVALID_ARG;
    const int32_t n = static_cast<int32_t>(
        std::min<std::size_t>(src.size(), static_cast<std::size_t>(cap)));
    for (int32_t i = 0; i < n; ++i) dst[i] = src[static_cast<std::size_t>(i)];
    return n;
}

}  // namespace

extern "C" {

// Casts ----------------------------------------------------------------------
struct radar_signal_engine_t  : radar_signal_engine_impl {};
struct radar_scene_t          : radar_scene_impl         {};

const char* radar_version_string(void) { return kVersionString; }

// ============================================================================
// Signal engine
// ============================================================================

radar_signal_engine_t* radar_signal_create(void) {
    try { return static_cast<radar_signal_engine_t*>(new radar_signal_engine_t); }
    catch (const std::bad_alloc&) { return nullptr; }
}

void radar_signal_destroy(radar_signal_engine_t* h) { delete h; }

radar_status_t radar_signal_set_config(radar_signal_engine_t* h,
                                       const radar_signal_config_t* cfg) {
    if (!h || !cfg) return RADAR_E_INVALID_ARG;
    if (cfg->version != RADAR_SIGNAL_CONFIG_VERSION) return RADAR_E_INVALID_ARG;
    if (cfg->num_sources < 0 || (cfg->num_sources > 0 && !cfg->sources))
        return RADAR_E_INVALID_ARG;

    radarcore::signal::EngineConfig ec{};
    ec.period_s         = cfg->period_s;
    ec.window_size      = cfg->window_size;
    ec.zero_pad         = cfg->zero_pad;
    ec.base_freq_hz     = cfg->base_freq_hz;
    ec.iq_mix           = (cfg->iq_mix    != 0);
    ec.cutoff_freq_hz   = cfg->cutoff_freq_hz;
    ec.iq_filter        = (cfg->iq_filter != 0);
    ec.max_peaks        = cfg->max_peaks;

    ec.sources.reserve(static_cast<std::size_t>(cfg->num_sources));
    for (int32_t i = 0; i < cfg->num_sources; ++i) {
        const auto& s = cfg->sources[i];
        ec.sources.push_back({s.freq_hz, s.amplitude, s.offset, s.phase_deg});
    }

    try { h->engine.set_config(std::move(ec)); }
    catch (...) { return RADAR_E_UNKNOWN; }
    return RADAR_OK;
}

radar_status_t radar_signal_generate(radar_signal_engine_t* h) {
    if (!h) return RADAR_E_INVALID_ARG;
    try { h->engine.generate_signal(); }
    catch (...) { return RADAR_E_UNKNOWN; }
    return RADAR_OK;
}

radar_status_t radar_signal_run_fft(radar_signal_engine_t* h) {
    if (!h) return RADAR_E_INVALID_ARG;
    try { h->engine.run_fft(); }
    catch (...) { return RADAR_E_UNKNOWN; }
    return RADAR_OK;
}

int32_t radar_signal_window_size(const radar_signal_engine_t* h) {
    return h ? h->engine.config().window_size : RADAR_E_INVALID_ARG;
}
int32_t radar_signal_fft_size(const radar_signal_engine_t* h) {
    return h ? h->engine.config().fft_size() : RADAR_E_INVALID_ARG;
}

int32_t radar_signal_get_signal(const radar_signal_engine_t* h,
                                float* time_out, float* amp_out,
                                int32_t capacity) {
    if (!h || !time_out || !amp_out || capacity < 0) return RADAR_E_INVALID_ARG;
    const int32_t nt = copy_span_to(h->engine.signal_time(), time_out, capacity);
    const int32_t na = copy_span_to(h->engine.signal_amp(),  amp_out,  capacity);
    return std::min(nt, na);
}

int32_t radar_signal_get_iq(const radar_signal_engine_t* h,
                            float* i_out, float* q_out,
                            int32_t capacity) {
    if (!h || !i_out || !q_out || capacity < 0) return RADAR_E_INVALID_ARG;
    const int32_t ni = copy_span_to(h->engine.i_data(), i_out, capacity);
    const int32_t nq = copy_span_to(h->engine.q_data(), q_out, capacity);
    return std::min(ni, nq);
}

int32_t radar_signal_get_fft(const radar_signal_engine_t* h,
                             float* freq_out, float* amp_out,
                             int32_t capacity) {
    if (!h || !freq_out || !amp_out || capacity < 0) return RADAR_E_INVALID_ARG;
    const int32_t nf = copy_span_to(h->engine.fft_freq(), freq_out, capacity);
    const int32_t na = copy_span_to(h->engine.fft_amp(),  amp_out,  capacity);
    return std::min(nf, na);
}

int32_t radar_signal_get_peaks(const radar_signal_engine_t* h,
                               uint32_t* peaks_out, int32_t capacity) {
    if (!h || !peaks_out || capacity < 0) return RADAR_E_INVALID_ARG;
    auto pk = h->engine.peak_positions();
    const int32_t n = static_cast<int32_t>(
        std::min<std::size_t>(pk.size(), static_cast<std::size_t>(capacity)));
    for (int32_t i = 0; i < n; ++i) peaks_out[i] = pk[static_cast<std::size_t>(i)];
    return n;
}

radar_status_t radar_signal_set_noise_threshold(radar_signal_engine_t* h,
                                                double threshold) {
    if (!h) return RADAR_E_INVALID_ARG;
    h->engine.set_noise_floor_threshold(threshold);
    return RADAR_OK;
}

// ============================================================================
// Ray-tracing scene
// ============================================================================

radar_scene_t* radar_scene_create(void) {
    try { return static_cast<radar_scene_t*>(new radar_scene_t); }
    catch (const std::bad_alloc&) { return nullptr; }
}

void radar_scene_destroy(radar_scene_t* h) { delete h; }

radar_status_t radar_scene_load_demo(radar_scene_t* h) {
    if (!h) return RADAR_E_INVALID_ARG;
    h->tracer = radarcore::scene::RadarRayTracer2D{};
    return RADAR_OK;
}

radar_status_t radar_scene_scan(radar_scene_t* h,
                                double fov_deg,
                                int32_t ray_count,
                                int32_t max_bounce) {
    if (!h) return RADAR_E_INVALID_ARG;
    if (ray_count <= 0 || max_bounce < 0) return RADAR_E_INVALID_ARG;
    try {
        h->last_scan = h->tracer.scan(fov_deg, ray_count, max_bounce);
    } catch (...) {
        return RADAR_E_UNKNOWN;
    }
    return RADAR_OK;
}

int32_t radar_scene_detection_count(const radar_scene_t* h) {
    return h ? static_cast<int32_t>(h->last_scan.detections.size())
             : RADAR_E_INVALID_ARG;
}

radar_status_t radar_scene_get_detection(const radar_scene_t* h,
                                         int32_t index,
                                         double* range_m_out,
                                         double* power_out,
                                         char* name_out,
                                         int32_t name_capacity) {
    if (!h || !range_m_out || !power_out || !name_out || name_capacity <= 0)
        return RADAR_E_INVALID_ARG;
    if (index < 0 || index >= static_cast<int32_t>(h->last_scan.detections.size()))
        return RADAR_E_INVALID_ARG;

    const auto& d = h->last_scan.detections[static_cast<std::size_t>(index)];
    *range_m_out = d.range_m;
    *power_out   = d.power;

    const std::size_t to_copy =
        std::min(d.target_name.size(), static_cast<std::size_t>(name_capacity - 1));
    std::memcpy(name_out, d.target_name.data(), to_copy);
    name_out[to_copy] = '\0';
    return RADAR_OK;
}

}  // extern "C"
