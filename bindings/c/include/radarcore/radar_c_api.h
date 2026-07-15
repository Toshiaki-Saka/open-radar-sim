
// ==========================================================================
// bindings/c/radar_c_api.h — Stable C ABI (cross-language interface)
// ==========================================================================
// A stable ABI (Application Binary Interface) for use from the C language.
// This header is the library's "contract": it consists solely of opaque
// handles and versioned configuration structs, and exposes no C++ types in
// the interface.
//
// [Versioning policy]
//   Place a version field at the start of each config struct and reject
//   unknown values. Add new fields at the end of the struct and never move
//   existing fields. This lets older clients keep working with a newer
//   library as long as the major version matches.
//
// [Responsibilities] Allow C / Python / and other languages to access the
//          same C++ core functionality without recompiling.
// ==========================================================================

/*
 * Copyright 2026 The open-radar-sim authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * radar_c_api.h
 * --------------
 * Stable C ABI for open-radar-sim. Designed to be callable from C, C++,
 * Python (ctypes / cffi), Rust, etc. without recompiling against the C++
 * implementation.
 *
 * Lifetime: every "create" function returns an opaque handle that must be
 * released with the matching "destroy" function. Handles are not thread
 * safe; create one per worker thread.
 *
 * Versioning: the `radar_signal_config_t` struct embeds a version field as
 * its first member. Older clients passing the same major version remain
 * compatible. Never reorder existing fields; only append new ones and
 * bump RADAR_SIGNAL_CONFIG_VERSION.
 */
#ifndef OPEN_RADAR_SIM_RADAR_C_API_H
#define OPEN_RADAR_SIM_RADAR_C_API_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------------
 * Symbol export decoration
 * ------------------------------------------------------------------------ */
#if defined(_WIN32) || defined(_WIN64)
#  ifdef RADAR_C_API_BUILD
#    define RADAR_C_API __declspec(dllexport)
#  else
#    define RADAR_C_API __declspec(dllimport)
#  endif
#else
#  define RADAR_C_API __attribute__((visibility("default")))
#endif

/* ------------------------------------------------------------------------
 * Library version
 * ------------------------------------------------------------------------ */
#define RADAR_VERSION_MAJOR 0
#define RADAR_VERSION_MINOR 4
#define RADAR_VERSION_PATCH 0

RADAR_C_API const char* radar_version_string(void);

/* ------------------------------------------------------------------------
 * Error codes
 * ------------------------------------------------------------------------ */
typedef enum radar_status_t {
    RADAR_OK              =  0,
    RADAR_E_INVALID_ARG   = -1,
    RADAR_E_INVALID_STATE = -2,
    RADAR_E_OUT_OF_MEMORY = -3,
    RADAR_E_UNKNOWN       = -99
} radar_status_t;

/* ========================================================================
 *  1D signal-processing engine (mirrors radarcore::signal::RadarEngine)
 * ======================================================================== */

#define RADAR_SIGNAL_CONFIG_VERSION 1

typedef struct radar_signal_source_t {
    float freq_hz;
    float amplitude;
    float offset;
    float phase_deg;
} radar_signal_source_t;

typedef struct radar_signal_config_t {
    /* MUST be set to RADAR_SIGNAL_CONFIG_VERSION before each call. */
    int32_t version;

    float   period_s;
    int32_t window_size;
    int32_t zero_pad;

    float   base_freq_hz;
    int32_t iq_mix;            /* 0 / 1 */
    float   cutoff_freq_hz;
    int32_t iq_filter;         /* 0 / 1 */
    int32_t max_peaks;

    /* Pointer to caller-owned array of `num_sources` source descriptors. */
    const radar_signal_source_t* sources;
    int32_t                      num_sources;
} radar_signal_config_t;

typedef struct radar_signal_engine_t radar_signal_engine_t;

RADAR_C_API radar_signal_engine_t* radar_signal_create(void);
RADAR_C_API void                   radar_signal_destroy(radar_signal_engine_t* h);

RADAR_C_API radar_status_t radar_signal_set_config(radar_signal_engine_t* h,
                                                   const radar_signal_config_t* cfg);

RADAR_C_API radar_status_t radar_signal_generate(radar_signal_engine_t* h);
RADAR_C_API radar_status_t radar_signal_run_fft(radar_signal_engine_t* h);

RADAR_C_API int32_t radar_signal_window_size(const radar_signal_engine_t* h);
RADAR_C_API int32_t radar_signal_fft_size   (const radar_signal_engine_t* h);

/* All getters copy into a caller-owned buffer; pass `capacity` = number of
 * elements. They return the number of elements actually written, or a
 * negative radar_status_t on error. */
RADAR_C_API int32_t radar_signal_get_signal(const radar_signal_engine_t* h,
                                            float* time_out, float* amp_out,
                                            int32_t capacity);
RADAR_C_API int32_t radar_signal_get_iq    (const radar_signal_engine_t* h,
                                            float* i_out,  float* q_out,
                                            int32_t capacity);
RADAR_C_API int32_t radar_signal_get_fft   (const radar_signal_engine_t* h,
                                            float* freq_out, float* amp_out,
                                            int32_t capacity);
RADAR_C_API int32_t radar_signal_get_peaks (const radar_signal_engine_t* h,
                                            uint32_t* peaks_out,
                                            int32_t capacity);

RADAR_C_API radar_status_t radar_signal_set_noise_threshold(
    radar_signal_engine_t* h, double threshold);

/* ========================================================================
 *  2D ray-tracing scene (mirrors radarcore::scene::RadarRayTracer2D)
 * ======================================================================== */

typedef struct radar_scene_t radar_scene_t;

RADAR_C_API radar_scene_t* radar_scene_create(void);
RADAR_C_API void           radar_scene_destroy(radar_scene_t* h);

/* Replace the current scene with the demo scene. Useful for sanity checks
 * before the user-facing scene-loading API lands in v0.2. */
RADAR_C_API radar_status_t radar_scene_load_demo(radar_scene_t* h);

/* Run a fan-of-rays scan. Output is staged inside the handle and accessed
 * via the getters below. */
RADAR_C_API radar_status_t radar_scene_scan(radar_scene_t* h,
                                            double fov_deg,
                                            int32_t ray_count,
                                            int32_t max_bounce);

RADAR_C_API int32_t radar_scene_detection_count(const radar_scene_t* h);

/* Copy the i-th detection into caller-owned buffers.
 *   `name_out` must be at least `name_capacity` bytes; truncated and
 *   null-terminated on overflow. Returns RADAR_OK or an error code. */
RADAR_C_API radar_status_t radar_scene_get_detection(
    const radar_scene_t* h,
    int32_t index,
    double* range_m_out,
    double* power_out,
    char*   name_out,
    int32_t name_capacity);

#ifdef __cplusplus
}  /* extern "C" */
#endif

#endif  /* OPEN_RADAR_SIM_RADAR_C_API_H */
