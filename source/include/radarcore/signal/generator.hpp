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
// signal/generator.hpp — 正弦波サンプル生成器
// ==========================================================================
// ステップカウンタ付きの正弦波生成器。出力は再現可能で、1 サンプルずつ
// 「進める」ことができる。
//
// 【役割】
//   レーダー信号処理の最も基本的な入力源。理想的な単一正弦波や、複数の
//   正弦波の重ね合わせを生成し、FFT・フィルタ・ピーク検出の動作確認や
//   単体テストの基準信号として使う。周波数・振幅・位相・DC オフセット・
//   開始サンプル・サンプル周期をパラメータに持つ。
// ==========================================================================

#pragma once

#include <cstddef>
#include <span>

namespace radarcore::signal {

/// Sine-wave sample generator with a step counter so the output is
/// reproducible and "advances" sample-by-sample.
class SineGenerator {
public:
    struct Params {
        double freq_hz       = 0.0;  ///< signal frequency [Hz]
        double amplitude     = 1.0;  ///< peak amplitude
        double offset        = 0.0;  ///< DC offset
        double phase_deg     = 0.0;  ///< initial phase [deg]
        int    start_sample  = 0;    ///< sample index at which output begins
        double period_s      = 1e-6; ///< sample period [s]   (1/fs)
    };

    SineGenerator() noexcept = default;
    explicit SineGenerator(const Params& p) noexcept : p_{p} {}

    void reset() noexcept;
    void reset(const Params& p) noexcept { p_ = p; reset(); }

    /// Output the next sample; advances internal step counter.
    [[nodiscard]] double next() noexcept;

    /// Output the next sample with an additional phase shift [deg].
    [[nodiscard]] double next_with_phase(double extra_phase_deg) noexcept;

    /// Fill `out` with N samples in one call (resets first).
    void batch(std::span<double> out) noexcept;
    void batch(const Params& p, std::span<double> out) noexcept;

    [[nodiscard]] const Params& params() const noexcept { return p_; }

private:
    Params p_{};
    int    step_{0};
};

/// Step / DC signal generator.
class StepGenerator {
public:
    struct Params {
        double amplitude    = 1.0;
        double offset       = 0.0;
        int    start_sample = 0;
        double period_s     = 1e-6;
    };

    StepGenerator() noexcept = default;
    explicit StepGenerator(const Params& p) noexcept : p_{p} {}

    void reset() noexcept { step_ = 0; }
    void reset(const Params& p) noexcept { p_ = p; reset(); }

    [[nodiscard]] double next() noexcept;

private:
    Params p_{};
    int    step_{0};
};

/// Square-pulse generator (50% duty cycle).
class PulseGenerator {
public:
    struct Params {
        double freq_hz      = 0.0;
        double amplitude    = 1.0;
        double offset       = 0.0;
        int    start_sample = 0;
        double period_s     = 1e-6;
    };

    PulseGenerator() noexcept = default;
    explicit PulseGenerator(const Params& p) noexcept : p_{p} {}

    void reset() noexcept { step_ = 0; }
    void reset(const Params& p) noexcept { p_ = p; reset(); }

    [[nodiscard]] double next() noexcept;

private:
    Params p_{};
    int    step_{0};
};

}  // namespace radarcore::signal
