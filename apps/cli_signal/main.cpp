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
// apps/cli_signal — signal-processing pipeline demo CLI
// ==========================================================================
// Generates a superposition of sinusoids, runs the following pipeline, and
// emits the result as JSON:
//
//   received waveform (time domain)
//     -> (optional) IQ mixer + LPF
//     -> FFT + peak detection
//
// The output JSON includes the received waveform, the I/Q channels, and the
// FFT spectrum. The Python visualizer or GUI can display each pipeline stage.
//
// Usage examples:
//   radar_signal_cli                              # text output
//   radar_signal_cli --json                       # raw output (JSON)
//   radar_signal_cli --iq --lpf --base 150000 --cutoff 100000 --json
// ==========================================================================

#include <algorithm>
#include <format>
#include <iostream>
#include <span>
#include <string_view>

#include "radarcore/signal/radar_engine.hpp"

using radarcore::signal::EngineConfig;
using radarcore::signal::RadarEngine;

namespace {

struct Args {
    bool  json         = false;
    bool  iq_mix       = false;
    bool  iq_filter    = false;
    float base_freq_hz = 150000.0f;
    float cutoff_hz    = 100000.0f;
    int   window       = 4096;
    float period_s     = 1e-6f;
    float sig_freq_hz  = 0.0f;   // 0 = use built-in multi-source defaults
};

Args parse(int argc, char* argv[]) {
    Args a;
    for (int i = 1; i < argc; ++i) {
        std::string_view k{argv[i]};
        if      (k == "--json"   || k == "-j")       a.json      = true;
        else if (k == "--iq")                         a.iq_mix    = true;
        else if (k == "--lpf")                        a.iq_filter = true;
        else if (k == "--base"   && i + 1 < argc) a.base_freq_hz = std::stof(argv[++i]);
        else if (k == "--cutoff" && i + 1 < argc) a.cutoff_hz    = std::stof(argv[++i]);
        else if (k == "--window" && i + 1 < argc) a.window       = std::stoi(argv[++i]);
        else if (k == "--period" && i + 1 < argc) a.period_s     = std::stof(argv[++i]);
        else if (k == "--sig"    && i + 1 < argc) a.sig_freq_hz  = std::stof(argv[++i]);
    }
    return a;
}

// JSON helpers ---------------------------------------------------------------

void write_float_array(std::ostream& o, std::span<const float> data) {
    o << "[";
    for (std::size_t i = 0; i < data.size(); ++i) {
        if (i) o << ",";
        o << std::format("{:.7g}", data[i]);
    }
    o << "]";
}

void write_uint_array(std::ostream& o, std::span<const std::uint32_t> data) {
    o << "[";
    for (std::size_t i = 0; i < data.size(); ++i) {
        if (i) o << ",";
        o << data[i];
    }
    o << "]";
}

void print_json(const RadarEngine& eng, const Args& args) {
    auto& o = std::cout;
    o << "{\n";
    o << std::format("  \"sample_rate_hz\": {:.0f},\n", 1.0f / args.period_s);
    o << std::format("  \"window_size\": {},\n", args.window);
    o << std::format("  \"iq_mix\": {},\n", args.iq_mix ? "true" : "false");
    o << std::format("  \"base_freq_hz\": {:.1f},\n", args.base_freq_hz);

    // Time-domain: raw signal
    o << "  \"time\": ";   write_float_array(o, eng.signal_time()); o << ",\n";
    o << "  \"signal\": "; write_float_array(o, eng.signal_amp());  o << ",\n";

    // Time-domain: I/Q channels (=signal & 0 when IQ mixing is off)
    o << "  \"i_data\": "; write_float_array(o, eng.i_data()); o << ",\n";
    o << "  \"q_data\": "; write_float_array(o, eng.q_data()); o << ",\n";

    // FFT output
    o << "  \"freq\": "; write_float_array(o, eng.fft_freq()); o << ",\n";
    o << "  \"amp\": ";  write_float_array(o, eng.fft_amp());  o << ",\n";
    o << "  \"peaks\": "; write_uint_array(o, eng.peak_positions()); o << "\n";
    o << "}\n";
}

}  // namespace

int main(int argc, char* argv[]) {
    const auto args = parse(argc, argv);

    EngineConfig cfg;
    cfg.period_s       = args.period_s;
    cfg.window_size    = args.window;
    cfg.zero_pad       = 1;
    cfg.base_freq_hz   = args.base_freq_hz;
    cfg.iq_mix         = args.iq_mix;
    cfg.iq_filter      = args.iq_filter;
    cfg.cutoff_freq_hz = args.cutoff_hz;
    if (args.sig_freq_hz > 0.0f && !args.iq_mix) {
        // Real-valued mixing demo: sig × cos(LO) → difference + sum components.
        // Amplitude of each product is 0.5 (trig identity: cos(A)cos(B) = ½cos(A-B)+½cos(A+B)).
        const float diff = std::abs(args.base_freq_hz - args.sig_freq_hz);
        const float sum  = args.base_freq_hz + args.sig_freq_hz;
        cfg.sources = {{diff, 0.5f, 0.0f, 0.0f}, {sum, 0.5f, 0.0f, 0.0f}};
    } else if (args.sig_freq_hz > 0.0f) {
        cfg.sources = {{args.sig_freq_hz, 1.0f, 0.0f, 0.0f}};
    } else {
        cfg.sources = {
            {100000.0f, 1.0f, 0.0f, 0.0f},
            {300000.0f, 0.5f, 0.0f, 0.0f},
            {700000.0f, 0.3f, 0.0f, 0.0f},
        };
    }

    RadarEngine engine(cfg);
    engine.generate_signal();
    engine.run_fft();

    if (!args.json) {
        const auto peaks = engine.peak_positions();
        const auto freq  = engine.fft_freq();
        const float fs_khz = 1.0f / args.period_s / 1000.0f;
        std::cout << "Signal demo CLI\n";
        std::cout << std::format("  window      : {} samples\n", cfg.window_size);
        std::cout << std::format("  sample rate : {:.3g} kHz\n", fs_khz);
        std::cout << std::format("  IQ mix      : {}\n", cfg.iq_mix ? "yes" : "no");
        if (args.sig_freq_hz > 0.0f && !cfg.iq_mix) {
            const float diff = std::abs(args.base_freq_hz - args.sig_freq_hz);
            const float sumf = args.base_freq_hz + args.sig_freq_hz;
            std::cout << std::format("  [mixing demo]\n");
            std::cout << std::format("    signal      : {:.1f} Hz\n", args.sig_freq_hz);
            std::cout << std::format("    LO (mixer)  : {:.1f} Hz\n", args.base_freq_hz);
            std::cout << std::format("    difference  : {:.1f} Hz  (|LO - signal|)\n", diff);
            std::cout << std::format("    sum         : {:.1f} Hz  (LO + signal)\n", sumf);
        } else if (cfg.iq_mix) {
            std::cout << std::format("  LO freq     : {:.3g} kHz\n",
                                     cfg.base_freq_hz / 1000.0f);
            std::cout << std::format("  LPF         : {}\n",
                                     cfg.iq_filter ? "yes" : "no");
        }
        std::cout << std::format("  peaks       : {}\n", peaks.size());
        const bool low_freq = (args.sig_freq_hz > 0.0f && !cfg.iq_mix);
        for (auto p : peaks) {
            if (low_freq)
                std::cout << std::format("    {:.1f} Hz\n", freq[p]);
            else
                std::cout << std::format("    {:.1f} kHz\n", freq[p] / 1000.0f);
        }
        return 0;
    }

    print_json(engine, args);
    return 0;
}
