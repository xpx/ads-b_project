// Tier 3 Non-Tracing -O3 C++ Verilator Harness for AdsbRxCore (Stages 0–6a + AXI4-Lite CSR).
//
// Streams cs16 or cf32 (with optional 12-bit ADC quantization) 8 Msps IQ files at CLK_DIV=16
// (128 MHz), captures 8-beat m_axis_frame packets, and outputs frames.jsonl + stats.json.
// Compile with -DENABLE_FST_TRACE and --trace-fst for windowed FST waveform debugging.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

#include "VAdsbRxCore.h"
#include "verilated.h"
#ifdef ENABLE_FST_TRACE
#include "verilated_fst_c.h"
#endif

namespace fs = std::filesystem;

struct Config {
    std::string input_path;
    std::string format = "cs16";  // cs16 | cf32 | ci16 (alias of cs16)
    std::string rom_dir = "rtl/generated";
    std::string out_jsonl;
    std::string out_stats;
    int adc_bits = 12;
    bool align_msb = true;
    int clk_div = 16;
    int64_t offset_samples = 0;
    int64_t max_samples = -1;

    // CSR overrides matching RuntimeCsr defaults
    bool enable_dc_blocker = true;
    bool enable_dc_notch = true;
    bool enable_spur_blanker = true;
    bool enable_1bit_crc = true;
    bool enable_2bit_crc = true;
    bool enable_soft_gate = true;
    bool enable_icao_cache = true;
    bool require_icao_2bit = false;
    int dc_alpha_shift = 12;
    int dc_gate_thresh = 1024;
    double lo_offset_hz = 0.0;
    double modes_half_bw_hz = 1100000.0;
    int dc_notch_half_bins = 2;
    double det_snr_db = 11.0;
    double pre_snr_db = 7.5;
    double spur_thresh_db = 5.0;
    int spur_alpha_shift = 9;
    int os_cfar_alpha_shift = 7;
    int min_persist_hops = 1;
    int soft_gate_coeff = 96;
    int dup_suppress_samples = 960;

    // Optional windowed FST trace (only active in debug build)
    std::string trace_file;
    int64_t trace_start_sample = 0;
    int64_t trace_end_sample = -1;
};

struct DecodedFrame {
    uint32_t beats[8];
    uint64_t pay_hi;  // bits [111:48] (64b)
    uint64_t pay_lo;  // bits [47:0] (48b)
    uint32_t err_bits;
    uint32_t df;
    bool icao_hit;
    bool shift_ambig;
    bool iq_ovf;
    bool trig_ovf;
    uint64_t toa_uq48_16;
    int32_t freq_q1_31;
    int16_t cn0_q8_8;
    uint16_t seq_num;
};

static DecodedFrame unpack_beats(const uint32_t b[8]) {
    DecodedFrame f{};
    for (int i = 0; i < 8; ++i) f.beats[i] = b[i];
    f.pay_hi = (static_cast<uint64_t>(b[0]) << 32) | static_cast<uint64_t>(b[1]);
    f.pay_lo = (static_cast<uint64_t>(b[2]) << 16) | static_cast<uint64_t>((b[3] >> 16) & 0xFFFFu);
    uint32_t flags = b[3] & 0xFFFFu;
    f.err_bits = flags & 0x3u;
    f.df = (flags >> 2) & 0x1Fu;
    f.icao_hit = ((flags >> 7) & 1u) != 0;
    f.shift_ambig = ((flags >> 8) & 1u) != 0;
    f.iq_ovf = ((flags >> 9) & 1u) != 0;
    f.trig_ovf = ((flags >> 10) & 1u) != 0;
    f.toa_uq48_16 = (static_cast<uint64_t>(b[4]) << 32) | static_cast<uint64_t>(b[5]);
    f.freq_q1_31 = static_cast<int32_t>(b[6]);
    f.cn0_q8_8 = static_cast<int16_t>((b[7] >> 16) & 0xFFFFu);
    f.seq_num = static_cast<uint16_t>(b[7] & 0xFFFFu);
    return f;
}

static inline int16_t quantize_sample(float x, int adc_bits, bool align_msb) {
    const int32_t adc_max = (1 << (adc_bits - 1)) - 1;
    int32_t q = static_cast<int32_t>(std::nearbyint(static_cast<double>(x) * adc_max));
    if (q > adc_max) q = adc_max;
    if (q < -adc_max) q = -adc_max;
    if (align_msb && adc_bits < 16) {
        q <<= (16 - adc_bits);
    }
    return static_cast<int16_t>(q);
}

class SimRunner {
public:
    VAdsbRxCore dut;
    std::vector<DecodedFrame> frames;
    uint32_t cur_beats[8];
    int beat_idx = 0;
    uint64_t cycle = 0;
    bool trace_active = false;
#ifdef ENABLE_FST_TRACE
    VerilatedFstC* tfp = nullptr;
#endif

    inline void tick() {
        dut.aclk = 0;
        dut.eval();
#ifdef ENABLE_FST_TRACE
        if (tfp && trace_active) tfp->dump(cycle * 2);
#endif
        dut.aclk = 1;
        dut.eval();
#ifdef ENABLE_FST_TRACE
        if (tfp && trace_active) tfp->dump(cycle * 2 + 1);
#endif
        if (dut.m_axis_frame_tvalid && dut.m_axis_frame_tready) {
            cur_beats[beat_idx++] = dut.m_axis_frame_tdata;
            if (dut.m_axis_frame_tlast) {
                if (beat_idx == 8) {
                    frames.push_back(unpack_beats(cur_beats));
                }
                beat_idx = 0;
            } else if (beat_idx >= 8) {
                beat_idx = 0;
            }
        }
        ++cycle;
    }

    void reset() {
        dut.aresetn = 0;
        dut.s_axis_iq_tdata = 0;
        dut.s_axis_iq_tvalid = 0;
        dut.m_axis_frame_tready = 1;
        dut.s_axil_ctrl_awaddr = 0;
        dut.s_axil_ctrl_awvalid = 0;
        dut.s_axil_ctrl_wdata = 0;
        dut.s_axil_ctrl_wstrb = 0xF;
        dut.s_axil_ctrl_wvalid = 0;
        dut.s_axil_ctrl_bready = 1;
        dut.s_axil_ctrl_araddr = 0;
        dut.s_axil_ctrl_arvalid = 0;
        dut.s_axil_ctrl_rready = 1;
        for (int i = 0; i < 8; ++i) tick();
        dut.aresetn = 1;
        for (int i = 0; i < 4; ++i) tick();
    }

    void axil_write(uint8_t addr, uint32_t data) {
        dut.s_axil_ctrl_awaddr = addr;
        dut.s_axil_ctrl_wdata = data;
        dut.s_axil_ctrl_wstrb = 0xF;
        dut.s_axil_ctrl_awvalid = 1;
        dut.s_axil_ctrl_wvalid = 1;
        while (true) {
            bool ok = dut.s_axil_ctrl_awready && dut.s_axil_ctrl_wready;
            tick();
            if (ok) break;
        }
        dut.s_axil_ctrl_awvalid = 0;
        dut.s_axil_ctrl_wvalid = 0;
        while (!dut.s_axil_ctrl_bvalid) tick();
        tick();
    }

    uint32_t axil_read(uint8_t addr) {
        dut.s_axil_ctrl_araddr = addr;
        dut.s_axil_ctrl_arvalid = 1;
        while (true) {
            bool ok = dut.s_axil_ctrl_arready;
            tick();
            if (ok) break;
        }
        dut.s_axil_ctrl_arvalid = 0;
        while (!dut.s_axil_ctrl_rvalid) tick();
        uint32_t v = dut.s_axil_ctrl_rdata;
        tick();
        return v;
    }

    void configure_csr(const Config& cfg) {
        constexpr double fs_hz = 8000000.0;
        constexpr double bin_sp = fs_hz / 1792.0;

        uint32_t ctrl = (cfg.enable_dc_blocker ? 1u : 0u)
                      | ((cfg.enable_dc_notch ? 1u : 0u) << 1)
                      | ((cfg.enable_spur_blanker ? 1u : 0u) << 2)
                      | ((cfg.enable_1bit_crc ? 1u : 0u) << 3)
                      | ((cfg.enable_2bit_crc ? 1u : 0u) << 4)
                      | ((cfg.enable_soft_gate ? 1u : 0u) << 5)
                      | ((cfg.enable_icao_cache ? 1u : 0u) << 6)
                      | ((cfg.require_icao_2bit ? 1u : 0u) << 7);

        uint32_t stage0_cfg = (static_cast<uint32_t>(cfg.dc_alpha_shift) & 0xFu)
                            | ((static_cast<uint32_t>(cfg.dc_gate_thresh) & 0xFFFFu) << 16);

        int32_t lo_bin = static_cast<int32_t>(std::llround(cfg.lo_offset_hz / bin_sp));
        uint32_t half_bw = static_cast<uint32_t>(cfg.modes_half_bw_hz / bin_sp) & 0x7FFu;
        uint32_t stage2_band = (static_cast<uint32_t>(lo_bin) & 0xFFFu)
                             | (half_bw << 12)
                             | ((static_cast<uint32_t>(cfg.dc_notch_half_bins) & 0xFu) << 24);

        uint32_t det_q8 = static_cast<uint32_t>(std::llround(std::pow(10.0, cfg.det_snr_db / 10.0) * 256.0)) & 0xFFFFu;
        uint32_t pre_q8 = static_cast<uint32_t>(std::llround(std::pow(10.0, cfg.pre_snr_db / 10.0) * 256.0)) & 0xFFFFu;
        uint32_t spur_q8 = static_cast<uint32_t>(std::llround(std::pow(10.0, cfg.spur_thresh_db / 10.0) * 256.0)) & 0xFFFFu;

        uint32_t stage2_thresh = det_q8 | (pre_q8 << 16);
        uint32_t stage2_spur = spur_q8
                             | ((static_cast<uint32_t>(cfg.spur_alpha_shift) & 0xFu) << 16)
                             | ((static_cast<uint32_t>(cfg.os_cfar_alpha_shift) & 0xFu) << 20)
                             | ((static_cast<uint32_t>(cfg.min_persist_hops) & 0xFu) << 24);

        uint32_t stage5_cfg = (static_cast<uint32_t>(cfg.soft_gate_coeff) & 0xFFu)
                            | ((static_cast<uint32_t>(cfg.dup_suppress_samples) & 0xFFFFu) << 16);

        int32_t lo_q1_31 = static_cast<int32_t>(std::llround((cfg.lo_offset_hz / fs_hz) * 2147483648.0));

        axil_write(0x00, ctrl);
        axil_write(0x04, stage0_cfg);
        axil_write(0x08, stage2_band);
        axil_write(0x0C, stage2_thresh);
        axil_write(0x10, stage2_spur);
        axil_write(0x14, stage5_cfg);
        axil_write(0x18, static_cast<uint32_t>(lo_q1_31));
    }
};

static bool parse_args(int argc, char** argv, Config& cfg) {
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        auto need = [&](const std::string& name) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for " << name << "\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--input") cfg.input_path = need(a);
        else if (a == "--format") cfg.format = need(a);
        else if (a == "--rom-dir") cfg.rom_dir = need(a);
        else if (a == "--out-jsonl") cfg.out_jsonl = need(a);
        else if (a == "--out-stats") cfg.out_stats = need(a);
        else if (a == "--adc-bits") cfg.adc_bits = std::stoi(need(a));
        else if (a == "--no-align-msb") cfg.align_msb = false;
        else if (a == "--clk-div") cfg.clk_div = std::stoi(need(a));
        else if (a == "--offset-samples") cfg.offset_samples = std::stoll(need(a));
        else if (a == "--max-samples") cfg.max_samples = std::stoll(need(a));
        else if (a == "--lo-offset-hz") cfg.lo_offset_hz = std::stod(need(a));
        else if (a == "--det-snr-db") cfg.det_snr_db = std::stod(need(a));
        else if (a == "--dc-alpha-shift") cfg.dc_alpha_shift = std::stoi(need(a));
        else if (a == "--dc-gate-thresh") cfg.dc_gate_thresh = std::stoi(need(a));
        else if (a == "--min-persist-hops") cfg.min_persist_hops = std::stoi(need(a));
        else if (a == "--soft-gate-coeff") cfg.soft_gate_coeff = std::stoi(need(a));
        else if (a == "--disable-dc-blocker") cfg.enable_dc_blocker = false;
        else if (a == "--disable-dc-notch") cfg.enable_dc_notch = false;
        else if (a == "--disable-spur-blanker") cfg.enable_spur_blanker = false;
        else if (a == "--disable-1bit") cfg.enable_1bit_crc = false;
        else if (a == "--disable-2bit") cfg.enable_2bit_crc = false;
        else if (a == "--disable-soft-gate") cfg.enable_soft_gate = false;
        else if (a == "--disable-icao-cache") cfg.enable_icao_cache = false;
        else if (a == "--require-icao-2bit") cfg.require_icao_2bit = true;
        else if (a == "--trace-file") cfg.trace_file = need(a);
        else if (a == "--trace-start-sample") cfg.trace_start_sample = std::stoll(need(a));
        else if (a == "--trace-end-sample") cfg.trace_end_sample = std::stoll(need(a));
        else {
            std::cerr << "Unknown option: " << a << "\n";
            return false;
        }
    }
    return !cfg.input_path.empty();
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    Config cfg;
    if (!parse_args(argc, argv, cfg)) {
        std::cerr << "Usage: adsb_verilator_sim --input <iq_file> [--format cs16|cf32] "
                     "[--rom-dir rtl/generated] [--out-jsonl out.jsonl] [--out-stats stats.json]\n";
        return 2;
    }

    // Resolve all paths BEFORE chdir'ing into rom_dir so $readmemh("./*.hex") works cleanly
    fs::path in_abs = fs::absolute(cfg.input_path);
    fs::path rom_abs = fs::absolute(cfg.rom_dir);
    fs::path jsonl_abs = cfg.out_jsonl.empty() ? fs::path() : fs::absolute(cfg.out_jsonl);
    fs::path stats_abs = cfg.out_stats.empty() ? fs::path() : fs::absolute(cfg.out_stats);
    fs::path trace_abs = cfg.trace_file.empty() ? fs::path() : fs::absolute(cfg.trace_file);

    if (chdir(rom_abs.c_str()) != 0) {
        std::cerr << "Failed to chdir to rom_dir: " << rom_abs << "\n";
        return 1;
    }

    std::ifstream ifs(in_abs, std::ios::binary);
    if (!ifs) {
        std::cerr << "Failed to open input IQ file: " << in_abs << "\n";
        return 1;
    }

    const bool is_cf32 = (cfg.format == "cf32");
    const size_t bytes_per_sample = is_cf32 ? 8 : 4;
    if (cfg.offset_samples > 0) {
        ifs.seekg(static_cast<std::streamoff>(cfg.offset_samples * static_cast<int64_t>(bytes_per_sample)));
    }

    SimRunner sim;
#ifdef ENABLE_FST_TRACE
    if (!trace_abs.empty()) {
        Verilated::traceEverOn(true);
        sim.tfp = new VerilatedFstC();
        sim.dut.trace(sim.tfp, 99);
        sim.tfp->open(trace_abs.c_str());
    }
#endif

    auto t0 = std::chrono::steady_clock::now();
    sim.reset();
    sim.configure_csr(cfg);

    constexpr size_t CHUNK_SAMPLES = 65536;
    std::vector<int16_t> buf_cs16;
    std::vector<float> buf_cf32;
    if (is_cf32) buf_cf32.resize(CHUNK_SAMPLES * 2);
    else buf_cs16.resize(CHUNK_SAMPLES * 2);

    int64_t samples_processed = 0;
    const int clk_div = std::max(1, cfg.clk_div);

    while (ifs) {
        size_t want = CHUNK_SAMPLES;
        if (cfg.max_samples >= 0) {
            int64_t rem = cfg.max_samples - samples_processed;
            if (rem <= 0) break;
            want = static_cast<size_t>(std::min<int64_t>(want, rem));
        }

        size_t got = 0;
        if (is_cf32) {
            ifs.read(reinterpret_cast<char*>(buf_cf32.data()), static_cast<std::streamsize>(want * 8));
            got = static_cast<size_t>(ifs.gcount()) / 8;
        } else {
            ifs.read(reinterpret_cast<char*>(buf_cs16.data()), static_cast<std::streamsize>(want * 4));
            got = static_cast<size_t>(ifs.gcount()) / 4;
        }
        if (got == 0) break;

        for (size_t i = 0; i < got; ++i) {
            int16_t si, sq;
            if (is_cf32) {
                si = quantize_sample(buf_cf32[2 * i], cfg.adc_bits, cfg.align_msb);
                sq = quantize_sample(buf_cf32[2 * i + 1], cfg.adc_bits, cfg.align_msb);
            } else {
                si = buf_cs16[2 * i];
                sq = buf_cs16[2 * i + 1];
            }
            const int64_t cur_s = samples_processed;
            if (!trace_abs.empty()) {
                sim.trace_active = (cur_s >= cfg.trace_start_sample) &&
                                   (cfg.trace_end_sample < 0 || cur_s <= cfg.trace_end_sample);
            }

            uint32_t word = (static_cast<uint32_t>(static_cast<uint16_t>(sq)) << 16)
                          | static_cast<uint32_t>(static_cast<uint16_t>(si));
            sim.dut.s_axis_iq_tdata = word;
            sim.dut.s_axis_iq_tvalid = 1;
            sim.tick();
            sim.dut.s_axis_iq_tvalid = 0;
            for (int c = 1; c < clk_div; ++c) {
                sim.tick();
            }
            ++samples_processed;
        }
    }

    // Drain pipeline tail
    for (int i = 0; i < 8000; ++i) sim.tick();

    // Read CSR statistics
    uint32_t status_flags = sim.axil_read(0x20);
    uint32_t trig_rx      = sim.axil_read(0x24);
    uint32_t trig_served  = sim.axil_read(0x28);
    uint32_t drop_fifo    = sim.axil_read(0x2C);
    uint32_t drop_stale   = sim.axil_read(0x30);
    uint32_t ring_overrun = sim.axil_read(0x34);
    uint32_t frames_out   = sim.axil_read(0x38);
    uint32_t frame_drop   = sim.axil_read(0x3C);

    auto t1 = std::chrono::steady_clock::now();
    double elapsed_s = std::chrono::duration<double>(t1 - t0).count();
    double ksps = elapsed_s > 0.0 ? (samples_processed / 1000.0) / elapsed_s : 0.0;

#ifdef ENABLE_FST_TRACE
    if (sim.tfp) {
        sim.tfp->close();
        delete sim.tfp;
    }
#endif

    // Write frames.jsonl (identical schema to sim/golden_model/stage6a_framing.py)
    if (!jsonl_abs.empty()) {
        if (jsonl_abs.has_parent_path()) fs::create_directories(jsonl_abs.parent_path());
        std::ofstream ofs(jsonl_abs);
        for (const auto& f : sim.frames) {
            char pay_hex[32];
            std::snprintf(pay_hex, sizeof(pay_hex), "%016llx%012llx",
                          static_cast<unsigned long long>(f.pay_hi),
                          static_cast<unsigned long long>(f.pay_lo));
            char icao_hex[16];
            std::snprintf(icao_hex, sizeof(icao_hex), "%06llx",
                          static_cast<unsigned long long>((f.pay_hi >> 32) & 0xFFFFFFULL));
            double toa_samples = static_cast<double>(f.toa_uq48_16) / 65536.0;
            double freq_hz = (static_cast<double>(f.freq_q1_31) / 2147483648.0) * 8000000.0;
            double cn0_dbhz = static_cast<double>(f.cn0_q8_8) / 256.0;

            ofs << "{\"seq\":" << f.seq_num
                << ",\"payload\":\"" << pay_hex << "\""
                << ",\"avr\":\"*" << pay_hex << ";\""
                << ",\"df\":" << f.df
                << ",\"icao\":\"" << icao_hex << "\""
                << ",\"err_bits\":" << f.err_bits
                << ",\"icao_hit\":" << (f.icao_hit ? "true" : "false")
                << ",\"shift_ambig\":" << (f.shift_ambig ? "true" : "false")
                << ",\"toa_samples\":" << std::fixed << std::setprecision(6) << toa_samples
                << ",\"toa_uq48_16\":" << f.toa_uq48_16
                << ",\"freq_hz\":" << std::fixed << std::setprecision(3) << freq_hz
                << ",\"freq_q1_31\":" << f.freq_q1_31
                << ",\"cn0_dbhz\":" << std::fixed << std::setprecision(4) << cn0_dbhz
                << ",\"cn0_q8_8\":" << f.cn0_q8_8
                << "}\n";
        }
    }

    // Write stats.json
    if (!stats_abs.empty()) {
        if (stats_abs.has_parent_path()) fs::create_directories(stats_abs.parent_path());
        std::ofstream ofs(stats_abs);
        ofs << "{\n"
            << "  \"samples_processed\": " << samples_processed << ",\n"
            << "  \"cycles\": " << sim.cycle << ",\n"
            << "  \"elapsed_s\": " << std::fixed << std::setprecision(4) << elapsed_s << ",\n"
            << "  \"throughput_ksps\": " << std::fixed << std::setprecision(2) << ksps << ",\n"
            << "  \"frames_captured\": " << sim.frames.size() << ",\n"
            << "  \"status_flags\": " << status_flags << ",\n"
            << "  \"triggers_rx\": " << trig_rx << ",\n"
            << "  \"triggers_served\": " << trig_served << ",\n"
            << "  \"dropped_fifo_full\": " << drop_fifo << ",\n"
            << "  \"dropped_stale\": " << drop_stale << ",\n"
            << "  \"ring_overrun\": " << ring_overrun << ",\n"
            << "  \"frames_out\": " << frames_out << ",\n"
            << "  \"frame_drop\": " << frame_drop << "\n"
            << "}\n";
    }

    return 0;
}
