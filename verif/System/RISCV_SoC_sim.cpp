// ============================================================================
// verif/System/RISCV_SoC_sim.cpp
// Scalable C++ Verilator System-Simulation Runner for RISCV_SoC_Top
//
// Features:
//   - Boots RISCV_SoC_Top (with -DBOOT_TO_RAM) directly into 0x8000_0000
//   - Loads arbitrary RV32IMFD .hex (Verilog $readmemh) or .bin images into
//     Axi4SparseMemory via 32-bit Read-Write Axi4Slave32
//   - Monitors AXI4 channel stability (AR / AW / W valid-before-ready)
//   - Detects riscv-tests-style `tohost` writes (1 = PASS, !=1 = FAIL)
//   - Enforces configurable watchdog cycle timeout and returns 0/1 for CI
// ============================================================================
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "VRISCV_SoC_Top.h"
#include "axi4_dv.hpp"
#include "dv_harness.hpp"
#include "rv32_iss.hpp"

namespace {

void print_usage(const char* prog) {
    std::cout << "Usage: " << prog << " (--hex <path> | --bin <path>) [options]\n"
              << "Options:\n"
              << "  --hex <path>         Load Verilog $readmemh 32-bit word .hex image\n"
              << "  --bin <path>         Load raw little-endian .bin image\n"
              << "  --base <addr>        Load base address (default: 0x80000000)\n"
              << "  --tohost <addr>      tohost word address (default: 0x8FFFFFF0)\n"
              << "  --max-cycles <N>     Watchdog cycle limit (default: 100000)\n"
              << "  --axi-mode <mode>    fast | slow_wr | rand_bp (default: fast)\n"
              << "  --dram-latency <N>   Fixed DRAM first-beat read latency cycles (default: 0)\n"
              << "  --seed <val>         PRNG seed for AXI backpressure (default: 0x20261203)\n"
              << "  --vcd | --trace      Enable VCD waveform dump\n"
              << "  --vcd-file <path>    VCD output path (default: verif/System/RISCV_SoC_sim.vcd)\n"
              << "  --cosim              Enable lockstep 2-hart RV32IMFD+Sv32 ISS differential co-simulation\n"
              << "  --num-harts <N>      Number of hardware threads in ISS (default: 2)\n"
              << "  --dump-mem <A:N>     On PASS, dump N 32-bit RAM words starting at address A\n"
              << "  --no-axi-check       Disable Axi4StabilityMonitor\n";
}

dv::axi4::AxiMode parse_axi_mode(const std::string& s) {
    if (s == "fast")    return dv::axi4::AXI_FAST;
    if (s == "slow_wr") return dv::axi4::AXI_SLOW_WR;
    if (s == "rand_bp") return dv::axi4::AXI_RAND_BP;
    std::cerr << "ERROR: Unknown --axi-mode '" << s << "' (use fast|slow_wr|rand_bp)\n";
    std::exit(2);
}

}  // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    std::string hex_path;
    std::string bin_path;
    uint32_t    base_addr   = 0x80000000U;
    uint32_t    tohost_addr = 0x8FFFFFF0U;
    uint64_t    max_cycles  = 100000ULL;
    uint32_t    seed        = 0x20261203U;
    uint32_t    num_harts   = 2U;
    int         dram_lat    = 0;
    bool        enable_vcd  = false;
    bool        enable_cosim = false;
    bool        axi_check   = true;
    uint32_t    dump_mem_addr  = 0U;
    uint32_t    dump_mem_words = 0U;
    std::string vcd_path    = "verif/System/RISCV_SoC_sim.vcd";
    dv::axi4::AxiMode axi_mode = dv::axi4::AXI_FAST;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            print_usage(argv[0]);
            return 0;
        } else if (arg == "--hex" && i + 1 < argc) {
            hex_path = argv[++i];
        } else if (arg == "--bin" && i + 1 < argc) {
            bin_path = argv[++i];
        } else if (arg == "--base" && i + 1 < argc) {
            base_addr = static_cast<uint32_t>(std::stoul(argv[++i], nullptr, 0));
        } else if (arg == "--tohost" && i + 1 < argc) {
            tohost_addr = static_cast<uint32_t>(std::stoul(argv[++i], nullptr, 0));
        } else if (arg == "--max-cycles" && i + 1 < argc) {
            max_cycles = static_cast<uint64_t>(std::stoull(argv[++i], nullptr, 0));
        } else if (arg == "--axi-mode" && i + 1 < argc) {
            axi_mode = parse_axi_mode(argv[++i]);
        } else if (arg == "--dram-latency" && i + 1 < argc) {
            dram_lat = std::stoi(argv[++i]);
        } else if (arg == "--seed" && i + 1 < argc) {
            seed = static_cast<uint32_t>(std::stoul(argv[++i], nullptr, 0));
        } else if (arg == "--vcd" || arg == "--trace") {
            enable_vcd = true;
        } else if ((arg == "--vcd-file" || arg == "--trace-file") && i + 1 < argc) {
            vcd_path = argv[++i];
        } else if (arg == "--cosim") {
            enable_cosim = true;
        } else if (arg == "--num-harts" && i + 1 < argc) {
            num_harts = static_cast<uint32_t>(std::stoul(argv[++i], nullptr, 0));
        } else if (arg == "--dump-mem" && i + 1 < argc) {
            std::string spec = argv[++i];
            auto colon = spec.find(':');
            if (colon == std::string::npos) {
                std::cerr << "ERROR: --dump-mem requires <addr>:<words> (e.g. 0x800F0000:36)\n";
                return 2;
            }
            dump_mem_addr  = static_cast<uint32_t>(std::stoul(spec.substr(0, colon), nullptr, 0));
            dump_mem_words = static_cast<uint32_t>(std::stoul(spec.substr(colon + 1), nullptr, 0));
        } else if (arg == "--no-axi-check") {
            axi_check = false;
        } else {
            std::cerr << "ERROR: Unknown argument '" << arg << "'\n";
            print_usage(argv[0]);
            return 2;
        }
    }

    if (hex_path.empty() && bin_path.empty()) {
        std::cerr << "ERROR: Must specify --hex <path> or --bin <path>\n";
        print_usage(argv[0]);
        return 2;
    }

    dv::SimContext<VRISCV_SoC_Top> sim(enable_vcd, vcd_path);
    auto*                          dut = sim.dut.get();

    dv::axi4::Axi4Slave32 ram(seed);
    ram.read_latency_cycles = dram_lat;
    dv::iss::Rv32Iss iss(num_harts);
    if (!hex_path.empty()) {
        if (!ram.mem.load_hex_words32(hex_path, base_addr)) {
            std::cerr << "ERROR: Failed to load hex file: " << hex_path << "\n";
            return 2;
        }
        if (enable_cosim && !iss.mem.load_hex_words32(hex_path, base_addr)) {
            std::cerr << "ERROR: ISS failed to load hex file: " << hex_path << "\n";
            return 2;
        }
    } else {
        if (!ram.mem.load_bin(bin_path, base_addr)) {
            std::cerr << "ERROR: Failed to load bin file: " << bin_path << "\n";
            return 2;
        }
        if (enable_cosim && !iss.mem.load_bin(bin_path, base_addr)) {
            std::cerr << "ERROR: ISS failed to load bin file: " << bin_path << "\n";
            return 2;
        }
    }

    bool     tohost_hit = false;
    uint32_t tohost_val = 0;
    const uint32_t tohost_word_addr = tohost_addr & ~0x3U;

    ram.on_write_cb = [&](uint32_t addr, uint8_t strb, uint32_t /*data*/) {
        if ((addr & ~0x3U) == tohost_word_addr && strb != 0) {
            uint32_t v = ram.mem.read_u32(tohost_word_addr);
            if (v != 0U && !tohost_hit) {
                tohost_hit = true;
                tohost_val = v;
            }
        }
    };

    dv::axi4::Axi4StabilityMonitor axi_mon;

    // Reset sequence
    dut->reset    = 1;
    dut->start    = 0;
    dut->uart_rx  = 1;
    dut->gpio_in  = 0;
    dut->spi_miso = 0;
    ram.drive_reset_outputs(dut);
    for (int c = 0; c < 4; ++c) {
        sim.tick();
    }
    dut->reset = 0;
    sim.tick();
    dut->start = 1;

    std::string           axi_err;
    std::string           cosim_err;
    uint64_t              axi_reads     = 0;
    uint64_t              axi_writes    = 0;
    uint64_t              retired_insns = 0;
    std::vector<uint64_t> retired_hart(num_harts, 0ULL);

    while (sim.cycle < max_cycles) {
        dut->clk = 0;
        // External pin-level loopbacks for full-SoC peripheral testing
        dut->uart_rx  = dut->uart_tx;
        dut->gpio_in  = dut->gpio_out & dut->gpio_oe;
        dut->spi_miso = dut->spi_mosi;
        ram.drive_outputs(dut, axi_mode);
        dut->eval();
        if (sim.tfp) sim.tfp->dump(sim.sim_time++);

        if (axi_check) {
            axi_err = axi_mon.check_ar(dut->m_axi_arvalid, dut->m_axi_arready,
                                       dut->m_axi_araddr, dut->m_axi_arlen, 2, 1);
            if (!axi_err.empty()) break;
            axi_err = axi_mon.check_aw(dut->m_axi_awvalid, dut->m_axi_awready,
                                       dut->m_axi_awaddr);
            if (!axi_err.empty()) break;
            axi_err = axi_mon.check_w(dut->m_axi_wvalid, dut->m_axi_wready,
                                      dut->m_axi_wdata, dut->m_axi_wstrb, dut->m_axi_wlast);
            if (!axi_err.empty()) break;
        }

        if (dut->m_axi_arvalid && dut->m_axi_arready) axi_reads++;
        if (dut->m_axi_awvalid && dut->m_axi_awready) axi_writes++;

        ram.step_before_posedge(dut, axi_mode);

        dut->clk = 1;
        dut->eval();
        if (sim.tfp) sim.tfp->dump(sim.sim_time++);
        sim.cycle++;

        if (enable_cosim && dut->rvfi_valid) {
            constexpr int RVFI_NRET = 4;
            for (int k = 0; k < RVFI_NRET; ++k) {
                if (((dut->rvfi_valid >> k) & 1U) == 0U) continue;
                dv::iss::RvfiCommit dut_c{};
                dut_c.hart_id     = static_cast<uint8_t>((dut->rvfi_hart_id >> (k * 4)) & 0xFU);
                dut_c.order       = (static_cast<uint64_t>(dut->rvfi_order[2 * k + 1]) << 32) |
                                    static_cast<uint64_t>(dut->rvfi_order[2 * k]);
                dut_c.insn        = static_cast<uint32_t>(dut->rvfi_insn[k]);
                dut_c.trap        = (((dut->rvfi_trap >> k) & 1U) != 0U);
                dut_c.trap_cause  = static_cast<uint32_t>(dut->rvfi_trap_cause[k]);
                dut_c.mode        = static_cast<uint8_t>((dut->rvfi_mode >> (k * 2)) & 0x3U);
                dut_c.pc_rdata    = static_cast<uint32_t>(dut->rvfi_pc_rdata[k]);
                dut_c.pc_wdata    = static_cast<uint32_t>(dut->rvfi_pc_wdata[k]);
                dut_c.rd_addr     = static_cast<uint8_t>((dut->rvfi_rd_addr >> (k * 5)) & 0x1FU);
                dut_c.rd_wdata    = (static_cast<uint64_t>(dut->rvfi_rd_wdata[2 * k + 1]) << 32) |
                                    static_cast<uint64_t>(dut->rvfi_rd_wdata[2 * k]);
                dut_c.rd_is_fp    = (((dut->rvfi_rd_is_fp >> k) & 1U) != 0U);
                dut_c.mem_addr    = static_cast<uint32_t>(dut->rvfi_mem_addr[k]);
                dut_c.mem_rmask   = static_cast<uint8_t>((dut->rvfi_mem_rmask >> (k * 8)) & 0xFFU);
                dut_c.mem_wmask   = static_cast<uint8_t>((dut->rvfi_mem_wmask >> (k * 8)) & 0xFFU);
                dut_c.mem_rdata   = (static_cast<uint64_t>(dut->rvfi_mem_rdata[2 * k + 1]) << 32) |
                                    static_cast<uint64_t>(dut->rvfi_mem_rdata[2 * k]);
                dut_c.mem_wdata   = (static_cast<uint64_t>(dut->rvfi_mem_wdata[2 * k + 1]) << 32) |
                                    static_cast<uint64_t>(dut->rvfi_mem_wdata[2 * k]);
                dut_c.csr_mstatus = static_cast<uint32_t>(dut->rvfi_csr_mstatus[k]);
                dut_c.csr_fflags  = static_cast<uint8_t>((dut->rvfi_csr_fflags >> (k * 5)) & 0x1FU);
                dut_c.csr_satp    = static_cast<uint32_t>(dut->rvfi_csr_satp[k]);

                if (dut_c.hart_id >= num_harts) {
                    cosim_err = "COSIM INVALID HART_ID cycle=" + std::to_string(sim.cycle) +
                                " hart=" + std::to_string(dut_c.hart_id) +
                                " (num_harts=" + std::to_string(num_harts) + ")";
                    break;
                }
                dv::iss::RvfiCommit exp_c = iss.step(dut_c.hart_id, dut_c, sim.cycle);
                cosim_err = dv::iss::Rv32Iss::compare(sim.cycle, dut_c, exp_c);
                if (!cosim_err.empty()) break;
                retired_insns++;
                retired_hart[dut_c.hart_id]++;
            }
            if (!cosim_err.empty()) break;
        }

        if (tohost_hit) break;
    }

    if (!cosim_err.empty()) {
        std::cerr << "FAIL [COSIM] " << cosim_err << " (retired=" << retired_insns << ")\n";
        return 1;
    }

    if (!axi_err.empty()) {
        std::cerr << "FAIL [AXI4-PROTOCOL] cycle=" << sim.cycle << ": " << axi_err << "\n";
        return 1;
    }

    if (!tohost_hit) {
        std::cerr << "FAIL [TIMEOUT] No non-zero write to tohost (" << dv::fmt_hex32(tohost_word_addr)
                  << ") within " << max_cycles << " cycles (axi_rd=" << axi_reads
                  << ", axi_wr=" << axi_writes;
        if (enable_cosim) {
            std::cerr << ", retired=" << retired_insns;
            for (uint32_t h = 0; h < num_harts; ++h) {
                std::cerr << ", h" << h << "_pc=" << dv::fmt_hex32(iss.harts[h].pc)
                          << "(n=" << retired_hart[h] << ")";
            }
        }
        std::cerr << ")\n";
        return 1;
    }

    if (tohost_val == 1U) {
        std::cout << "PASS tohost=" << dv::fmt_hex32(tohost_val)
                  << " cycles=" << sim.cycle
                  << " axi_rd=" << axi_reads
                  << " axi_wr=" << axi_writes;
        if (enable_cosim) {
            std::cout << " retired=" << retired_insns << " (";
            for (uint32_t h = 0; h < num_harts; ++h) {
                if (h > 0) std::cout << ",";
                std::cout << "h" << h << "=" << retired_hart[h];
            }
            std::cout << ")";
            if (iss.rvwmo_precommit_loads > 0) {
                std::cout << " rvwmo_pre=" << iss.rvwmo_precommit_loads;
            }
        }
        std::cout << "\n";
        if (dump_mem_words > 0U) {
            std::cout << "MEM_DUMP " << dv::fmt_hex32(dump_mem_addr) << ":";
            for (uint32_t i = 0; i < dump_mem_words; ++i) {
                std::cout << " " << dv::fmt_hex32(ram.mem.read_u32(dump_mem_addr + i * 4U));
            }
            std::cout << "\n";
        }
        return 0;
    }

    uint32_t fail_id = tohost_val >> 1;
    std::cerr << "FAIL tohost=" << dv::fmt_hex32(tohost_val)
              << " test_case=" << fail_id
              << " cycles=" << sim.cycle
              << " axi_rd=" << axi_reads
              << " axi_wr=" << axi_writes << "\n";
    return 1;
}
