`timescale 1ns/1ps

// ============================================================================
// RISCV_Core_Tile - Reusable Hardened 2-Hart SMT Core + Private L2 Macro
// ============================================================================
// Matches one core quadrant (`RISCV_Core[X]`) of the multi-core SoC layout:
//   - 1x RISCV_Core (4-wide OoO, 2-way SMT, RV32IMFD + Sv32, zero peripherals)
//   - 1x Private L2_Cache (16 KB 4-way PIPT, 9 OpenRAMs, snoop_inval hook)
//
// Exposes flat, mirror-clean East-edge AXI ports (`m_mem_axi_*` 32b external
// memory/L3, `m_mmio_axi_*` 32b uncore MMIO, `snoop_inval_*`) and North/East
// control pins (`core_id[1:0]`, `msip/mtip/meip/seip_irq[1:0]`, `mtime_in`).
// ============================================================================
module RISCV_Core_Tile (
    input  logic        clk,
    input  logic        reset,
    input  logic        start,
    input  logic [1:0]  core_id,

    // Per-Hart Interrupt & Shared Timer Inputs (from SoC_Peripherals / Uncore)
    input  logic [1:0]  msip_irq,
    input  logic [1:0]  mtip_irq,
    input  logic [1:0]  meip_irq,
    input  logic [1:0]  seip_irq,
    input  logic [63:0] mtime_in,

    // External Cacheable Memory / L3 Spine AXI4 Master (32-bit, from L2_Cache)
    output logic [31:0] m_mem_axi_araddr,
    output logic [7:0]  m_mem_axi_arlen,
    output logic        m_mem_axi_arvalid,
    input  logic        m_mem_axi_arready,
    input  logic [31:0] m_mem_axi_rdata,
    input  logic        m_mem_axi_rlast,
    input  logic        m_mem_axi_rvalid,
    output logic        m_mem_axi_rready,
    input  logic [1:0]  m_mem_axi_rresp,
    output logic [31:0] m_mem_axi_awaddr,
    output logic [7:0]  m_mem_axi_awlen,
    output logic        m_mem_axi_awvalid,
    input  logic        m_mem_axi_awready,
    output logic [31:0] m_mem_axi_wdata,
    output logic        m_mem_axi_wlast,
    output logic        m_mem_axi_wvalid,
    input  logic        m_mem_axi_wready,
    output logic [3:0]  m_mem_axi_wstrb,
    input  logic [1:0]  m_mem_axi_bresp,
    input  logic        m_mem_axi_bvalid,
    output logic        m_mem_axi_bready,

    // Uncacheable MMIO AXI4 Master (32-bit, PA[31]==0 -> SoC_Peripherals / Uncore)
    output logic [31:0] m_mmio_axi_araddr,
    output logic [7:0]  m_mmio_axi_arlen,
    output logic        m_mmio_axi_arvalid,
    input  logic        m_mmio_axi_arready,
    input  logic [31:0] m_mmio_axi_rdata,
    input  logic        m_mmio_axi_rlast,
    input  logic        m_mmio_axi_rvalid,
    output logic        m_mmio_axi_rready,
    input  logic [1:0]  m_mmio_axi_rresp,
    output logic [31:0] m_mmio_axi_awaddr,
    output logic [7:0]  m_mmio_axi_awlen,
    output logic        m_mmio_axi_awvalid,
    input  logic        m_mmio_axi_awready,
    output logic [31:0] m_mmio_axi_wdata,
    output logic        m_mmio_axi_wlast,
    output logic        m_mmio_axi_wvalid,
    input  logic        m_mmio_axi_wready,
    output logic [3:0]  m_mmio_axi_wstrb,
    input  logic [1:0]  m_mmio_axi_bresp,
    input  logic        m_mmio_axi_bvalid,
    output logic        m_mmio_axi_bready,

    // Future Multi-Core Snoop Invalidation Port (L2_Cache)
    input  logic        snoop_inval_valid,
    input  logic [31:0] snoop_inval_addr,
    output logic        snoop_inval_ready
`ifdef SIMULATION
    ,
    // Simulation-only 4-Wide RVFI Commit Port (zero synthesis overhead)
    output logic [3:0]   rvfi_valid,
    output logic [15:0]  rvfi_hart_id,
    output logic [255:0] rvfi_order,
    output logic [127:0] rvfi_insn,
    output logic [3:0]   rvfi_trap,
    output logic [127:0] rvfi_trap_cause,
    output logic [7:0]   rvfi_mode,
    output logic [127:0] rvfi_pc_rdata,
    output logic [127:0] rvfi_pc_wdata,
    output logic [19:0]  rvfi_rd_addr,
    output logic [255:0] rvfi_rd_wdata,
    output logic [3:0]   rvfi_rd_is_fp,
    output logic [127:0] rvfi_mem_addr,
    output logic [31:0]  rvfi_mem_rmask,
    output logic [31:0]  rvfi_mem_wmask,
    output logic [255:0] rvfi_mem_rdata,
    output logic [255:0] rvfi_mem_wdata,
    output logic [127:0] rvfi_csr_mstatus,
    output logic [19:0]  rvfi_csr_fflags,
    output logic [127:0] rvfi_csr_satp
`endif
);

    // Internal 64-bit Core <-> Private L2_Cache AXI4 bus
    logic [1:0]  core_l2_arid;
    logic [31:0] core_l2_araddr;
    logic [7:0]  core_l2_arlen;
    logic        core_l2_arvalid;
    logic        core_l2_arready;
    logic [1:0]  core_l2_rid;
    logic [63:0] core_l2_rdata;
    logic        core_l2_rlast;
    logic        core_l2_rvalid;
    logic        core_l2_rready;
    logic [1:0]  core_l2_rresp;
    logic [31:0] core_l2_awaddr;
    logic [7:0]  core_l2_awlen;
    logic        core_l2_awvalid;
    logic        core_l2_awready;
    logic [63:0] core_l2_wdata;
    logic        core_l2_wlast;
    logic        core_l2_wvalid;
    logic        core_l2_wready;
    logic [7:0]  core_l2_wstrb;
    logic [1:0]  core_l2_bresp;
    logic        core_l2_bvalid;
    logic        core_l2_bready;

    logic [2:0]  l2_m_arsize_unused, l2_m_awsize_unused;
    logic [1:0]  l2_m_arburst_unused, l2_m_awburst_unused;
    logic        perf_l2_hit_pulse, perf_l2_miss_pulse, perf_l2_prefetch_pulse;

    RISCV_Core u_riscv_core (
        .clk                (clk),
        .reset              (reset),
        .start              (start),
        .core_id            (core_id),
        .msip_irq           (msip_irq),
        .mtip_irq           (mtip_irq),
        .meip_irq           (meip_irq),
        .seip_irq           (seip_irq),
        .mtime_in           (mtime_in),
        .m_mem_axi_arid     (core_l2_arid),
        .m_mem_axi_araddr   (core_l2_araddr),
        .m_mem_axi_arlen    (core_l2_arlen),
        .m_mem_axi_arvalid  (core_l2_arvalid),
        .m_mem_axi_arready  (core_l2_arready),
        .m_mem_axi_rid      (core_l2_rid),
        .m_mem_axi_rdata    (core_l2_rdata),
        .m_mem_axi_rlast    (core_l2_rlast),
        .m_mem_axi_rvalid   (core_l2_rvalid),
        .m_mem_axi_rready   (core_l2_rready),
        .m_mem_axi_rresp    (core_l2_rresp),
        .m_mem_axi_awaddr   (core_l2_awaddr),
        .m_mem_axi_awlen    (core_l2_awlen),
        .m_mem_axi_awvalid  (core_l2_awvalid),
        .m_mem_axi_awready  (core_l2_awready),
        .m_mem_axi_wdata    (core_l2_wdata),
        .m_mem_axi_wlast    (core_l2_wlast),
        .m_mem_axi_wvalid   (core_l2_wvalid),
        .m_mem_axi_wready   (core_l2_wready),
        .m_mem_axi_wstrb    (core_l2_wstrb),
        .m_mem_axi_bresp    (core_l2_bresp),
        .m_mem_axi_bvalid   (core_l2_bvalid),
        .m_mem_axi_bready   (core_l2_bready),
        .m_mmio_axi_araddr  (m_mmio_axi_araddr),
        .m_mmio_axi_arlen   (m_mmio_axi_arlen),
        .m_mmio_axi_arvalid (m_mmio_axi_arvalid),
        .m_mmio_axi_arready (m_mmio_axi_arready),
        .m_mmio_axi_rdata   (m_mmio_axi_rdata),
        .m_mmio_axi_rlast   (m_mmio_axi_rlast),
        .m_mmio_axi_rvalid  (m_mmio_axi_rvalid),
        .m_mmio_axi_rready  (m_mmio_axi_rready),
        .m_mmio_axi_rresp   (m_mmio_axi_rresp),
        .m_mmio_axi_awaddr  (m_mmio_axi_awaddr),
        .m_mmio_axi_awlen   (m_mmio_axi_awlen),
        .m_mmio_axi_awvalid (m_mmio_axi_awvalid),
        .m_mmio_axi_awready (m_mmio_axi_awready),
        .m_mmio_axi_wdata   (m_mmio_axi_wdata),
        .m_mmio_axi_wlast   (m_mmio_axi_wlast),
        .m_mmio_axi_wvalid  (m_mmio_axi_wvalid),
        .m_mmio_axi_wready  (m_mmio_axi_wready),
        .m_mmio_axi_wstrb   (m_mmio_axi_wstrb),
        .m_mmio_axi_bresp   (m_mmio_axi_bresp),
        .m_mmio_axi_bvalid  (m_mmio_axi_bvalid),
        .m_mmio_axi_bready  (m_mmio_axi_bready)
`ifdef SIMULATION
        ,
        .rvfi_valid         (rvfi_valid),
        .rvfi_hart_id       (rvfi_hart_id),
        .rvfi_order         (rvfi_order),
        .rvfi_insn          (rvfi_insn),
        .rvfi_trap          (rvfi_trap),
        .rvfi_trap_cause    (rvfi_trap_cause),
        .rvfi_mode          (rvfi_mode),
        .rvfi_pc_rdata      (rvfi_pc_rdata),
        .rvfi_pc_wdata      (rvfi_pc_wdata),
        .rvfi_rd_addr       (rvfi_rd_addr),
        .rvfi_rd_wdata      (rvfi_rd_wdata),
        .rvfi_rd_is_fp      (rvfi_rd_is_fp),
        .rvfi_mem_addr      (rvfi_mem_addr),
        .rvfi_mem_rmask     (rvfi_mem_rmask),
        .rvfi_mem_wmask     (rvfi_mem_wmask),
        .rvfi_mem_rdata     (rvfi_mem_rdata),
        .rvfi_mem_wdata     (rvfi_mem_wdata),
        .rvfi_csr_mstatus   (rvfi_csr_mstatus),
        .rvfi_csr_fflags    (rvfi_csr_fflags),
        .rvfi_csr_satp      (rvfi_csr_satp)
`endif
    );

    L2_Cache u_l2_cache (
        .clk                    (clk),
        .reset                  (reset),
        .s_axi_arid             (core_l2_arid),
        .s_axi_araddr           (core_l2_araddr),
        .s_axi_arlen            (core_l2_arlen),
        .s_axi_arvalid          (core_l2_arvalid),
        .s_axi_arready          (core_l2_arready),
        .s_axi_rid              (core_l2_rid),
        .s_axi_rdata            (core_l2_rdata),
        .s_axi_rresp            (core_l2_rresp),
        .s_axi_rlast            (core_l2_rlast),
        .s_axi_rvalid           (core_l2_rvalid),
        .s_axi_rready           (core_l2_rready),
        .s_axi_awaddr           (core_l2_awaddr),
        .s_axi_awlen            (core_l2_awlen),
        .s_axi_awvalid          (core_l2_awvalid),
        .s_axi_awready          (core_l2_awready),
        .s_axi_wdata            (core_l2_wdata),
        .s_axi_wstrb            (core_l2_wstrb),
        .s_axi_wlast            (core_l2_wlast),
        .s_axi_wvalid           (core_l2_wvalid),
        .s_axi_wready           (core_l2_wready),
        .s_axi_bresp            (core_l2_bresp),
        .s_axi_bvalid           (core_l2_bvalid),
        .s_axi_bready           (core_l2_bready),
        .m_axi_araddr           (m_mem_axi_araddr),
        .m_axi_arlen            (m_mem_axi_arlen),
        .m_axi_arsize           (l2_m_arsize_unused),
        .m_axi_arburst          (l2_m_arburst_unused),
        .m_axi_arvalid          (m_mem_axi_arvalid),
        .m_axi_arready          (m_mem_axi_arready),
        .m_axi_rdata            (m_mem_axi_rdata),
        .m_axi_rresp            (m_mem_axi_rresp),
        .m_axi_rlast            (m_mem_axi_rlast),
        .m_axi_rvalid           (m_mem_axi_rvalid),
        .m_axi_rready           (m_mem_axi_rready),
        .m_axi_awaddr           (m_mem_axi_awaddr),
        .m_axi_awlen            (m_mem_axi_awlen),
        .m_axi_awsize           (l2_m_awsize_unused),
        .m_axi_awburst          (l2_m_awburst_unused),
        .m_axi_awvalid          (m_mem_axi_awvalid),
        .m_axi_awready          (m_mem_axi_awready),
        .m_axi_wdata            (m_mem_axi_wdata),
        .m_axi_wstrb            (m_mem_axi_wstrb),
        .m_axi_wlast            (m_mem_axi_wlast),
        .m_axi_wvalid           (m_mem_axi_wvalid),
        .m_axi_wready           (m_mem_axi_wready),
        .m_axi_bresp            (m_mem_axi_bresp),
        .m_axi_bvalid           (m_mem_axi_bvalid),
        .m_axi_bready           (m_mem_axi_bready),
        .snoop_inval_valid      (snoop_inval_valid),
        .snoop_inval_addr       (snoop_inval_addr),
        .snoop_inval_ready      (snoop_inval_ready),
        .perf_l2_hit_pulse      (perf_l2_hit_pulse),
        .perf_l2_miss_pulse     (perf_l2_miss_pulse),
        .perf_l2_prefetch_pulse (perf_l2_prefetch_pulse)
    );

    logic _unused_tile;
    assign _unused_tile = &{1'b0, l2_m_arsize_unused, l2_m_arburst_unused,
                            l2_m_awsize_unused, l2_m_awburst_unused,
                            perf_l2_hit_pulse, perf_l2_miss_pulse, perf_l2_prefetch_pulse};

endmodule
