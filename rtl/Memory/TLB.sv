`timescale 1ns/1ps

// ============================================================================
// TLB — Parameterized Fully-Associative Sv32 Translation Lookaside Buffer
// ============================================================================
// Features:
//   - Parameterized ENTRIES (power of 2, default 16) and IS_ITLB (1=I, 0=D)
//   - 0-cycle Bare-mode bypass (satp.MODE==0 or effective priv == M-mode)
//   - Supports mstatus.MPRV + mstatus.MPP on D-TLB (never on I-TLB)
//   - 4 KB pages and 4 MB superpages (VPN[0] wildcarded, PPN[0] = VA[21:12])
//   - 9-bit Sv32 ASID tagging + Global (G) bit matching across all ASIDs
//   - Full RISC-V Sv32 + Svade permission & A/D checking (R/W/X/U/A/D, SUM/MXR)
//   - Binary Tree-PLRU replacement (invalid entries prioritized first)
//   - All 4 RISC-V SFENCE.VMA invalidation modes (rs1/rs2 zero/nonzero)
// ============================================================================
module TLB #(
    parameter int ENTRIES = 16,
    parameter bit IS_ITLB = 1'b0
) (
    input  logic        clk,
    input  logic        reset,

    // Translation Lookup Interface
    input  logic        req_valid,
    input  logic        req_hart,        // Requesting hardware thread ID (0 or 1 in Phase 5 SMT)
    input  logic        req_is_store,    // D-TLB only: 1=store, 0=load
    input  logic [31:0] req_va,

    // CSR / Privilege Context
    input  logic [31:0] satp,            // {MODE[31], ASID[30:22], PPN[21:0]}
    input  logic [1:0]  priv_mode,       // 2'b11=M, 2'b01=S, 2'b00=U
    input  logic        mstatus_sum,     // Permit Supervisor User Memory access
    input  logic        mstatus_mxr,     // Make eXecutable Readable
    input  logic        mstatus_mprv,    // Modify Privilege (D-TLB only)
    input  logic [1:0]  mstatus_mpp,     // Effective privilege when MPRV=1 in M-mode

    // Lookup Outputs (combinational single-cycle)
    output logic        tlb_hit,         // 1 on Bare bypass or CAM match (including perm fault)
    output logic        tlb_miss,        // 1 when translated lookup misses CAM (triggers PTW)
    output logic [19:0] pa_ppn,          // Translated 20-bit PPN (32-bit PA subset)
    output logic        page_fault,      // 1 on permission or Svade A/D violation on CAM hit

    // PTW Refill Interface
    input  logic        refill_valid,
    input  logic        refill_hart,     // Owning hardware thread ID for refilled entry
    input  logic [19:0] refill_vpn,
    input  logic [8:0]  refill_asid,
    input  logic [19:0] refill_ppn,
    input  logic        refill_superpage,
    input  logic        refill_global,
    input  logic        refill_r,
    input  logic        refill_w,
    input  logic        refill_x,
    input  logic        refill_u,
    input  logic        refill_a,
    input  logic        refill_d,

    // SFENCE.VMA Invalidation Interface (all 4 RISC-V modes, per-hart isolated)
    input  logic        sfence_valid,
    input  logic        sfence_hart,     // Hart ID executing SFENCE.VMA (invalidates only matching hart)
    input  logic        sfence_rs1_zero,
    input  logic        sfence_rs2_zero,
    input  logic [31:0] sfence_vaddr,
    input  logic [8:0]  sfence_asid
);

    localparam int IDX_W = $clog2(ENTRIES);

    // ========================================================================
    // TLB Entry Storage (Structure-of-Arrays Layout)
    // ========================================================================
    // NOTE (Maintainability / Yosys-Formal Compatibility):
    //   Stored as parallel per-field arrays (Structure-of-Arrays) rather than
    //   an unpacked array of `typedef struct packed` (`tlb_entry_t entries[]`).
    //   Yosys's `read_verilog -formal` frontend rejects dynamic indexing into
    //   struct-array members (e.g., `entries[alloc_idx].valid <= 1'b1` raises
    //   "Index in generate block prefix syntax is not constant!") and emits
    //   spurious wire-assignment warnings on partial struct-field writes.
    //   This SoA layout synthesizes to the exact same flip-flops while staying
    //   100% compatible with SymbiYosys, Verilator, and LibreLane/OpenROAD.
    //
    //   Field meanings per entry `i`:
    //     e_valid[i]     : Entry is active
    //     e_global[i]    : PTE.G (matches all ASIDs; preserved by ASID-only SFENCE)
    //     e_superpage[i] : 1 = 4 MB megpage (VPN[0] wildcarded; PA[21:12] = VA[21:12])
    //     e_asid[i]      : 9-bit Sv32 Address Space Identifier
    //     e_vpn[i]       : {VPN[1] (bits 19:10), VPN[0] (bits 9:0)}
    //     e_ppn[i]       : 32-bit PA subset {PPN[1][9:0], PPN[0]}
    //     e_r..e_d[i]    : Sv32/Svade permission & Accessed/Dirty PTE flags
    logic [ENTRIES-1:0] e_valid;
    logic [ENTRIES-1:0] e_hart;
    logic [ENTRIES-1:0] e_global;
    logic [ENTRIES-1:0] e_superpage;
    logic [8:0]         e_asid [0:ENTRIES-1];
    logic [19:0]        e_vpn  [0:ENTRIES-1];
    logic [19:0]        e_ppn  [0:ENTRIES-1];
    logic [ENTRIES-1:0] e_r;
    logic [ENTRIES-1:0] e_w;
    logic [ENTRIES-1:0] e_x;
    logic [ENTRIES-1:0] e_u;
    logic [ENTRIES-1:0] e_a;
    logic [ENTRIES-1:0] e_d;

    logic [ENTRIES-2:0] plru_bits; // Binary tree PLRU (ENTRIES-1 internal nodes; 15b for 16 entries)

    // ========================================================================
    // Effective Privilege & Bare-Mode Bypass
    // ========================================================================
    wire        satp_mode = satp[31];
    wire [8:0]  satp_asid = satp[30:22];
    wire [1:0]  eff_priv  = (!IS_ITLB && (priv_mode == 2'b11) && mstatus_mprv)
                            ? mstatus_mpp : priv_mode;
    wire        bare_mode = (!satp_mode) || (eff_priv == 2'b11);

    // ========================================================================
    // Parallel CAM Lookup
    // ========================================================================
    logic [ENTRIES-1:0] cam_match;
    logic               cam_hit;
    logic [IDX_W-1:0]   hit_idx;
    logic               hit_superpage;
    logic [19:0]        hit_ppn;
    logic               hit_r, hit_w, hit_x, hit_u, hit_a, hit_d;

    // Unused tie-offs for sub-page VA bits & satp root PPN
    logic _unused_tlb;
    assign _unused_tlb = &{1'b0, req_va[11:0], sfence_vaddr[11:0], satp[21:0],
                           req_is_store, mstatus_sum, mstatus_mxr,
                           mstatus_mprv, mstatus_mpp};

    always_comb begin
        cam_hit       = 1'b0;
        hit_idx       = '0;
        hit_superpage = 1'b0;
        hit_ppn       = 20'h0;
        hit_r         = 1'b0;
        hit_w         = 1'b0;
        hit_x         = 1'b0;
        hit_u         = 1'b0;
        hit_a         = 1'b0;
        hit_d         = 1'b0;

        for (int i = 0; i < ENTRIES; i++) begin
            cam_match[i] = e_valid[i] &&
                           (e_hart[i] == req_hart) &&
                           (e_global[i] || (e_asid[i] == satp_asid)) &&
                           (e_vpn[i][19:10] == req_va[31:22]) &&
                           (e_superpage[i] || (e_vpn[i][9:0] == req_va[21:12]));
            if (cam_match[i] && !cam_hit) begin
                cam_hit       = 1'b1;
                hit_idx       = i[IDX_W-1:0];
                hit_superpage = e_superpage[i];
                hit_ppn       = e_ppn[i];
                hit_r         = e_r[i];
                hit_w         = e_w[i];
                hit_x         = e_x[i];
                hit_u         = e_u[i];
                hit_a         = e_a[i];
                hit_d         = e_d[i];
            end
        end
    end

    // ========================================================================
    // Permission & Svade A/D Checking + PPN Formation
    // ========================================================================
    logic priv_ok;
    logic perm_ok;

    always_comb begin
        if (IS_ITLB) begin
            // S-mode can never execute U-mode pages regardless of SUM
            priv_ok = (eff_priv == 2'b00) ? hit_u : !hit_u;
            perm_ok = hit_x && hit_a && priv_ok;
        end else begin
            priv_ok = (eff_priv == 2'b00) ? hit_u : (!hit_u || mstatus_sum);
            if (req_is_store) begin
                perm_ok = hit_w && hit_a && hit_d && priv_ok;
            end else begin
                perm_ok = (hit_r || (mstatus_mxr && hit_x)) && hit_a && priv_ok;
            end
        end
    end

    always_comb begin
        if (bare_mode) begin
            tlb_hit    = req_valid;
            tlb_miss   = 1'b0;
            pa_ppn     = req_va[31:12];
            page_fault = 1'b0;
        end else if (req_valid && cam_hit) begin
            tlb_hit    = 1'b1;
            tlb_miss   = 1'b0;
            pa_ppn     = hit_superpage ? {hit_ppn[19:10], req_va[21:12]}
                                       : hit_ppn;
            page_fault = !perm_ok;
        end else begin
            tlb_hit    = 1'b0;
            tlb_miss   = req_valid;
            pa_ppn     = 20'h0;
            page_fault = 1'b0;
        end
    end

    // ========================================================================
    // Replacement Victim Selection (Duplicate -> Invalid -> Binary Tree-PLRU)
    // ========================================================================
    logic             dup_found;
    logic [IDX_W-1:0] dup_idx;
    logic             inv_found;
    logic [IDX_W-1:0] inv_idx;
    logic [IDX_W-1:0] plru_victim_idx;
    logic [IDX_W-1:0] alloc_idx;
    // NOTE: Module-scope `integer` loop cursor avoids declaring local variables
    // inside unnamed `begin...end` blocks within `always_comb`, which Yosys's
    // `read_verilog -formal` frontend does not accept.
    integer           plru_walk_node;

    always_comb begin
        dup_found = 1'b0;
        dup_idx   = '0;
        inv_found = 1'b0;
        inv_idx   = '0;

        for (int i = 0; i < ENTRIES; i++) begin
            // Use bit-slice `i[IDX_W-1:0]` instead of SV sized cast `IDX_W'(i)`
            // so Yosys `read_verilog -formal` parses cleanly without slang.
            if (!inv_found && !e_valid[i]) begin
                inv_found = 1'b1;
                inv_idx   = i[IDX_W-1:0];
            end
            if (!dup_found && e_valid[i] &&
                (e_hart[i] == refill_hart) &&
                (e_global[i] || refill_global || (e_asid[i] == refill_asid)) &&
                (e_vpn[i][19:10] == refill_vpn[19:10]) &&
                (e_superpage[i] || refill_superpage || (e_vpn[i][9:0] == refill_vpn[9:0]))) begin
                dup_found = 1'b1;
                dup_idx   = i[IDX_W-1:0];
            end
        end

        // Walk binary Tree-PLRU from root (node 0) down IDX_W levels
        plru_walk_node  = 0;
        plru_victim_idx = '0;
        for (int lvl = 0; lvl < IDX_W; lvl++) begin
            if (plru_bits[plru_walk_node] == 1'b0) begin
                plru_victim_idx[IDX_W - 1 - lvl] = 1'b0;
                plru_walk_node = 2 * plru_walk_node + 1;
            end else begin
                plru_victim_idx[IDX_W - 1 - lvl] = 1'b1;
                plru_walk_node = 2 * plru_walk_node + 2;
            end
        end

        if (dup_found)      alloc_idx = dup_idx;
        else if (inv_found) alloc_idx = inv_idx;
        else                alloc_idx = plru_victim_idx;
    end

    // ========================================================================
    // Combinational Next-PLRU Update (Refill & Hit Paths)
    // ========================================================================
    // NOTE (Maintainability / Yosys-Formal Compatibility):
    //   Computed in a dedicated `always_comb` block instead of a SystemVerilog
    //   `function automatic` with local `logic` declarations and `return`,
    //   because Yosys's Verilog frontend rejects local `logic` declarations
    //   inside functions. Both paths walk the binary tree from root (node 0)
    //   and flip each visited node away from the accessed leaf (0->1, 1->0).
    logic [ENTRIES-2:0] plru_next_refill;
    logic [ENTRIES-2:0] plru_next_hit;
    integer             plru_upd_node;

    always_comb begin
        plru_next_refill = plru_bits;
        plru_upd_node    = 0;
        for (int lvl = 0; lvl < IDX_W; lvl++) begin
            if (alloc_idx[IDX_W - 1 - lvl] == 1'b0) begin
                plru_next_refill[plru_upd_node] = 1'b1; // Accessed left -> point victim right
                plru_upd_node = 2 * plru_upd_node + 1;
            end else begin
                plru_next_refill[plru_upd_node] = 1'b0; // Accessed right -> point victim left
                plru_upd_node = 2 * plru_upd_node + 2;
            end
        end

        plru_next_hit = plru_bits;
        plru_upd_node = 0;
        for (int lvl = 0; lvl < IDX_W; lvl++) begin
            if (hit_idx[IDX_W - 1 - lvl] == 1'b0) begin
                plru_next_hit[plru_upd_node] = 1'b1; // Accessed left -> point victim right
                plru_upd_node = 2 * plru_upd_node + 1;
            end else begin
                plru_next_hit[plru_upd_node] = 1'b0; // Accessed right -> point victim left
                plru_upd_node = 2 * plru_upd_node + 2;
            end
        end
    end

    // ========================================================================
    // Precomputed SFENCE.VMA Per-Entry Match Vectors
    // ========================================================================
    // NOTE (Maintainability):
    //   Hoisted out of the sequential `always_ff` loop so `always_ff` contains
    //   only pure flip-flop updates (no local `logic` declarations inside
    //   `for` loops, which Yosys `read_verilog -formal` rejects).
    //   - `sfence_va_match[i]`   : VA matches entry `i` (4 KB exact or 4 MB superpage VPN[1])
    //   - `sfence_asid_match[i]` : Non-global entry `i` matches `sfence_asid`
    logic [ENTRIES-1:0] sfence_va_match;
    logic [ENTRIES-1:0] sfence_asid_match;

    always_comb begin
        for (int i = 0; i < ENTRIES; i++) begin
            sfence_va_match[i]   = (e_vpn[i][19:10] == sfence_vaddr[31:22]) &&
                                   (e_superpage[i] || (e_vpn[i][9:0] == sfence_vaddr[21:12]));
            sfence_asid_match[i] = !e_global[i] && (e_asid[i] == sfence_asid);
        end
    end

    // ========================================================================
    // Sequential State Update (Reset, SFENCE.VMA, Refill, PLRU)
    // ========================================================================
    always_ff @(posedge clk) begin
        if (reset) begin
            plru_bits   <= '0;
            e_valid     <= '0;
            e_hart      <= '0;
            e_global    <= '0;
            e_superpage <= '0;
            e_r         <= '0;
            e_w         <= '0;
            e_x         <= '0;
            e_u         <= '0;
            e_a         <= '0;
            e_d         <= '0;
            for (int i = 0; i < ENTRIES; i++) begin
                e_asid[i] <= 9'h0;
                e_vpn[i]  <= 20'h0;
                e_ppn[i]  <= 20'h0;
            end
        end else begin
            if (sfence_valid) begin
                // Per-hart isolated SFENCE.VMA (takes priority over same-hart refill only)
                for (int i = 0; i < ENTRIES; i++) begin
                    if (e_hart[i] == sfence_hart) begin
                        if (sfence_rs1_zero && sfence_rs2_zero) begin
                            // Mode 0: flush all entries for this hart (including global)
                            e_valid[i] <= 1'b0;
                        end else if (sfence_rs1_zero && !sfence_rs2_zero) begin
                            // Mode 1: flush non-global entries matching ASID for this hart
                            if (sfence_asid_match[i]) e_valid[i] <= 1'b0;
                        end else if (!sfence_rs1_zero && sfence_rs2_zero) begin
                            // Mode 2: flush all entries matching VA for this hart (including global)
                            if (sfence_va_match[i]) e_valid[i] <= 1'b0;
                        end else begin
                            // Mode 3: flush non-global entries matching both VA and ASID for this hart
                            if (sfence_va_match[i] && sfence_asid_match[i]) e_valid[i] <= 1'b0;
                        end
                    end
                end
            end

            // Sibling-hart PTW refill proceeds in parallel with SFENCE.VMA on the other hart
            if (refill_valid && (!sfence_valid || (refill_hart != sfence_hart))) begin
                e_valid[alloc_idx]     <= 1'b1;
                e_hart[alloc_idx]      <= refill_hart;
                e_global[alloc_idx]    <= refill_global;
                e_superpage[alloc_idx] <= refill_superpage;
                e_asid[alloc_idx]      <= refill_asid;
                e_vpn[alloc_idx]       <= refill_vpn;
                e_ppn[alloc_idx]       <= refill_ppn;
                e_r[alloc_idx]         <= refill_r;
                e_w[alloc_idx]         <= refill_w;
                e_x[alloc_idx]         <= refill_x;
                e_u[alloc_idx]         <= refill_u;
                e_a[alloc_idx]         <= refill_a;
                e_d[alloc_idx]         <= refill_d;
                plru_bits              <= plru_next_refill;
            end else if (!sfence_valid && req_valid && !bare_mode && cam_hit) begin
                plru_bits <= plru_next_hit;
            end
        end
    end

`ifdef FORMAL
    // ========================================================================
    // Internal Formal Verification Invariants (SymbiYosys / -DFORMAL only)
    // ========================================================================
    // Excluded from synthesis and normal simulation. Proves internal CAM-hit
    // PPN composition, Svade permission/A/D enforcement, and Global-entry
    // preservation during ASID-selective SFENCE.VMA (Modes 1 & 3).
    logic f_past_valid_tlb;
    initial f_past_valid_tlb = 1'b0;

    always @(posedge clk) begin
        f_past_valid_tlb <= 1'b1;
        if (!f_past_valid_tlb) assume(reset == 1'b1);
        if (!reset) begin
            // 1. Exact 4 KB vs. 4 MB superpage PPN & Svade permission invariants on CAM hit
            if (!bare_mode && req_valid && cam_hit) begin
                assert(e_hart[hit_idx] == req_hart);
                if (hit_superpage)
                    assert(pa_ppn == {hit_ppn[19:10], req_va[21:12]});
                else
                    assert(pa_ppn == hit_ppn);

                if (IS_ITLB) begin
                    // S-mode can never execute U-mode page even with SUM=1; requires X & A
                    if ((eff_priv == 2'b01) && hit_u) assert(page_fault);
                    if (!hit_x || !hit_a)             assert(page_fault);
                end else begin
                    // Store requires W & A & D; Load requires (R || (MXR & X)) & A
                    if (req_is_store && (!hit_w || !hit_a || !hit_d)) assert(page_fault);
                    if (!req_is_store && (!(hit_r || (mstatus_mxr && hit_x)) || !hit_a)) assert(page_fault);
                    if ((eff_priv == 2'b00) && !hit_u)                assert(page_fault);
                    if ((eff_priv == 2'b01) && hit_u && !mstatus_sum) assert(page_fault);
                end
            end

            // 2. SFENCE.VMA Global-entry preservation (Modes 1 & 3) and Cross-Hart Isolation (All Modes)
            if (f_past_valid_tlb && !$past(reset) && $past(sfence_valid)) begin
                for (int k = 0; k < ENTRIES; k++) begin
                    // Cross-hart isolation: SFENCE on hart h never invalidates hart (1-h)
                    if ($past(e_valid[k]) && ($past(e_hart[k]) != $past(sfence_hart))) begin
                        assert(e_valid[k]);
                    end
                    if (!$past(sfence_rs2_zero) && $past(e_valid[k] && e_global[k])) begin
                        assert(e_valid[k]);
                    end
                end
            end
        end
    end
`endif

endmodule
