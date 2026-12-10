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

    // SFENCE.VMA Invalidation Interface (all 4 RISC-V modes)
    input  logic        sfence_valid,
    input  logic        sfence_rs1_zero,
    input  logic        sfence_rs2_zero,
    input  logic [31:0] sfence_vaddr,
    input  logic [8:0]  sfence_asid
);

    localparam int IDX_W = $clog2(ENTRIES);

    typedef struct packed {
        logic        valid;
        logic        global_pg;  // PTE.G (matches all ASIDs)
        logic        superpage;  // 1 = 4 MB megpage (VPN[0] wildcarded)
        logic [8:0]  asid;       // 9-bit Sv32 ASID
        logic [19:0] vpn;        // {VPN[1] (10b), VPN[0] (10b)}
        logic [19:0] ppn;        // 32-bit PA subset: {PPN[1][9:0], PPN[0]}
        logic        r;
        logic        w;
        logic        x;
        logic        u;
        logic        a;
        logic        d;
    } tlb_entry_t;

    tlb_entry_t entries [0:ENTRIES-1];
    logic [ENTRIES-2:0] plru_bits; // Binary tree PLRU (15 bits for 16 entries)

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
    tlb_entry_t         hit_entry;

    // Unused tie-offs for sub-page VA bits, satp root PPN & hit_entry match-only fields
    logic _unused_tlb;
    assign _unused_tlb = &{1'b0, req_va[11:0], sfence_vaddr[11:0], satp[21:0],
                           req_is_store, mstatus_sum, mstatus_mxr,
                           mstatus_mprv, mstatus_mpp,
                           hit_entry.valid, hit_entry.global_pg,
                           hit_entry.asid, hit_entry.vpn};

    always_comb begin
        cam_hit   = 1'b0;
        hit_idx   = '0;
        hit_entry = '0;

        for (int i = 0; i < ENTRIES; i++) begin
            cam_match[i] = entries[i].valid &&
                           (entries[i].global_pg || (entries[i].asid == satp_asid)) &&
                           (entries[i].vpn[19:10] == req_va[31:22]) &&
                           (entries[i].superpage || (entries[i].vpn[9:0] == req_va[21:12]));
            if (cam_match[i] && !cam_hit) begin
                cam_hit   = 1'b1;
                hit_idx   = IDX_W'(i);
                hit_entry = entries[i];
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
            priv_ok = (eff_priv == 2'b00) ? hit_entry.u : !hit_entry.u;
            perm_ok = hit_entry.x && hit_entry.a && priv_ok;
        end else begin
            priv_ok = (eff_priv == 2'b00) ? hit_entry.u : (!hit_entry.u || mstatus_sum);
            if (req_is_store) begin
                perm_ok = hit_entry.w && hit_entry.a && hit_entry.d && priv_ok;
            end else begin
                perm_ok = (hit_entry.r || (mstatus_mxr && hit_entry.x)) && hit_entry.a && priv_ok;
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
            pa_ppn     = hit_entry.superpage ? {hit_entry.ppn[19:10], req_va[21:12]}
                                             : hit_entry.ppn;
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

    always_comb begin
        dup_found = 1'b0;
        dup_idx   = '0;
        inv_found = 1'b0;
        inv_idx   = '0;

        for (int i = 0; i < ENTRIES; i++) begin
            if (!inv_found && !entries[i].valid) begin
                inv_found = 1'b1;
                inv_idx   = IDX_W'(i);
            end
            if (!dup_found && entries[i].valid &&
                (entries[i].global_pg || refill_global || (entries[i].asid == refill_asid)) &&
                (entries[i].vpn[19:10] == refill_vpn[19:10]) &&
                (entries[i].superpage || refill_superpage || (entries[i].vpn[9:0] == refill_vpn[9:0]))) begin
                dup_found = 1'b1;
                dup_idx   = IDX_W'(i);
            end
        end

        // Walk binary Tree-PLRU from root (node 0) down IDX_W levels
        begin
            int node;
            node = 0;
            plru_victim_idx = '0;
            for (int lvl = 0; lvl < IDX_W; lvl++) begin
                if (plru_bits[node] == 1'b0) begin
                    plru_victim_idx[IDX_W - 1 - lvl] = 1'b0;
                    node = 2 * node + 1;
                end else begin
                    plru_victim_idx[IDX_W - 1 - lvl] = 1'b1;
                    node = 2 * node + 2;
                end
            end
        end

        if (dup_found)      alloc_idx = dup_idx;
        else if (inv_found) alloc_idx = inv_idx;
        else                alloc_idx = plru_victim_idx;
    end

    // Helper: update binary Tree-PLRU bits after accessing entry `idx`
    function automatic logic [ENTRIES-2:0] update_plru(
        input logic [ENTRIES-2:0] cur,
        input logic [IDX_W-1:0]   idx
    );
        logic [ENTRIES-2:0] nxt;
        int node;
        nxt  = cur;
        node = 0;
        for (int lvl = 0; lvl < IDX_W; lvl++) begin
            if (idx[IDX_W - 1 - lvl] == 1'b0) begin
                nxt[node] = 1'b1; // Accessed left -> point victim right
                node = 2 * node + 1;
            end else begin
                nxt[node] = 1'b0; // Accessed right -> point victim left
                node = 2 * node + 2;
            end
        end
        return nxt;
    endfunction

    // ========================================================================
    // Sequential State Update (Reset, SFENCE.VMA, Refill, PLRU)
    // ========================================================================
    always_ff @(posedge clk) begin
        if (reset) begin
            plru_bits <= '0;
            for (int i = 0; i < ENTRIES; i++) begin
                entries[i] <= '0;
            end
        end else if (sfence_valid) begin
            // SFENCE.VMA takes priority over any same-cycle refill
            for (int i = 0; i < ENTRIES; i++) begin
                logic va_match;
                logic asid_match;
                va_match   = (entries[i].vpn[19:10] == sfence_vaddr[31:22]) &&
                             (entries[i].superpage || (entries[i].vpn[9:0] == sfence_vaddr[21:12]));
                asid_match = !entries[i].global_pg && (entries[i].asid == sfence_asid);

                if (sfence_rs1_zero && sfence_rs2_zero) begin
                    // Mode 0: flush all entries (including global)
                    entries[i].valid <= 1'b0;
                end else if (sfence_rs1_zero && !sfence_rs2_zero) begin
                    // Mode 1: flush non-global entries matching ASID
                    if (asid_match) entries[i].valid <= 1'b0;
                end else if (!sfence_rs1_zero && sfence_rs2_zero) begin
                    // Mode 2: flush all entries (including global) matching VA
                    if (va_match) entries[i].valid <= 1'b0;
                end else begin
                    // Mode 3: flush non-global entries matching both VA and ASID
                    if (va_match && asid_match) entries[i].valid <= 1'b0;
                end
            end
        end else begin
            if (refill_valid) begin
                entries[alloc_idx].valid     <= 1'b1;
                entries[alloc_idx].global_pg <= refill_global;
                entries[alloc_idx].superpage <= refill_superpage;
                entries[alloc_idx].asid      <= refill_asid;
                entries[alloc_idx].vpn       <= refill_vpn;
                entries[alloc_idx].ppn       <= refill_ppn;
                entries[alloc_idx].r         <= refill_r;
                entries[alloc_idx].w         <= refill_w;
                entries[alloc_idx].x         <= refill_x;
                entries[alloc_idx].u         <= refill_u;
                entries[alloc_idx].a         <= refill_a;
                entries[alloc_idx].d         <= refill_d;
                plru_bits                    <= update_plru(plru_bits, alloc_idx);
            end else if (req_valid && !bare_mode && cam_hit) begin
                plru_bits <= update_plru(plru_bits, hit_idx);
            end
        end
    end

endmodule
