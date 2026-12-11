# Step 3 Implementation Plan: Phase 3 Memory Hierarchy — Unified PIPT L2 Cache + `Sv32` VIPT Virtual Memory, TLBs & Hardware PTW

## Goal Description

With Step 1's 100 MHz SRAM-backed L1 baseline and Step 2's privileged architecture (`satp`, `M`/`S`/`U` modes, `SFENCE.VMA`, and precise exception pipeline) in place, Step 3 implements the complete **Phase 3 Single-Core Memory Hierarchy** in two independently verifiable sub-phases:

1. **Sub-Phase 3A — Unified PIPT L2 Cache (`L2_Cache`)**:
   - Adds a **16 KB (or 32 KB) 4-way set-associative, write-back, tree-PLRU, OpenRAM-backed Unified PIPT L2 Cache** between `AXI_Interconnect` and external main memory (`0x8000_0000+`).
   - Directly reduces **AMAT** (Lecture 5/6 §5.3) for your compact L1 caches (`1 KB` L1I, `4 KB` L1D), ensures Page Table Walks hit L2 instead of slow DRAM, and establishes the inclusive/NINE-ready shared L2 backbone for Phase 5 Dual-Core coherence.
   - Includes an optional **Hardware One-Block-Lookahead (OBL) Tagged Prefetcher** (Lecture 9–10 §7.2).
2. **Sub-Phase 3B — `Sv32` Virtual Memory (`TLB`, `Sv32_PTW`, and VIPT `L1I`/`L1D`)**:
   - Exploits the **Zero-Synonym VIPT Invariant** (Lecture 11 §8.4: $\text{Way Size} \le 4\text{ KB Page Size}$):
     - `L1I_Cache`: $32 \times 16\text{ B} = 512\text{ B/way} \le 4\text{ KB}$ (`pc[8:0]` $\subset$ page offset `[11:0]`).
     - `L1D_Cache_64`: $64 \times 16\text{ B} = 1\text{ KB/way} \le 4\text{ KB}$ (`addr[9:0]` $\subset$ page offset `[11:0]`).
   - Adds parameterized **Split I-TLB & D-TLB** (ASID-tagged, 4 KB pages + 4 MB superpages, `R/W/X/U/A/D/G` permission checks, `SFENCE.VMA` invalidation), a shared **2-Level Hardware `Sv32` Page Table Walker (`Sv32_PTW`)** connected as a 3rd AXI4 master into `AXI_Interconnect` $\to$ `L2_Cache`, and converts `L1I_Cache` / `L1D_Cache_64` tag comparison to **VIPT** (virtual SRAM index in parallel with TLB lookup, physical `PPN` tag compare).

---

## User Review Required

> [!IMPORTANT]
> **Decision 1 — Physical Address Width (`32-bit PA` Subset vs. Full `34-bit Sv32 PA`):**
> RISC-V `Sv32` defines a 34-bit physical address (`PPN[21:0] || Offset[11:0]`), whereas `AXI_Interconnect`, `RISCV_SoC_Top`, and `Dummy_AXI_RAM` are currently 32-bit (`ADDR_WIDTH = 32`).
> - **Recommended (32-bit PA Subset):** Use `PA[31:0] = {PPN[19:0], VA[11:0]}` and raise an Access Fault if a valid leaf PTE has `PPN[21:20] != 2'b00`. Keeps all AXI4 buses, L1/L2 tags, and `RISCV_SoC_Top` pins 32-bit cleanly.
> - **Alternative (Full 34-bit PA):** Widen AXI address ports and L1/L2 tags by 2 bits across the SoC.

> [!WARNING]
> **Decision 2 — `Sv32` Accessed (`A`) and Dirty (`D`) PTE Bit Policy:**
> Under RISC-V Privileged Spec v1.12, hardware may either:
> - **Option A (Recommended — Software-Managed `A`/`D` Bits, like Rocket Chip / Svade):** Raise a Page Fault if a matching leaf PTE has `A == 0`, or on a store if `D == 0`, letting the OS trap handler set `A`/`D` atomically. Keeps `Sv32_PTW` strictly **read-only** (no atomic read-modify-write AXI lock complexity!).
> - **Option B (Hardware-Managed `A`/`D` Bits):** `Sv32_PTW` performs AXI writes back to page tables to set `A`/`D` bits automatically.

> [!NOTE]
> **Decision 3 — L2 Cache Capacity & OpenRAM Macro Sizing:**
> - **Recommended (16 KB = 4 ways × 256 sets × 16 B lines):** Uses `4×` 4 KB OpenRAM macros (`64-bit × 512` or `8×` 2 KB `64-bit × 256` macros if 4 KB single-macro Sky130 routing/timing is tight). Matches L1's 16-byte line size for zero line-splitting logic.
> - **Alternative (32 KB = 4 ways × 256 sets × 32 B lines):** Doubles capacity and improves spatial locality, but requires 32 B $\leftrightarrow$ 16 B sub-line tracking and larger Sky130 die area (`~2×` SRAM footprint).

---

## Architecture Overview

```mermaid
flowchart TB
    subgraph Core["RISCV_Core (VIPT L1 + Split TLBs)"]
        direction LR
        IF["IF Stage (VA: next_pc_IF)"]
        ITLB["I-TLB (16-entry FA CAM)<br/>ASID • 4KB/4MB • X/U/A"]
        L1I["L1I_Cache (VIPT, 1KB 2-Way)<br/>Idx: VA[8:4] | Tag: PA[31:9]"]

        MEM["MEM Stage (VA: alu_result_EX/MEM)"]
        DTLB["D-TLB (16-entry FA CAM)<br/>ASID • 4KB/4MB • R/W/U/A/D"]
        L1D["L1D_Cache_64 (VIPT, 4KB 4-Way)<br/>Idx: VA[9:4] | Tag: PA[31:10]"]

        IF -->|"VA[8:2] (Parallel)"| L1I
        IF -->|"VA[31:12]"| ITLB
        ITLB -->|"PPN[19:0] / PageFault(12)"| L1I

        MEM -->|"VA[9:3] (Parallel)"| L1D
        MEM -->|"VA[31:12]"| DTLB
        DTLB -->|"PPN[19:0] / PageFault(13/15)"| L1D
    end

    CSR["CSR_File<br/>satp • priv_mode • SUM/MXR • SFENCE.VMA"] --> ITLB
    CSR --> DTLB
    CSR --> PTW

    ITLB <-->|"TLB Miss / Refill"| PTW["Sv32_PTW<br/>Shared 2-Level Page Table Walker<br/>(D-TLB Priority)"]
    DTLB <-->|"TLB Miss / Refill"| PTW

    L1I -->|"M0: 32b AXI (PA)"| AXI["AXI_Interconnect (3x4)<br/>M0: L1I | M1: L1D | M2: PTW"]
    L1D -->|"M1: 64b AXI (PA)"| AXI
    PTW -->|"M2: 32b AXI RO (PA)"| AXI

    AXI -->|"0x0000_xxxx"| ROM["BootROM_AXI"]
    AXI -->|"0x0200_xxxx / 0x1000_xxxx"| MMIO["CLINT_AXI / UART_AXI<br/>(Uncacheable)"]
    AXI -->|"0x8000_xxxx (64b AXI)"| L2["Unified PIPT L2_Cache (16KB 4-Way)<br/>OpenRAM Macros • PLRU • WB<br/>+ Optional OBL Tagged Prefetcher"]
    L2 -->|"32b/64b AXI4"| EXT["ext_mainmem_bus (DRAM / Dummy_AXI_RAM)"]
```

---

## Proposed Changes

### Sub-Phase 3A: Unified PIPT L2 Cache & Bus Restructure

#### [NEW] `OpenRAM/configs/l2_sram_64x256.py`
- OpenRAM Sky130 config for a **2 KB (`256 × 64-bit`, 8-bit byte-write-masked)** single-port macro (`sky130_sram_2kbyte_1rw_64x256`).
- Instantiating 2 banks per way × 4 ways (8 macros) builds a **16 KB 4-way L2** (256 sets × 4 ways × 16-byte lines) with fast access time and manageable Sky130 macro aspect ratio.
- Add matching behavioral model (`sram_sp_64x256_wm`) in `rtl/Memory/sram_macros_behav.sv` and Sky130 wrapper in `rtl/Memory/sram_macros_sky130.sv`.

#### [NEW] `rtl/Memory/L2_Cache.sv`
- **Organization:** `16 KB` (`SETS = 256`, `WAYS = 4`, `LINE_SIZE = 16 B`, `DATA_WIDTH = 64`).
  - Physical Address Breakdown (32-bit PA): `Tag[31:12]` (`20 bits`), `Set Index[11:4]` (`8 bits`), `Byte Offset[3:0]` (`4 bits`).
  - Tag storage: OpenRAM tag SRAM (`256 × 88-bit` or 2× `256 × 44-bit`, storing 4 ways × `{tag[19:0], dirty, coh_state[1:0]}`) + 1024-bit flip-flop `valid[4][256]` (fast 1-cycle reset) + 768-bit `plru[256]` + 1024-bit `prefetched[4][256]` (for OBL tagged prefetcher).
- **Inclusion & Coherence Readiness (Lecture 8–9 §6.3 & Lecture 23 §16.2):**
  - Starts in **NINE** (Non-Inclusive Non-Exclusive) mode for single-core simplicity, with reserved 2-bit per-line `coh_state` and an optional `snoop_inval` hook so Phase 5 Dual-Core can enable inclusive back-invalidation without redesigning the L2 arrays.
- **AXI4 Slave (Core-Side) & Master (DRAM-Side) Protocol:**
  - Accepts 64-bit AXI4 line reads (2 beats) from L1I (packed), L1D, and PTW (single-beat 32-bit PTE read handled cleanly without forcing full-line CPU stall beyond L2 lookup!).
  - Accepts 64-bit AXI4 dirty writebacks from L1D (updating L2 on hit, or write-allocating on miss).
  - Decoupled 1-entry dirty victim buffer on the DRAM side so L2 refills have Read Priority over L2 dirty writebacks.
- **Optional Hardware OBL Tagged Prefetcher (Lecture 9–10 §7.2):**
  - Parameterized (`parameter bit ENABLE_OBL_PREFETCH = 1'b1`).
  - On a demand miss to line $L$ **or** first hit to a line with `prefetched[way][set] == 1` (clearing the tag bit to `0`), enqueues a background prefetch for line $L + 1$ **only if** $L$ and $L+1$ remain within the same 4 KB physical page (`addr[31:12]` unchanged) and the L2 bus is idle.

#### [MODIFY] `rtl/Top_Level/AXI_Interconnect.sv`
- Add **3rd Read-Only Master `m_ptw`** (32-bit AXI4) with fixed arbitration priority: `L1D > PTW > L1I` (D-TLB/L1D misses stall MEM, which blocks forward progress first).
- Route cacheable `0x8000_0000+` traffic to `L2_Cache` over a **native 64-bit AXI4 slave port** (`s_l2`), eliminating the 64→32 unpack/repack bottleneck between `L1D` and `L2`! (`L2_Cache` adapts to 32-bit or 64-bit `ext_mainmem_bus` at the SoC edge.)

---

### Sub-Phase 3B: `Sv32` Virtual Memory — Split TLBs, Hardware PTW & VIPT L1 Caches

#### [NEW] `rtl/Memory/TLB.sv`
Parameterized fully-associative TLB instantiated twice (`u_itlb` for IF, `u_dtlb` for MEM):
- **Parameters:** `ENTRIES = 16` (configurable to 32), `IS_ITLB = 1/0`.
- **Entry Structure:**
  ```systemverilog
  typedef struct packed {
      logic        valid;
      logic        global_pg;  // PTE.G (matches all ASIDs)
      logic        superpage;  // 1 = 4 MB megpage (VPN[0] wildcarded, PPN[0] = VA[21:12])
      logic [8:0]  asid;       // 9-bit Sv32 ASID
      logic [19:0] vpn;        // {VPN[1] (10b), VPN[0] (10b)}
      logic [19:0] ppn;        // 32-bit PA subset: {PPN[1][9:0], PPN[0]}
      logic        r, w, x, u, a, d; // Sv32 PTE permission & status bits
  } tlb_entry_t;
  ```
- **Single-Cycle Parallel Lookup (`req_valid`, `va[31:12]`):**
  - **Bare-Mode Bypass:** If `!satp_mode || (priv_mode == 2'b11)` (and `!mstatus_mprv` for D-TLB), bypasses CAM in 0 cycles: `tlb_hit = 1'b1`, `pa_ppn = va[31:12]`, `page_fault = 1'b0`.
  - **Translated Lookup:** Parallel CAM match across all 16 entries checking `valid && (global_pg || asid == satp_asid) && (vpn[19:10] == va[31:22]) && (superpage || (vpn[9:0] == va[21:12]))`.
  - **Superpage PPN Formation:** `pa_ppn = entry.superpage ? {entry.ppn[19:10], va[21:12]} : entry.ppn`.
  - **Permission & A/D Check (RISC-V Sv32 Spec):**
    - `I-TLB`: Requires `x == 1`, `a == 1`, and `(priv_mode == U) ? u : !u`.
    - `D-TLB Load`: Requires `(r || (mstatus_mxr && x))`, `a == 1`, and `(priv_mode == U) ? u : (!u || mstatus_sum)`.
    - `D-TLB Store`: Requires `w == 1`, `a == 1`, `d == 1`, and `(priv_mode == U) ? u : (!u || mstatus_sum)`.
    - Violation on TLB hit asserts `page_fault = 1'b1` immediately (no PTW walk needed!).
- **Replacement & `SFENCE.VMA`:**
  - 15-bit binary Tree-PLRU replacement (prioritizing invalid entries first).
  - Supports all four RISC-V `SFENCE.VMA` modes (`rs1 == x0, rs2 == x0`: flush all; `rs1 == x0, rs2 != x0`: flush non-global matching `asid`; `rs1 != x0, rs2 == x0`: flush matching `va`; both nonzero: flush matching `va` & `asid`).

#### [NEW] `rtl/Memory/Sv32_PTW.sv`
Shared 2-level hardware page table walker servicing both `u_itlb` and `u_dtlb`:
- **FSM States:** `PTW_IDLE -> PTW_L1_AR -> PTW_L1_R -> PTW_CHECK_L1 -> (PTW_L2_AR -> PTW_L2_R -> PTW_CHECK_L2) -> PTW_RESP`
- **Walk Logic (Strict RISC-V Sv32 Spec):**
  1. **Level 1 (`i = 1`):** Fetch 32-bit PTE at `{satp_ppn[19:0], vpn[19:10], 2'b00}` over `m_ptw` AXI4 port (hits `L2_Cache`!).
     - If AXI `rresp != OKAY` $\implies$ signal **Access Fault** (causes `1`/`5`/`7`).
     - If `!pte.V || (!pte.R && pte.W)` $\implies$ **Page Fault** (causes `12`/`13`/`15`).
     - If `pte.R || pte.X` (Leaf at Level 1 = **4 MB Superpage**):
       - Check misaligned superpage (`pte.PPN[9:0] != 10'b0`) or `pte.PPN[21:20] != 2'b00` $\implies$ Page/Access Fault.
       - Otherwise verify permissions/`A`/`D` and refill requesting TLB with `superpage = 1'b1`.
     - Else (Pointer PTE, `R=0, W=0, X=0`): Check reserved `D`/`A`/`U` bits (`0` required) $\implies$ proceed to Level 2 using `l2_base = pte.PPN[19:0]`.
  2. **Level 2 (`i = 0`):** Fetch 32-bit PTE at `{l2_base, vpn[9:0], 2'b00}`.
     - Must be a valid leaf (`pte.V && (pte.R || pte.X)` and not `(!pte.R && pte.W)`), else **Page Fault**.
     - Check permissions/`A`/`D` and refill requesting TLB with `superpage = 1'b0`.

#### [MODIFY] `rtl/Fetch/L1_Instr_cache.sv` & `rtl/Memory/L1D_Cache_64.sv` (VIPT Upgrade)
- **Zero-Synonym VIPT Interface:**
  - **SRAM Indexing stays Virtual** (`cpu_next_pc[8:2]` for `L1I`, `cpu_req_addr[9:3]` speculative 4-way read for `L1D`), running in parallel with `I-TLB` / `D-TLB` lookup!
  - **Tag Comparison switches to Physical:** Add `input logic [19:0] cpu_pa_ppn`, `input logic cpu_tlb_hit`, `input logic cpu_page_fault`:
    - `L1I_Cache`: `phys_tag = {cpu_pa_ppn, cpu_pc[11:9]}` (`23 bits` — exact same tag width as before!).
    - `L1D_Cache_64`: `phys_tag = {cpu_pa_ppn, cpu_req_addr[11:10]}` (`22 bits` — exact same tag width as before!).
  - **Miss & Refill Address:** Uses `{phys_tag, index, 4'b0000}` (guaranteed physical address for PIPT `L2_Cache`!).
  - **TLB Miss / Page Fault Handling:**
    - If `!cpu_tlb_hit && !cpu_page_fault`: hold `cpu_stall = 1'b1` and suppress L1 miss launch until `Sv32_PTW` refills the TLB.
    - If `cpu_page_fault`: suppress L1 miss/store, release stall, and propagate `page_fault` to Step 2's precise exception pipeline (Cause `12` in IF, Cause `13`/`15` in MEM, `stval`/`mtval = faulting VA`).

#### [MODIFY] `rtl/Other/Dummy_AXI_RAM.sv`
- Increase memory size from 32 KB (`8192` words) to **256 KB or 1 MB** so multi-level page tables + S-mode/U-mode code/data pages fit comfortably.
- Add parameter `parameter int READ_LATENCY_CYCLES = 0` (configurable to e.g. `40` cycles in AMAT benchmark runs to quantitatively validate L2 speedup per Lecture 5/6 §5.3!).

---

## Verification Plan

### 1. Documentation Sync (`sv-doc-gen`)
```bash
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py sync --all
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py check L2_Cache --stamp
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py check TLB --stamp
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py check Sv32_PTW --stamp
python3 .agents/skills/sv-doc-gen/scripts/sv_doc_manager.py render
```

### 2. Automated Unit Black-Box Verilator DV (`verilator-dv`, 10 seeds each)
1. **`L2_Cache` DV (Sub-Phase 3A):**
   - Clean & dirty read/write hits and misses, 4-way PLRU evictions across 256 sets, L1I 32-bit vs. L1D 64-bit vs. PTW single-word requests, victim-buffer same-address hazard stall, AXI backpressure, and OBL tagged prefetcher page-boundary clamping.
2. **`TLB` DV (Sub-Phase 3B):**
   - Bare-mode passthrough, 4 KB page & 4 MB superpage matching, ASID isolation + Global (`G`) bit matching across ASIDs, full permission matrix (`M`/`S`/`U` × `R/W/X/U/A/D` × `SUM`/`MXR`), Tree-PLRU eviction, and all 4 `SFENCE.VMA` flush modes.
3. **`Sv32_PTW` DV (Sub-Phase 3B):**
   - 2-level 4 KB walks, 1-level 4 MB superpage walks, misaligned superpage fault (`PPN[0] != 0`), invalid/reserved PTE encodings (`!V`, `!R && W`, non-zero pointer `A/D/U`), D-TLB over I-TLB arbitration, and AXI `SLVERR`/`DECERR` access faults.
4. **VIPT `L1I_Cache` & `L1D_Cache_64` Regressions:**
   - Verify virtual-index + physical-tag matching, TLB-miss stall gating, and page-fault suppression of cache allocation/stores.

### 3. End-to-End System Verification & Quantitative AMAT Benchmark
1. **Sub-Phase 3A AMAT Benchmark (`Dummy_AXI_RAM` with `READ_LATENCY_CYCLES = 40`):**
   - Run a strided array / matrix-multiply loop (working set `8 KB`, larger than `4 KB` L1D but fitting in `16 KB` L2) and read `mcycle`/`minstret`/`mhpmcounter4` via UART:
     - Measure CPI & AMAT **without L2** vs. **with L2** vs. **with L2 + OBL Tagged Prefetcher**, confirming quantitative speedup matching Lecture 5/6 & 9–10 models!
2. **Sub-Phase 3B Full `Sv32` OS-Style System Test (`Testbenches/RISCV_Sv32_tb.sv`):**
   - M-mode bootloader constructs a 2-level `Sv32` page table in RAM (`0x8001_0000`), maps:
     - Identity-mapped S-mode kernel code (`X+R`, `U=0`)
     - High-VA U-mode program (`0x4000_0000` $\to$ `0x8002_0000`, `X+R+U`)
     - Two **synonym VAs** (`0x5000_0000` and `0x5000_2000`) mapped to the **exact same physical page** (`0x8003_0000`, `R+W+U`) $\to$ store via `VA1`, load via `VA2`, verify **zero VIPT synonym incoherence**!
     - One 4 MB superpage (`0x6000_0000`).
     - One read-only U-mode page (`R+U`, `W=0`).
   - Enables `satp.MODE = 1`, executes `SFENCE.VMA`, drops via `MRET` $\to$ S-mode $\to$ `SRET` $\to$ U-mode:
     - Verifies instruction fetch, loads, stores, FP ops, and synonym coherence under translation.
     - Intentionally stores to the read-only page $\to$ verifies precise **Store Page Fault (Cause `15`)** delegated to S-mode with `stval = faulting VA` and unmodified memory!
     - Remaps a VA to a new PA, executes `SFENCE.VMA`, and verifies stale TLB entry is evicted.

### 4. OpenRAM & LibreLane Physical Characterization
```bash
# 1. Compile L2 SRAM macro
./flow.py openram OpenRAM/configs/l2_sram_64x256.py --test

# 2. Mid-PnR timing checks for new Phase 3 blocks
./flow.py librelane rtl/Memory/TLB.sv -m TLB --test --mid-pnr --perf --clock clk --clock-period 10.0
./flow.py librelane rtl/Memory/Sv32_PTW.sv -m Sv32_PTW --test --mid-pnr --perf --clock clk --clock-period 10.0
./flow.py librelane rtl/Memory/L2_Cache.sv -m L2_Cache --test --mid-pnr --perf --sky130-sram --clock clk --clock-period 10.0

# 3. Full-SoC Phase 3 PPA comparison vs. Step 1 baseline
./flow.py librelane rtl/Top_Level/RISCV_SoC_Top.sv -m RISCV_SoC_Top --test --mid-pnr --perf --sky130-sram --clock clk --clock-period 10.0
```
Compare final Phase 3 die area, SRAM macro footprint, and `nom_tt` Fmax directly against the Step 1 baseline.
