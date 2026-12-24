`timescale 1ns/1ps
module BootROM_AXI #(
    parameter DEPTH = 128, // 128 Words = 512 Bytes
    parameter ADDR_WIDTH = 32,
    parameter DATA_WIDTH = 32
)(
    input logic clk,
    input logic reset,
    axi4_if.slave bus // Clean interface bundling all 5 channels
);

    // Physical ROM Array
    logic [DATA_WIDTH-1:0] rom [0:DEPTH-1];

    // Tie off unused Write Channels (Read-Only Memory)
    assign bus.awready = 1'b0;
    assign bus.wready  = 1'b0;
    assign bus.bvalid  = 1'b0;
    assign bus.bresp   = 2'b00;

    // -----------------------------------------
    // AXI4 Read State Machine
    // -----------------------------------------
    typedef enum logic [1:0] {IDLE, READ_SRAM, SEND_DATA} state_t;
    state_t state;

    logic [ADDR_WIDTH-1:0] addr_reg;
    logic [7:0]            len_reg;
    logic [7:0]            beat_cnt;

    // AR Channel: Ready to accept an address when IDLE
    assign bus.arready = (state == IDLE);

    // R Channel: Data is valid when in SEND_DATA state
    assign bus.rvalid = (state == SEND_DATA);
    assign bus.rresp  = 2'b00; // OKAY Response
    assign bus.rlast  = (beat_cnt == len_reg);

    // State Transition & Counter Logic
    always_ff @(posedge clk) begin
        if (reset) begin
            state    <= IDLE;
            beat_cnt <= 8'd0;
            addr_reg <= 32'd0;
        end else begin
            case (state)
                IDLE: begin
                    if (bus.arvalid && bus.arready) begin
                        addr_reg <= bus.araddr;
                        len_reg  <= bus.arlen;
                        beat_cnt <= 8'd0;
                        state    <= READ_SRAM;
                    end
                end

                READ_SRAM: begin
                    // 1-Cycle delay to simulate synchronous SRAM macro read
                    state <= SEND_DATA;
                end

                SEND_DATA: begin
                    if (bus.rvalid && bus.rready) begin
                        if (bus.rlast) begin
                            state <= IDLE; // Burst Complete
                        end else begin
                            addr_reg <= addr_reg + 32'd4; // Increment Address
                            beat_cnt <= beat_cnt + 8'd1;  // Increment Beat
                            state    <= READ_SRAM;        // Fetch next word
                        end
                    end
                end

                default: state <= IDLE;
            endcase
        end
    end

    // Synchronous ROM Data Extraction
    // Fetches based on the requested AXI address and stores it in the R channel
    always_ff @(posedge clk) begin
        if (state == IDLE && bus.arvalid && bus.arready) begin
            bus.rdata <= rom[bus.araddr[$clog2(DEPTH)+1:2]];
        end else if (state == SEND_DATA && bus.rready && !bus.rlast) begin
            bus.rdata <= rom[(addr_reg + 32'd4) >> 2];
        end
    end

    // -----------------------------------------
    // ROM Initialization (Test Program)
    // -----------------------------------------
    initial begin
`ifdef BOOT_TO_RAM
        // Multi-Hart Boot-to-RAM Trampoline:
        //   - Hart 0 (mhartid == 0): jumps directly to 0x8000_0000 in Main Memory.
        //   - Secondary Harts (mhartid != 0): enable mie.MSIE and park in WFI until
        //     woken via CLINT.msip[mhartid], then clear msip/mie and jump to 0x8000_0000.
        rom[0]  = 32'hF14022F3; // 0x00: csrr t0, mhartid
        rom[1]  = 32'h00029663; // 0x04: bnez t0, h1_park (0x10)
        rom[2]  = 32'h800000B7; // 0x08: lui  x1, 0x80000
        rom[3]  = 32'h00008067; // 0x0C: jalr x0, 0(x1)
        // h1_park (0x10):
        rom[4]  = 32'h00800293; // 0x10: addi t0, x0, 8      (MSIE bit 3)
        rom[5]  = 32'h3042A073; // 0x14: csrs mie, t0
        // h1_wfi (0x18):
        rom[6]  = 32'h10500073; // 0x18: wfi
        rom[7]  = 32'h34402373; // 0x1C: csrr t1, mip
        rom[8]  = 32'h00837313; // 0x20: andi t1, t1, 8
        rom[9]  = 32'hFE030AE3; // 0x24: beqz t1, h1_wfi (0x18)
        // Clear CLINT.msip[mhartid] (0x0200_0000 + 4*mhartid), clear mie, jump to 0x8000_0000
        rom[10] = 32'hF14022F3; // 0x28: csrr t0, mhartid
        rom[11] = 32'h00229293; // 0x2C: slli t0, t0, 2
        rom[12] = 32'h02000337; // 0x30: lui  t1, 0x02000
        rom[13] = 32'h006282B3; // 0x34: add  t0, t0, t1
        rom[14] = 32'h0002A023; // 0x38: sw   x0, 0(t0)
        rom[15] = 32'h30401073; // 0x3C: csrw mie, x0
        rom[16] = 32'h00000293; // 0x40: addi t0, x0, 0
        rom[17] = 32'h00000313; // 0x44: addi t1, x0, 0
        rom[18] = 32'h800000B7; // 0x48: lui  x1, 0x80000
        rom[19] = 32'h00008067; // 0x4C: jalr x0, 0(x1)
        for (int i = 20; i < DEPTH; i++) begin
            rom[i] = 32'h00000013; // NOP
        end
`else
        // --- 0. Memory Base Setup ---
        rom[0]  = 32'h800000b7; // lui x1, 0x80000       (x1 = 0x8000_0000 Main Mem Base)

        // --- 1. ALU & Data Forwarding Test ---
        rom[1]  = 32'h00a00113; // addi x2, x0, 10       (x2 = 10)
        rom[2]  = 32'h01410193; // addi x3, x2, 20       (x3 = 30, Tests EX->EX forwarding)
        rom[3]  = 32'h40218233; // sub  x4, x3, x2       (x4 = 20, Tests EX->EX forwarding)

        // --- 2. RV32M Divider Test ---
        rom[4]  = 32'h06400293; // addi x5, x0, 100      (x5 = 100)
        rom[5]  = 32'hff900313; // addi x6, x0, -7       (x6 = -7)
        rom[6]  = 32'h0262c3b3; // div  x7, x5, x6       (x7 = -14, stalls pipeline 16 cycles)
        rom[7]  = 32'h0262e433; // rem  x8, x5, x6       (x8 = 2, stalls pipeline 16 cycles)

        // --- 3. Branch & Control Hazard Test ---
        rom[8]  = 32'h00410463; // beq  x2, x4, +8       (10 == 20? False, no jump)
        rom[9]  = 32'h00414463; // blt  x2, x4, +8       (10 < 20? True! Branch taken)
        
        // (This instruction should be flushed/skipped by the branch)
        rom[10] = 32'hfff00113; // addi x2, x0, -1       (fail: x2 becomes -1 if branch breaks)

        // --- 4. 4-Way Cache Eviction / AXI Write Test ---
        // We must write to 5 addresses sharing the exact same index to overflow the 4 ways.
        
        // Write 1: -14 to 0x8000_0000 
        rom[11] = 32'h0070a023; // sw x7, 0x000(x1)      (Miss: Allocates Way 0, Marks Dirty)
        
        // Write 2: 2 to 0x8000_1000
        rom[12] = 32'h800014b7; // lui x9, 0x80001       (x9 = 0x8000_1000)
        rom[13] = 32'h0084a023; // sw  x8, 0x000(x9)     (Miss: Allocates Way 1, Marks Dirty)
        
        // Write 3: 20 to 0x8000_2000
        rom[14] = 32'h80002537; // lui x10, 0x80002      (x10 = 0x8000_2000)
        rom[15] = 32'h00452023; // sw  x4, 0x000(x10)    (Miss: Allocates Way 2, Marks Dirty)

        // Write 4: 30 to 0x8000_3000
        rom[16] = 32'h800035b7; // lui x11, 0x80003      (x11 = 0x8000_3000)
        rom[17] = 32'h0035a023; // sw  x3, 0x000(x11)    (Miss: Allocates Way 3. SET IS NOW FULL!)

        // Write 5: 10 to 0x8000_4000 (THE EVICTION TRIGGER)
        rom[18] = 32'h80004637; // lui x12, 0x80004      (x12 = 0x8000_4000)
        rom[19] = 32'h00262023; // sw  x2, 0x000(x12)    (MISS! Forces Way 0 Eviction -> AXI Write!)

        // --- 5. Int <-> FP Conversions, Raw Moves & f0 Writability (Single) ---
        rom[20] = 32'hd0010053; // fcvt.s.w  f0, x2, rne        (f0 = 10.0f = 41200000; tests f0 writability)
        rom[21] = 32'hd00300d3; // fcvt.s.w  f1, x6, rne        (f1 = -7.0f = C0E00000; signed int -> float)
        rom[22] = 32'hfff00693; // addi      x13, x0, -1        (x13 = 0xFFFFFFFF)
        rom[23] = 32'hd0168153; // fcvt.s.wu f2, x13, rne       (f2 = 4294967296.0f = 4F800000; Int->FP fwd + NX)
        rom[24] = 32'h3fc00737; // lui       x14, 0x3FC00       (x14 = 0x3FC00000 = 1.5f bits)
        rom[25] = 32'hf00701d3; // fmv.w.x   f3, x14            (f3 = 1.5f = 3FC00000; Int->FP fwd + NaN-box)
        rom[26] = 32'he00187d3; // fmv.x.w   x15, f3            (x15 = 0x3FC00000; FP->Int raw bit move)

        // --- 6. Single-Precision Arithmetic & Back-to-Back FP Forwarding ---
        rom[27] = 32'h00300253; // fadd.s    f4, f0, f3, rne    (f4 = 10.0 + 1.5 = 11.5f = 41380000; f0 fwd)
        rom[28] = 32'h081202d3; // fsub.s    f5, f4, f1, rne    (f5 = 11.5 - (-7.0) = 18.5f = 41940000; f4 fwd)
        rom[29] = 32'h10300353; // fmul.s    f6, f0, f3, rne    (f6 = 10.0 * 1.5 = 15.0f = 41700000; FMA_Core)
        rom[30] = 32'h183303d3; // fdiv.s    f7, f6, f3, rne    (f7 = 15.0 / 1.5 = 10.0f = 41200000; DIV_SQRT)
        rom[31] = 32'h00030453; // fadd.s    f8, f6, f0, rne    (f8 = 15.0 + 10.0 = 25.0f = 41C80000)
        rom[32] = 32'h580404d3; // fsqrt.s   f9, f8, rne        (f9 = sqrt(25.0) = 5.0f = 40A00000; DIV_SQRT)

        // --- 7. Single-Precision Fused Multiply-Add (All 4 R4 Ops + rs3 Forwarding) ---
        rom[33] = 32'h48300543; // fmadd.s   f10, f0, f3, f9    (f10 = +(10.0*1.5)+5.0 = +20.0f = 41A00000; rs3 fwd)
        rom[34] = 32'h483005c7; // fmsub.s   f11, f0, f3, f9    (f11 = +(10.0*1.5)-5.0 = +10.0f = 41200000)
        rom[35] = 32'h4830064b; // fnmsub.s  f12, f0, f3, f9    (f12 = -(10.0*1.5)+5.0 = -10.0f = C1200000)
        rom[36] = 32'h483006cf; // fnmadd.s  f13, f0, f3, f9    (f13 = -(10.0*1.5)-5.0 = -20.0f = C1A00000)

        // --- 8. Sign-Inject, Min/Max, Compare, Classify, Rounding Modes & FP->Branch ---
        rom[37] = 32'h20100753; // fsgnj.s   f14, f0, f1        (f14 = copysign(10.0, -7.0) = -10.0f = C1200000)
        rom[38] = 32'h201097d3; // fsgnjn.s  f15, f1, f1        (f15 = -(-7.0) = +7.0f = 40E00000)
        rom[39] = 32'h20172853; // fsgnjx.s  f16, f14, f1       (f16 = xor_sign(-10.0, -7.0) = +10.0f = 41200000)
        rom[40] = 32'h281008d3; // fmin.s    f17, f0, f1        (f17 = min(10.0, -7.0) = -7.0f = C0E00000)
        rom[41] = 32'h28101953; // fmax.s    f18, f0, f1        (f18 = max(10.0, -7.0) = 10.0f = 41200000)
        rom[42] = 32'ha0702853; // feq.s     x16, f0, f7        (x16 = (10.0 == 10.0) = 1)
        rom[43] = 32'ha00098d3; // flt.s     x17, f1, f0        (x17 = (-7.0 < 10.0) = 1)
        rom[44] = 32'ha0100953; // fle.s     x18, f0, f1        (x18 = (10.0 <= -7.0) = 0)
        rom[45] = 32'he00099d3; // fclass.s  x19, f1            (x19 = 0x002; negative normal)
        rom[46] = 32'hc0021a53; // fcvt.w.s  x20, f4, rtz       (x20 = trunc(11.5f) = 11)
        rom[47] = 32'hc0020ad3; // fcvt.w.s  x21, f4, rne       (x21 = rne(11.5f) = 12)
        rom[48] = 32'hc0022b53; // fcvt.w.s  x22, f4, rdn       (x22 = floor(11.5f) = 11)
        rom[49] = 32'hc0023bd3; // fcvt.w.s  x23, f4, rup       (x23 = ceil(11.5f) = 12)
        rom[50] = 32'hc0127c53; // fcvt.wu.s x24, f4, dyn       (x24 = dyn->rne(11.5f) = 12; tests frm_csr)
        rom[51] = 32'h00080463; // beq       x16, x0, +8        (1 == 0? False; tests FP->Int compare)
        rom[52] = 32'h00089463; // bne       x17, x0, +8        (1 != 0? True! Skip next instruction)
        rom[53] = 32'h06300813; // addi      x16, x0, 99        (flushed if FP compare branch works)

        // --- 9. Double-Precision (RV32D) Arithmetic, FMA, Div/Sqrt, Convert & Classify ---
        rom[54] = 32'hd20289d3; // fcvt.d.w  f19, x5, rne       (f19 = 100.0 = 40590000_00000000)
        rom[55] = 32'h42018a53; // fcvt.d.s  f20, f3, rne       (f20 = 1.5 = 3FF80000_00000000)
        rom[56] = 32'h03498ad3; // fadd.d    f21, f19, f20, rne (f21 = 101.5 = 40596000_00000000)
        rom[57] = 32'h0b498b53; // fsub.d    f22, f19, f20, rne (f22 = 98.5 = 4058A000_00000000)
        rom[58] = 32'h13498bd3; // fmul.d    f23, f19, f20, rne (f23 = 150.0 = 4062C000_00000000)
        rom[59] = 32'h1b4b8c53; // fdiv.d    f24, f23, f20, rne (f24 = 100.0 = 40590000_00000000)
        rom[60] = 32'h5a0c0cd3; // fsqrt.d   f25, f24, rne      (f25 = sqrt(100.0) = 10.0 = 40240000_00000000)
        rom[61] = 32'hcb4c8d43; // fmadd.d   f26, f25, f20, f25 (f26 = 10.0*1.5+10.0 = 25.0 = 40390000_00000000)
        rom[62] = 32'h401d0dd3; // fcvt.s.d  f27, f26, rne      (f27 = 25.0f = FFFFFFFF_41C80000)
        rom[63] = 32'hc20a9cd3; // fcvt.w.d  x25, f21, rtz      (x25 = trunc(101.5) = 101)
        rom[64] = 32'ha389ad53; // feq.d     x26, f19, f24      (x26 = (100.0 == 100.0) = 1)
        rom[65] = 32'he20d1dd3; // fclass.d  x27, f26           (x27 = 0x040; positive normal)

        // --- 10. FP Memory (FSW/FLW/FSD/FLD) & FP Load-Use Hazard (Set 4: 0x8000_0040..4F) ---
        rom[66] = 32'h0440a027; // fsw       f4, 0x40(x1)       (Store 11.5f to lower 32-bit lane 0x8000_0040)
        rom[67] = 32'h0410a227; // fsw       f1, 0x44(x1)       (Store -7.0f to upper 32-bit lane 0x8000_0044)
        rom[68] = 32'h0550b427; // fsd       f21, 0x48(x1)      (Store 101.5 double to 0x8000_0048)
        rom[69] = 32'h0400ae07; // flw       f28, 0x40(x1)      (Load 11.5f lower lane -> NaN-boxed)
        rom[70] = 32'h0440ae87; // flw       f29, 0x44(x1)      (Load -7.0f upper lane -> NaN-boxed)
        rom[71] = 32'h01ce8f53; // fadd.s    f30, f29, f28, rne (LOAD-USE HAZARD on f29! -7.0+11.5 = 4.5f = 40900000)
        rom[72] = 32'h0480bf87; // fld       f31, 0x48(x1)      (Load 101.5 double from 0x8000_0048)
        rom[73] = 32'h0b9f8e53; // fsub.d    f28, f31, f25, rne (LOAD-USE HAZARD on f31! 101.5-10.0 = 91.5 = 4056E000_00000000)

        // --- 11. FP Forwarding, Multi-Hazard Stress & Special-Value Suite (Set 5: 0x8000_0050..5F) ---
        // 11A. Simultaneous 3-Operand MEM->EX FP Forwarding on f0 (forwardA/B/C_fp_EX == 2'b10)
        rom[74]  = 32'h00318053; // fadd.s    f0, f3, f3, rne     (f0 = 1.5 + 1.5 = 3.0f = 40400000)
        rom[75]  = 32'h00000043; // fmadd.s   f0, f0, f0, f0, rne (3-op MEM->EX fwd on f0; f0 = 3*3+3 = 12.0f = 41400000)

        // 11B. Simultaneous 3-Operand WB->EX FP Forwarding on f0 (forwardA/B/C_fp_EX == 2'b01)
        rom[76]  = 32'h00100e13; // addi      x28, x0, 1          (1-cycle Int op -> advances fmadd.s f0 to WB)
        rom[77]  = 32'h00000047; // fmsub.s   f0, f0, f0, f0, rne (3-op WB->EX fwd on f0; f0 = 12*12-12 = 132.0f = 43040000)

        // 11C. FPU -> FSW MEM->EX Store-Data Forwarding (forwardB_fp_EX == 2'b10)
        rom[78]  = 32'h0400a827; // fsw       f0, 0x50(x1)        (MEM->EX fwd into FSW data; [0x50] = 132.0f)

        // 11D. Exact-Zero Cancellation + FPU -> 1-Cycle Int -> FSW WB->EX Store-Data Forwarding
        rom[79]  = 32'h08000053; // fsub.s    f0, f0, f0, rne     (Exact-zero cancel; f0 = +0.0f = 00000000)
        rom[80]  = 32'h001e0e13; // addi      x28, x28, 1         (1-cycle Int op -> advances fsub.s f0 to WB)
        rom[81]  = 32'h0400aa27; // fsw       f0, 0x54(x1)        (WB->EX fwd into FSW data; [0x54] = +0.0f)

        // 11E. FP Load-Use Hazards on rs2, rs3, and FSW rs2 (all targeting writable f0)
        rom[82]  = 32'h0500a007; // flw       f0, 0x50(x1)        (Load 132.0f into f0)
        rom[83]  = 32'h08018053; // fsub.s    f0, f3, f0, rne     (FP LOAD-USE on rs2 w/ f0! 1.5-132.0 = -130.5f = C3028000)
        rom[84]  = 32'h0400a827; // fsw       f0, 0x50(x1)        (MEM->EX fwd; [0x50] = -130.5f)
        rom[85]  = 32'h0500a007; // flw       f0, 0x50(x1)        (Load -130.5f into f0)
        rom[86]  = 32'h00318043; // fmadd.s   f0, f3, f3, f0, rne (FP LOAD-USE on rs3 w/ f0! 1.5*1.5-130.5 = -128.25f = C3004000)
        rom[87]  = 32'h0400a827; // fsw       f0, 0x50(x1)        (MEM->EX fwd; [0x50] = -128.25f)
        rom[88]  = 32'h0500a007; // flw       f0, 0x50(x1)        (Load -128.25f into f0)
        rom[89]  = 32'h0400ac27; // fsw       f0, 0x58(x1)        (FP LOAD-USE on FSW rs2 w/ f0! [0x58] = -128.25f)

        // 11F. FP->Int MEM->EX Forwarding (rs1 & rs2), BGE Flushing In-Flight FPU, Int LW->FP Load-Use
        rom[90]  = 32'he0000ed3; // fmv.x.w   x29, f0             (x29 = 0xC3004000)
        rom[91]  = 32'h000e8f13; // addi      x30, x29, 0         (FP->Int MEM->EX fwd on rs1; x30 = 0xC3004000)
        rom[92]  = 32'hc0001fd3; // fcvt.w.s  x31, f0, rtz        (x31 = -128 = 0xFFFFFF80)
        rom[93]  = 32'h01f05463; // bge       x0, x31, +8         (FP->Int MEM->EX fwd on rs2 + BGE taken: 0 >= -128)
        rom[94]  = 32'h18300053; // fdiv.s    f0, f0, f3, rne     (SHADOW: flushed by taken BGE!)
        rom[95]  = 32'h0580ae03; // lw        x28, 0x58(x1)       (Int LW; x28 = 0xC3004000)
        rom[96]  = 32'hf00e0053; // fmv.w.x   f0, x28             (Int LOAD-USE into FP! f0 = -128.25f)
        rom[97]  = 32'h00300053; // fadd.s    f0, f0, f3, rne     (MEM->EX fwd; f0 = -128.25 + 1.5 = -126.75f = C2FD8000)
        rom[98]  = 32'h0400a827; // fsw       f0, 0x50(x1)        (MEM->EX fwd; [0x50] = -126.75f = C2FD8000)

        // 11G. IEEE-754 Special Values & Exception Flags (DZ, NV, Inf, NaN, Zero Fast-Paths)
        rom[99]  = 32'h0540a007; // flw       f0, 0x54(x1)        (Load +0.0f into f0)
        rom[100] = 32'h18018053; // fdiv.s    f0, f3, f0, rne     (FP LOAD-USE + 1.5/+0.0 = +Inf = 7F800000; sets DZ)
        rom[101] = 32'h0400ae27; // fsw       f0, 0x5C(x1)        (MEM->EX fwd; [0x5C] = +Inf = 7F800000)
        rom[102] = 32'hc0001e53; // fcvt.w.s  x28, f0, rtz        (fcvt(+Inf) = 0x7FFFFFFF; sets NV)
        rom[103] = 32'h08000053; // fsub.s    f0, f0, f0, rne     (+Inf - +Inf = qNaN = 7FC00000; sets NV)
        rom[104] = 32'h58008053; // fsqrt.s   f0, f1, rne         (sqrt(-7.0f) = qNaN = 7FC00000; sets NV)
        rom[105] = 32'h28300053; // fmin.s    f0, f0, f3, rne     (fmin(qNaN, 1.5f) = 1.5f; MEM->EX qNaN fwd)
        rom[106] = 32'hd0000053; // fcvt.s.w  f0, x0, rne         (f0 = +0.0f from int 0)
        rom[107] = 32'h00300043; // fmadd.s   f0, f0, f3, f0, rne (0.0*1.5 + 0.0 = +0.0f; FMA zero fast-path)
        rom[108] = 32'h18000053; // fdiv.s    f0, f0, f0, rne     (0.0 / 0.0 = qNaN; DIV 0/0 fast-path)
        rom[109] = 32'h58000053; // fsqrt.s   f0, f0, rne         (sqrt(qNaN) = qNaN; SQRT NaN fast-path)
        rom[110] = 32'hd0010053; // fcvt.s.w  f0, x2, rne         (Restore f0 = 10.0f = 41200000)

        // --- 12. Full 16-Byte (64b<->32b AXI) Eviction & Refill Verification (Set 4: 0x8000_0040..4F) ---
        // Set 4 Way 0 holds dirty 16B line: [0x40]=11.5f, [0x44]=-7.0f, [0x48..4F]=101.5 double.
        // Write 4 conflicting lines to Set 4 to evict Way 0 to MainMem, then reload via FLD & FLW.
        rom[111] = 32'h0424a023; // sw        x2, 0x40(x9)        (0x8000_1040 -> Way 1)
        rom[112] = 32'h04352023; // sw        x3, 0x40(x10)       (0x8000_2040 -> Way 2)
        rom[113] = 32'h0445a023; // sw        x4, 0x40(x11)       (0x8000_3040 -> Way 3; Set 4 full)
        rom[114] = 32'h04562023; // sw        x5, 0x40(x12)       (0x8000_4040 -> EVICTS 0x8000_0040..4F to RAM!)
        rom[115] = 32'h0480bf87; // fld       f31, 0x48(x1)       (MISS -> REFILLS 16B line from RAM; f31=101.5)
        rom[116] = 32'h0440ae87; // flw       f29, 0x44(x1)       (HIT on refilled upper 32b lane; f29=-7.0f)

        // --- End of Test ---
        rom[117] = 32'h0000006f; // hang: jal x0, hang            (Infinite loop at PC = 0x000001D4)
        
        // Fill the rest with NOPs
        for (int i = 118; i < DEPTH; i++) begin
            rom[i] = 32'h00000013; 
        end
`endif
    end
endmodule
