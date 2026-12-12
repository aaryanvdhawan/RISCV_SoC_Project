#!/usr/bin/env python3
"""
tests/gen_random_rv32.py - Seeded Random RV32IMFD Program Generator
================================================================================
Generates self-terminating (tohost = 1) randomized RV32IMFD + Zicsr assembly
programs compatible with `tests/asm_rv32.py` for lockstep ISS differential
co-simulation (`./flow.py sys-sim --cosim --random 10`).

Register reservations:
  - x0: hardwired zero
  - x1: scratch RAM base pointer (0x8004_0000, 64-byte aligned window)
  - x2: outer loop iteration counter
  - x3..x31, f0..f31: randomized working registers
"""

from __future__ import annotations

import argparse
import random
from pathlib import Path
from typing import List


INT_REGS = [f"x{i}" for i in range(3, 32)]
FP_REGS = [f"f{i}" for i in range(0, 32)]
RMS = ["rne", "rtz", "rdn", "rup", "rmm", "dyn"]

ALU_R_OPS = ["add", "sub", "sll", "slt", "sltu", "xor", "srl", "sra", "or", "and"]
ALU_I_OPS = ["addi", "slti", "sltiu", "xori", "ori", "andi"]
SHIFT_I_OPS = ["slli", "srli", "srai"]
RV32M_OPS = ["mul", "mulh", "mulhsu", "mulhu", "div", "divu", "rem", "remu"]
BRANCH_OPS = ["beq", "bne", "blt", "bge", "bltu", "bgeu"]

FP_BIN_S = ["fadd.s", "fsub.s", "fmul.s", "fdiv.s"]
FP_BIN_D = ["fadd.d", "fsub.d", "fmul.d", "fdiv.d"]
FP_FMA_S = ["fmadd.s", "fmsub.s", "fnmsub.s", "fnmadd.s"]
FP_FMA_D = ["fmadd.d", "fmsub.d", "fnmsub.d", "fnmadd.d"]
FP_SGN_S = ["fsgnj.s", "fsgnjn.s", "fsgnjx.s", "fmin.s", "fmax.s"]
FP_SGN_D = ["fsgnj.d", "fsgnjn.d", "fsgnjx.d", "fmin.d", "fmax.d"]
FP_CMP_S = ["feq.s", "flt.s", "fle.s"]
FP_CMP_D = ["feq.d", "flt.d", "fle.d"]


def emit_li(reg: str, val: int) -> List[str]:
    val &= 0xFFFFFFFF
    lo = val & 0xFFF
    if lo >= 0x800:
        lo -= 0x1000
    hi = ((val - lo) >> 12) & 0xFFFFF
    if hi == 0:
        return [f"    addi {reg}, x0, {lo}"]
    if lo == 0:
        return [f"    lui  {reg}, 0x{hi:x}"]
    return [f"    lui  {reg}, 0x{hi:x}", f"    addi {reg}, {reg}, {lo}"]


def generate_program(seed: int, target_insns: int = 5200, loop_iters: int = 8) -> str:
    rng = random.Random(seed)
    body_insns = max(64, target_insns // max(1, loop_iters))

    lines: List[str] = [
        f"# Auto-generated random RV32IMFD program (seed=0x{seed:08x}, target_insns~={target_insns})",
        ".text",
        ".globl _start",
        "_start:",
        "    # x1 = scratch RAM base (0x8004_0000)",
        "    lui  x1, 0x80040",
    ]

    # Seed integer working registers with corner + random values
    corners = [0, 1, 0xFFFFFFFF, 0x7FFFFFFF, 0x80000000, 7, 0xFFFFFFF9, 42, 0x12345678, 0x3FC00000]
    for idx, reg in enumerate(INT_REGS):
        val = corners[idx] if idx < len(corners) else rng.getrandbits(32)
        lines.extend(emit_li(reg, val))

    # Initialize 64-byte scratch RAM window (0(x1)..60(x1))
    for off in range(0, 64, 4):
        lines.append(f"    sw   {rng.choice(INT_REGS)}, {off}(x1)")

    # Initialize FP registers (half FP32, half FP64)
    for idx, freg in enumerate(FP_REGS):
        src = INT_REGS[idx % len(INT_REGS)]
        if idx % 2 == 0:
            lines.append(f"    fcvt.s.w {freg}, {src}, rne")
        else:
            lines.append(f"    fcvt.d.w {freg}, {src}, rne")

    # Outer loop counter in x2 so each program retires ~target_insns with compact code
    lines.append(f"    addi x2, x0, {loop_iters}")
    lines.append("main_loop:")

    label_id = 0
    i = 0
    while i < body_insns:
        kind = rng.choices(
            ["alu_r", "alu_i", "shift_i", "rv32m", "mem_int", "mem_fp", "fp_s", "fp_d", "fp_cvt", "branch", "csr"],
            weights=[20, 16, 6, 10, 12, 8, 12, 10, 6, 6, 4],
            k=1,
        )[0]

        if kind == "alu_r":
            op = rng.choice(ALU_R_OPS)
            lines.append(f"    {op} {rng.choice(INT_REGS)}, {rng.choice(INT_REGS)}, {rng.choice(INT_REGS)}")
            i += 1
        elif kind == "alu_i":
            op = rng.choice(ALU_I_OPS)
            imm = rng.randint(-2048, 2047)
            lines.append(f"    {op} {rng.choice(INT_REGS)}, {rng.choice(INT_REGS)}, {imm}")
            i += 1
        elif kind == "shift_i":
            op = rng.choice(SHIFT_I_OPS)
            sh = rng.randint(0, 31)
            lines.append(f"    {op} {rng.choice(INT_REGS)}, {rng.choice(INT_REGS)}, {sh}")
            i += 1
        elif kind == "rv32m":
            op = rng.choice(RV32M_OPS)
            lines.append(f"    {op} {rng.choice(INT_REGS)}, {rng.choice(INT_REGS)}, {rng.choice(INT_REGS)}")
            i += 1
        elif kind == "mem_int":
            choice = rng.choice(["sb", "sh", "sw", "lb", "lh", "lw", "lbu", "lhu"])
            if choice in ("sw", "lw"):
                off = rng.randrange(0, 64, 4)
            elif choice in ("sh", "lh", "lhu"):
                off = rng.randrange(0, 64, 2)
            else:
                off = rng.randrange(0, 64, 1)
            lines.append(f"    {choice} {rng.choice(INT_REGS)}, {off}(x1)")
            i += 1
        elif kind == "mem_fp":
            choice = rng.choice(["fsw", "flw", "fsd", "fld"])
            off = rng.randrange(0, 64, 8) if choice in ("fsd", "fld") else rng.randrange(0, 64, 4)
            lines.append(f"    {choice} {rng.choice(FP_REGS)}, {off}(x1)")
            i += 1
        elif kind == "fp_s":
            sub = rng.choice(["bin", "fma", "sgn", "cmp", "sqrt"])
            rm = rng.choice(RMS)
            if sub == "bin":
                lines.append(f"    {rng.choice(FP_BIN_S)} {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}, {rm}")
            elif sub == "fma":
                lines.append(
                    f"    {rng.choice(FP_FMA_S)} {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}, "
                    f"{rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}, {rm}"
                )
            elif sub == "sgn":
                lines.append(f"    {rng.choice(FP_SGN_S)} {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}")
            elif sub == "cmp":
                lines.append(f"    {rng.choice(FP_CMP_S)} {rng.choice(INT_REGS)}, {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}")
            else:
                lines.append(f"    fsqrt.s {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}, {rm}")
            i += 1
        elif kind == "fp_d":
            sub = rng.choice(["bin", "fma", "sgn", "cmp", "sqrt"])
            rm = rng.choice(RMS)
            if sub == "bin":
                lines.append(f"    {rng.choice(FP_BIN_D)} {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}, {rm}")
            elif sub == "fma":
                lines.append(
                    f"    {rng.choice(FP_FMA_D)} {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}, "
                    f"{rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}, {rm}"
                )
            elif sub == "sgn":
                lines.append(f"    {rng.choice(FP_SGN_D)} {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}")
            elif sub == "cmp":
                lines.append(f"    {rng.choice(FP_CMP_D)} {rng.choice(INT_REGS)}, {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}")
            else:
                lines.append(f"    fsqrt.d {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}, {rm}")
            i += 1
        elif kind == "fp_cvt":
            sub = rng.choice(["f2i_s", "f2i_d", "i2f_s", "i2f_d", "s2d", "d2s", "mv_x_w", "mv_w_x", "cls_s", "cls_d"])
            rm = rng.choice(RMS)
            if sub == "f2i_s":
                lines.append(f"    {rng.choice(['fcvt.w.s', 'fcvt.wu.s'])} {rng.choice(INT_REGS)}, {rng.choice(FP_REGS)}, {rm}")
            elif sub == "f2i_d":
                lines.append(f"    {rng.choice(['fcvt.w.d', 'fcvt.wu.d'])} {rng.choice(INT_REGS)}, {rng.choice(FP_REGS)}, {rm}")
            elif sub == "i2f_s":
                lines.append(f"    {rng.choice(['fcvt.s.w', 'fcvt.s.wu'])} {rng.choice(FP_REGS)}, {rng.choice(INT_REGS)}, {rm}")
            elif sub == "i2f_d":
                lines.append(f"    {rng.choice(['fcvt.d.w', 'fcvt.d.wu'])} {rng.choice(FP_REGS)}, {rng.choice(INT_REGS)}, {rm}")
            elif sub == "s2d":
                lines.append(f"    fcvt.d.s {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}, {rm}")
            elif sub == "d2s":
                lines.append(f"    fcvt.s.d {rng.choice(FP_REGS)}, {rng.choice(FP_REGS)}, {rm}")
            elif sub == "mv_x_w":
                lines.append(f"    fmv.x.w {rng.choice(INT_REGS)}, {rng.choice(FP_REGS)}")
            elif sub == "mv_w_x":
                lines.append(f"    fmv.w.x {rng.choice(FP_REGS)}, {rng.choice(INT_REGS)}")
            elif sub == "cls_s":
                lines.append(f"    fclass.s {rng.choice(INT_REGS)}, {rng.choice(FP_REGS)}")
            else:
                lines.append(f"    fclass.d {rng.choice(INT_REGS)}, {rng.choice(FP_REGS)}")
            i += 1
        elif kind == "branch":
            lbl = f"br_skip_{label_id}"
            label_id += 1
            op = rng.choice(BRANCH_OPS)
            lines.append(f"    {op} {rng.choice(INT_REGS)}, {rng.choice(INT_REGS)}, {lbl}")
            for _ in range(rng.randint(1, 3)):
                lines.append(f"    {rng.choice(ALU_R_OPS)} {rng.choice(INT_REGS)}, {rng.choice(INT_REGS)}, {rng.choice(INT_REGS)}")
            lines.append(f"{lbl}:")
            i += 3
        else:  # csr
            sub = rng.choice(["rd_fflags", "rd_mstatus", "rd_misa", "rd_minstret", "wr_frm"])
            if sub == "rd_fflags":
                lines.append(f"    csrrs {rng.choice(INT_REGS)}, fflags, x0")
            elif sub == "rd_mstatus":
                lines.append(f"    csrrs {rng.choice(INT_REGS)}, mstatus, x0")
            elif sub == "rd_misa":
                lines.append(f"    csrrs {rng.choice(INT_REGS)}, misa, x0")
            elif sub == "rd_minstret":
                lines.append(f"    csrrs {rng.choice(INT_REGS)}, minstret, x0")
            else:
                lines.append(f"    csrrwi {rng.choice(INT_REGS)}, frm, {rng.randint(0, 4)}")
            i += 1

    lines.extend([
        "    addi x2, x2, -1",
        "    bne  x2, x0, main_loop",
        "    tohost_pass",
    ])
    return "\n".join(lines) + "\n"


def main() -> None:
    ap = argparse.ArgumentParser(description="Generate a seeded random RV32IMFD .S test program.")
    ap.add_argument("--seed", type=lambda s: int(s, 0), default=0x20261211, help="PRNG seed")
    ap.add_argument("--insns", type=int, default=5200, help="Target retired instruction count")
    ap.add_argument("--loops", type=int, default=8, help="Loop iterations")
    ap.add_argument("-o", "--output", required=True, help="Output .S path")
    args = ap.parse_args()

    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(generate_program(args.seed, args.insns, args.loops), encoding="utf-8")


if __name__ == "__main__":
    main()
