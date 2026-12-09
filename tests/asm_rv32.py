#!/usr/bin/env python3
"""
tests/asm_rv32.py - Lightweight Zero-Dependency RV32IMFD Assembler

Assembles modular `.S` assembly tests into Verilog `$readmemh` 32-bit word `.hex`
files for `RISCV_SoC_sim` (booting at 0x8000_0000).
"""

import argparse
import re
import sys
from pathlib import Path
from typing import Dict, List, Tuple

BASE_ADDR = 0x80000000
TOHOST_ADDR = 0x8FFFFFF0

INT_REGS: Dict[str, int] = {
    "zero": 0, "ra": 1, "sp": 2, "gp": 3, "tp": 4,
    "t0": 5, "t1": 6, "t2": 7,
    "s0": 8, "fp": 8, "s1": 9,
    "a0": 10, "a1": 11, "a2": 12, "a3": 13, "a4": 14, "a5": 15, "a6": 16, "a7": 17,
    "s2": 18, "s3": 19, "s4": 20, "s5": 21, "s6": 22, "s7": 23,
    "s8": 24, "s9": 25, "s10": 26, "s11": 27,
    "t3": 28, "t4": 29, "t5": 30, "t6": 31,
}
for _i in range(32):
    INT_REGS[f"x{_i}"] = _i

FP_REGS: Dict[str, int] = {}
for _i in range(32):
    FP_REGS[f"f{_i}"] = _i
for _idx, _name in enumerate(
    ["ft0", "ft1", "ft2", "ft3", "ft4", "ft5", "ft6", "ft7",
     "fs0", "fs1", "fa0", "fa1", "fa2", "fa3", "fa4", "fa5",
     "fa6", "fa7", "fs2", "fs3", "fs4", "fs5", "fs6", "fs7",
     "fs8", "fs9", "fs10", "fs11", "ft8", "ft9", "ft10", "ft11"]
):
    FP_REGS[_name] = _idx

RM_MAP = {"rne": 0, "rtz": 1, "rdn": 2, "rup": 3, "rmm": 4, "dyn": 7}

CSR_MAP: Dict[str, int] = {
    "fflags": 0x001, "frm": 0x002, "fcsr": 0x003,
    "sstatus": 0x100, "sie": 0x104, "stvec": 0x105, "scounteren": 0x106,
    "sscratch": 0x140, "sepc": 0x141, "scause": 0x142, "stval": 0x143, "sip": 0x144, "satp": 0x180,
    "mstatus": 0x300, "misa": 0x301, "medeleg": 0x302, "mideleg": 0x303, "mie": 0x304,
    "mtvec": 0x305, "mcounteren": 0x306, "mstatush": 0x310,
    "mscratch": 0x340, "mepc": 0x341, "mcause": 0x342, "mtval": 0x343, "mip": 0x344,
    "mcycle": 0xB00, "minstret": 0xB02, "mhpmcounter3": 0xB03, "mhpmcounter4": 0xB04,
    "mcycleh": 0xB80, "minstreth": 0xB82, "mhpmcounter3h": 0xB83, "mhpmcounter4h": 0xB84,
    "cycle": 0xC00, "time": 0xC01, "instret": 0xC02, "hpmcounter3": 0xC03, "hpmcounter4": 0xC04,
    "cycleh": 0xC80, "timeh": 0xC81, "instreth": 0xC82, "hpmcounter3h": 0xC83, "hpmcounter4h": 0xC84,
    "mvendorid": 0xF11, "marchid": 0xF12, "mimpid": 0xF13, "mhartid": 0xF14,
}


def parse_csr(tok: str, equs: Dict[str, int]) -> int:
    t = tok.strip().lower()
    if t in CSR_MAP:
        return CSR_MAP[t]
    return parse_imm(tok, equs) & 0xFFF


def reg_i(tok: str) -> int:
    t = tok.strip().lower()
    if t not in INT_REGS:
        raise ValueError(f"Unknown integer register: {tok}")
    return INT_REGS[t]


def reg_f(tok: str) -> int:
    t = tok.strip().lower()
    if t not in FP_REGS:
        raise ValueError(f"Unknown FP register: {tok}")
    return FP_REGS[t]


def parse_imm(tok: str, equs: Dict[str, int]) -> int:
    t = tok.strip()
    if t in equs:
        return equs[t]
    return int(t, 0)


def parse_mem(tok: str, equs: Dict[str, int]) -> Tuple[int, int]:
    m = re.match(r"^\s*([^\(\)]*)\(\s*([A-Za-z0-9_]+)\s*\)\s*$", tok)
    if not m:
        raise ValueError(f"Invalid memory operand: {tok}")
    off_str = m.group(1).strip()
    off = parse_imm(off_str, equs) if off_str else 0
    return off, reg_i(m.group(2))


def enc_r(funct7: int, rs2: int, rs1: int, funct3: int, rd: int, opcode: int) -> int:
    return ((funct7 & 0x7F) << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | ((funct3 & 0x7) << 12) | ((rd & 0x1F) << 7) | (opcode & 0x7F)


def enc_i(imm: int, rs1: int, funct3: int, rd: int, opcode: int) -> int:
    return ((imm & 0xFFF) << 20) | ((rs1 & 0x1F) << 15) | ((funct3 & 0x7) << 12) | ((rd & 0x1F) << 7) | (opcode & 0x7F)


def enc_s(imm: int, rs2: int, rs1: int, funct3: int, opcode: int) -> int:
    return (((imm >> 5) & 0x7F) << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | ((funct3 & 0x7) << 12) | ((imm & 0x1F) << 7) | (opcode & 0x7F)


def enc_b(off: int, rs2: int, rs1: int, funct3: int, opcode: int = 0x63) -> int:
    b12 = (off >> 12) & 0x1
    b10_5 = (off >> 5) & 0x3F
    b4_1 = (off >> 1) & 0xF
    b11 = (off >> 11) & 0x1
    return (b12 << 31) | (b10_5 << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | ((funct3 & 0x7) << 12) | (b4_1 << 8) | (b11 << 7) | (opcode & 0x7F)


def enc_u(imm20: int, rd: int, opcode: int) -> int:
    return ((imm20 & 0xFFFFF) << 12) | ((rd & 0x1F) << 7) | (opcode & 0x7F)


def enc_j(off: int, rd: int, opcode: int = 0x6F) -> int:
    b20 = (off >> 20) & 0x1
    b10_1 = (off >> 1) & 0x3FF
    b11 = (off >> 11) & 0x1
    b19_12 = (off >> 12) & 0xFF
    return (b20 << 31) | (b10_1 << 21) | (b11 << 20) | (b19_12 << 12) | ((rd & 0x1F) << 7) | (opcode & 0x7F)


def enc_r4(rs3: int, fmt: int, rs2: int, rs1: int, rm: int, rd: int, opcode: int) -> int:
    return ((rs3 & 0x1F) << 27) | ((fmt & 0x3) << 25) | ((rs2 & 0x1F) << 20) | ((rs1 & 0x1F) << 15) | ((rm & 0x7) << 12) | ((rd & 0x1F) << 7) | (opcode & 0x7F)


def split_li(val: int) -> Tuple[int, int]:
    val32 = val & 0xFFFFFFFF
    lo = val32 & 0xFFF
    if lo & 0x800:
        lo -= 0x1000
    hi = ((val32 - lo) >> 12) & 0xFFFFF
    return hi, lo


def strip_comment(line: str) -> str:
    for marker in ("#", "//", ";"):
        idx = line.find(marker)
        if idx != -1:
            line = line[:idx]
    return line.strip()


def expand_macros(lines: List[str], equs: Dict[str, int]) -> List[Tuple[int, str]]:
    """Expand pseudo-instructions and macros into (line_no, stmt) pairs."""
    out: List[Tuple[int, str]] = []
    for lineno, raw in enumerate(lines, start=1):
        s = strip_comment(raw)
        if not s:
            continue
        # Handle label prefix on same line
        while ":" in s:
            lbl, rest = s.split(":", 1)
            out.append((lineno, lbl.strip() + ":"))
            s = rest.strip()
        if not s:
            continue

        parts = [p.strip() for p in re.split(r"[,\s]+", s, maxsplit=1)]
        op = parts[0].lower()
        args = [a.strip() for a in parts[1].split(",")] if len(parts) > 1 and parts[1] else []

        if op == ".equ" and len(args) == 2:
            equs[args[0]] = parse_imm(args[1], equs)
            continue
        if op in (".text", ".data", ".globl", ".global", ".align"):
            continue

        if op == "nop":
            out.append((lineno, "addi x0, x0, 0"))
        elif op == "mv":
            out.append((lineno, f"addi {args[0]}, {args[1]}, 0"))
        elif op == "not":
            out.append((lineno, f"xori {args[0]}, {args[1]}, -1"))
        elif op == "neg":
            out.append((lineno, f"sub {args[0]}, x0, {args[1]}"))
        elif op == "csrr":
            out.append((lineno, f"csrrs {args[0]}, {args[1]}, x0"))
        elif op == "csrw":
            out.append((lineno, f"csrrw x0, {args[0]}, {args[1]}"))
        elif op == "csrs":
            out.append((lineno, f"csrrs x0, {args[0]}, {args[1]}"))
        elif op == "csrc":
            out.append((lineno, f"csrrc x0, {args[0]}, {args[1]}"))
        elif op == "csrwi":
            out.append((lineno, f"csrrwi x0, {args[0]}, {args[1]}"))
        elif op == "csrsi":
            out.append((lineno, f"csrrsi x0, {args[0]}, {args[1]}"))
        elif op == "csrci":
            out.append((lineno, f"csrrci x0, {args[0]}, {args[1]}"))
        elif op == "la":
            # Two-instruction PC-relative/absolute label load resolved in pass 2 via pseudo-op
            out.append((lineno, f"la_hi {args[0]}, {args[1]}"))
            out.append((lineno, f"la_lo {args[0]}, {args[1]}"))
        elif op == "seqz":
            out.append((lineno, f"sltiu {args[0]}, {args[1]}, 1"))
        elif op == "snez":
            out.append((lineno, f"sltu {args[0]}, x0, {args[1]}"))
        elif op == "j":
            out.append((lineno, f"jal x0, {args[0]}"))
        elif op == "jr":
            out.append((lineno, f"jalr x0, 0({args[0]})"))
        elif op == "ret":
            out.append((lineno, "jalr x0, 0(x1)"))
        elif op == "beqz":
            out.append((lineno, f"beq {args[0]}, x0, {args[1]}"))
        elif op == "bnez":
            out.append((lineno, f"bne {args[0]}, x0, {args[1]}"))
        elif op == "bgt":
            out.append((lineno, f"blt {args[1]}, {args[0]}, {args[2]}"))
        elif op == "ble":
            out.append((lineno, f"bge {args[1]}, {args[0]}, {args[2]}"))
        elif op == "bgtu":
            out.append((lineno, f"bltu {args[1]}, {args[0]}, {args[2]}"))
        elif op == "bleu":
            out.append((lineno, f"bgeu {args[1]}, {args[0]}, {args[2]}"))
        elif op == "li":
            val = parse_imm(args[1], equs)
            sval = val - 0x100000000 if (val & 0x80000000) else val
            if -2048 <= sval <= 2047:
                out.append((lineno, f"addi {args[0]}, x0, {sval}"))
            else:
                hi, lo = split_li(val)
                out.append((lineno, f"lui {args[0]}, {hi}"))
                if lo != 0:
                    out.append((lineno, f"addi {args[0]}, {args[0]}, {lo}"))
        elif op in ("tohost_pass", "tohost_fail", "tohost_exit"):
            # Write tohost at 0x8FFFFFF0, then flush the 4-way L1D set (0x3F) via 4KB strides
            if op == "tohost_pass":
                out.append((lineno, "addi x30, x0, 1"))
            elif op == "tohost_fail":
                code = (parse_imm(args[0], equs) << 1) | 1
                hi, lo = split_li(code)
                if -2048 <= code <= 2047:
                    out.append((lineno, f"addi x30, x0, {code}"))
                else:
                    out.append((lineno, f"lui x30, {hi}"))
                    if lo != 0:
                        out.append((lineno, f"addi x30, x30, {lo}"))
            else:
                out.append((lineno, f"addi x30, {args[0]}, 0"))
            # 0x8FFFFFF0 = lui 0x90000 + (-16)
            out.append((lineno, "lui x31, 0x90000"))
            out.append((lineno, "sw x30, -16(x31)"))
            # 8 conflicting ways in same 16B set (4KB = 0x1000 stride) -> evicts 0x8FFFFFF0
            # out of both 4-way L1D (set 0x3F) AND 4-way L2_Cache (set 0xFF) to external DRAM
            for k in range(1, 9):
                hi, lo = split_li(0x8FFF0FF0 + k * 0x1000)
                out.append((lineno, f"lui x31, {hi}"))
                out.append((lineno, f"sw x0, {lo}(x31)"))
            out.append((lineno, "jal x0, 0"))
        else:
            out.append((lineno, s))
    return out


def assemble(src_path: Path) -> List[int]:
    lines = src_path.read_text(encoding="utf-8").splitlines()
    equs: Dict[str, int] = {"TOHOST": TOHOST_ADDR}
    stmts = expand_macros(lines, equs)

    # Pass 1: collect labels
    labels: Dict[str, int] = {}
    pc = BASE_ADDR
    inst_stmts: List[Tuple[int, int, str]] = []
    for lineno, s in stmts:
        if s.endswith(":"):
            lbl = s[:-1].strip()
            if lbl in labels:
                raise ValueError(f"Line {lineno}: duplicate label '{lbl}'")
            labels[lbl] = pc
        else:
            inst_stmts.append((lineno, pc, s))
            pc += 4

    # Pass 2: encode
    words: List[int] = []
    for lineno, cur_pc, s in inst_stmts:
        try:
            words.append(encode_stmt(s, cur_pc, labels, equs))
        except Exception as exc:
            raise ValueError(f"{src_path}:{lineno}: '{s}': {exc}") from exc
    return words


def resolve_target(tok: str, cur_pc: int, labels: Dict[str, int], equs: Dict[str, int]) -> int:
    t = tok.strip()
    if t in labels:
        return labels[t] - cur_pc
    return parse_imm(t, equs)


def encode_stmt(s: str, cur_pc: int, labels: Dict[str, int], equs: Dict[str, int]) -> int:
    parts = re.split(r"[\s]+", s, maxsplit=1)
    op = parts[0].lower()
    args = [a.strip() for a in parts[1].split(",")] if len(parts) > 1 and parts[1] else []

    if op == ".word":
        return parse_imm(args[0], equs) & 0xFFFFFFFF

    # Label address helper (la rd, label -> lui + addi)
    if op == "la_hi":
        target = labels[args[1].strip()]
        hi, _ = split_li(target)
        return enc_u(hi, reg_i(args[0]), 0x37)
    if op == "la_lo":
        target = labels[args[1].strip()]
        _, lo = split_li(target)
        return enc_i(lo, reg_i(args[0]), 0, reg_i(args[0]), 0x13)

    # MISC-MEM & SYSTEM / Zicsr
    if op == "fence":
        return enc_i(0x0FF, 0, 0, 0, 0x0F)
    if op == "fence.i":
        return enc_i(0x000, 0, 1, 0, 0x0F)
    if op == "ecall":
        return enc_i(0x000, 0, 0, 0, 0x73)
    if op == "ebreak":
        return enc_i(0x001, 0, 0, 0, 0x73)
    if op == "mret":
        return enc_i(0x302, 0, 0, 0, 0x73)
    if op == "sret":
        return enc_i(0x102, 0, 0, 0, 0x73)
    if op == "wfi":
        return enc_i(0x105, 0, 0, 0, 0x73)
    if op == "sfence.vma":
        rs1 = reg_i(args[0]) if len(args) > 0 else 0
        rs2 = reg_i(args[1]) if len(args) > 1 else 0
        return enc_r(0x09, rs2, rs1, 0, 0, 0x73)

    csr_reg_ops = {"csrrw": 1, "csrrs": 2, "csrrc": 3}
    if op in csr_reg_ops:
        return enc_i(parse_csr(args[1], equs), reg_i(args[2]), csr_reg_ops[op], reg_i(args[0]), 0x73)

    csr_imm_ops = {"csrrwi": 5, "csrrsi": 6, "csrrci": 7}
    if op in csr_imm_ops:
        uimm = parse_imm(args[2], equs) & 0x1F
        return enc_i(parse_csr(args[1], equs), uimm, csr_imm_ops[op], reg_i(args[0]), 0x73)

    # U-type
    if op == "lui":
        return enc_u(parse_imm(args[1], equs), reg_i(args[0]), 0x37)
    if op == "auipc":
        return enc_u(parse_imm(args[1], equs), reg_i(args[0]), 0x17)

    # J-type
    if op == "jal":
        if len(args) == 1:
            return enc_j(resolve_target(args[0], cur_pc, labels, equs), 1)
        return enc_j(resolve_target(args[1], cur_pc, labels, equs), reg_i(args[0]))
    if op == "jalr":
        if len(args) == 2:
            off, rs1 = parse_mem(args[1], equs)
            return enc_i(off, rs1, 0, reg_i(args[0]), 0x67)
        return enc_i(parse_imm(args[2], equs), reg_i(args[1]), 0, reg_i(args[0]), 0x67)

    # B-type
    b_ops = {"beq": 0, "bne": 1, "blt": 4, "bge": 5, "bltu": 6, "bgeu": 7}
    if op in b_ops:
        off = resolve_target(args[2], cur_pc, labels, equs)
        return enc_b(off, reg_i(args[1]), reg_i(args[0]), b_ops[op])

    # Loads
    l_ops = {"lb": 0, "lh": 1, "lw": 2, "lbu": 4, "lhu": 5}
    if op in l_ops:
        off, rs1 = parse_mem(args[1], equs)
        return enc_i(off, rs1, l_ops[op], reg_i(args[0]), 0x03)

    # Stores
    s_ops = {"sb": 0, "sh": 1, "sw": 2}
    if op in s_ops:
        off, rs1 = parse_mem(args[1], equs)
        return enc_s(off, reg_i(args[0]), rs1, s_ops[op], 0x23)

    # OP-IMM
    i_ops = {"addi": 0, "slti": 2, "sltiu": 3, "xori": 4, "ori": 6, "andi": 7}
    if op in i_ops:
        return enc_i(parse_imm(args[2], equs), reg_i(args[1]), i_ops[op], reg_i(args[0]), 0x13)
    if op == "slli":
        return enc_r(0x00, parse_imm(args[2], equs) & 0x1F, reg_i(args[1]), 1, reg_i(args[0]), 0x13)
    if op == "srli":
        return enc_r(0x00, parse_imm(args[2], equs) & 0x1F, reg_i(args[1]), 5, reg_i(args[0]), 0x13)
    if op == "srai":
        return enc_r(0x20, parse_imm(args[2], equs) & 0x1F, reg_i(args[1]), 5, reg_i(args[0]), 0x13)

    # OP (RV32I + RV32M)
    r_ops = {
        "add": (0x00, 0), "sub": (0x20, 0), "sll": (0x00, 1), "slt": (0x00, 2),
        "sltu": (0x00, 3), "xor": (0x00, 4), "srl": (0x00, 5), "sra": (0x20, 5),
        "or": (0x00, 6), "and": (0x00, 7),
        "mul": (0x01, 0), "mulh": (0x01, 1), "mulhsu": (0x01, 2), "mulhu": (0x01, 3),
        "div": (0x01, 4), "divu": (0x01, 5), "rem": (0x01, 6), "remu": (0x01, 7),
    }
    if op in r_ops:
        f7, f3 = r_ops[op]
        return enc_r(f7, reg_i(args[2]), reg_i(args[1]), f3, reg_i(args[0]), 0x33)

    # FP Loads/Stores
    if op == "flw":
        off, rs1 = parse_mem(args[1], equs)
        return enc_i(off, rs1, 2, reg_f(args[0]), 0x07)
    if op == "fld":
        off, rs1 = parse_mem(args[1], equs)
        return enc_i(off, rs1, 3, reg_f(args[0]), 0x07)
    if op == "fsw":
        off, rs1 = parse_mem(args[1], equs)
        return enc_s(off, reg_f(args[0]), rs1, 2, 0x27)
    if op == "fsd":
        off, rs1 = parse_mem(args[1], equs)
        return enc_s(off, reg_f(args[0]), rs1, 3, 0x27)

    # FP R4 (FMA)
    r4_ops = {
        "fmadd.s": (0, 0x43), "fmsub.s": (0, 0x47), "fnmsub.s": (0, 0x4B), "fnmadd.s": (0, 0x4F),
        "fmadd.d": (1, 0x43), "fmsub.d": (1, 0x47), "fnmsub.d": (1, 0x4B), "fnmadd.d": (1, 0x4F),
    }
    if op in r4_ops:
        fmt, opc = r4_ops[op]
        rm = RM_MAP[args[4].lower()] if len(args) > 4 else 0
        return enc_r4(reg_f(args[3]), fmt, reg_f(args[2]), reg_f(args[1]), rm, reg_f(args[0]), opc)

    # FP R-type (OP-FP = 0x53)
    fp_bin_rm = {
        "fadd.s": 0x00, "fsub.s": 0x04, "fmul.s": 0x08, "fdiv.s": 0x0C,
        "fadd.d": 0x01, "fsub.d": 0x05, "fmul.d": 0x09, "fdiv.d": 0x0D,
    }
    if op in fp_bin_rm:
        rm = RM_MAP[args[3].lower()] if len(args) > 3 else 0
        return enc_r(fp_bin_rm[op], reg_f(args[2]), reg_f(args[1]), rm, reg_f(args[0]), 0x53)

    if op in ("fsqrt.s", "fsqrt.d"):
        f7 = 0x2C if op.endswith(".s") else 0x2D
        rm = RM_MAP[args[2].lower()] if len(args) > 2 else 0
        return enc_r(f7, 0, reg_f(args[1]), rm, reg_f(args[0]), 0x53)

    fp_sgnj = {
        "fsgnj.s": (0x10, 0), "fsgnjn.s": (0x10, 1), "fsgnjx.s": (0x10, 2),
        "fsgnj.d": (0x11, 0), "fsgnjn.d": (0x11, 1), "fsgnjx.d": (0x11, 2),
        "fmin.s": (0x14, 0), "fmax.s": (0x14, 1),
        "fmin.d": (0x15, 0), "fmax.d": (0x15, 1),
    }
    if op in fp_sgnj:
        f7, f3 = fp_sgnj[op]
        return enc_r(f7, reg_f(args[2]), reg_f(args[1]), f3, reg_f(args[0]), 0x53)

    fp_cmp = {
        "feq.s": (0x50, 2), "flt.s": (0x50, 1), "fle.s": (0x50, 0),
        "feq.d": (0x51, 2), "flt.d": (0x51, 1), "fle.d": (0x51, 0),
    }
    if op in fp_cmp:
        f7, f3 = fp_cmp[op]
        return enc_r(f7, reg_f(args[2]), reg_f(args[1]), f3, reg_i(args[0]), 0x53)

    if op == "fclass.s":
        return enc_r(0x70, 0, reg_f(args[1]), 1, reg_i(args[0]), 0x53)
    if op == "fclass.d":
        return enc_r(0x71, 0, reg_f(args[1]), 1, reg_i(args[0]), 0x53)
    if op == "fmv.x.w":
        return enc_r(0x70, 0, reg_f(args[1]), 0, reg_i(args[0]), 0x53)
    if op == "fmv.w.x":
        return enc_r(0x78, 0, reg_i(args[1]), 0, reg_f(args[0]), 0x53)

    # Conversions
    if op == "fcvt.s.d":
        rm = RM_MAP[args[2].lower()] if len(args) > 2 else 0
        return enc_r(0x20, 1, reg_f(args[1]), rm, reg_f(args[0]), 0x53)
    if op == "fcvt.d.s":
        rm = RM_MAP[args[2].lower()] if len(args) > 2 else 0
        return enc_r(0x21, 0, reg_f(args[1]), rm, reg_f(args[0]), 0x53)

    fcvt_to_i = {
        "fcvt.w.s": (0x60, 0), "fcvt.wu.s": (0x60, 1),
        "fcvt.w.d": (0x61, 0), "fcvt.wu.d": (0x61, 1),
    }
    if op in fcvt_to_i:
        f7, rs2 = fcvt_to_i[op]
        rm = RM_MAP[args[2].lower()] if len(args) > 2 else 0
        return enc_r(f7, rs2, reg_f(args[1]), rm, reg_i(args[0]), 0x53)

    fcvt_from_i = {
        "fcvt.s.w": (0x68, 0), "fcvt.s.wu": (0x68, 1),
        "fcvt.d.w": (0x69, 0), "fcvt.d.wu": (0x69, 1),
    }
    if op in fcvt_from_i:
        f7, rs2 = fcvt_from_i[op]
        rm = RM_MAP[args[2].lower()] if len(args) > 2 else 0
        return enc_r(f7, rs2, reg_i(args[1]), rm, reg_f(args[0]), 0x53)

    raise ValueError(f"Unsupported instruction: {op}")


def write_hex(words: List[int], out_path: Path) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8") as f:
        for w in words:
            f.write(f"{w:08x}\n")


def main() -> int:
    ap = argparse.ArgumentParser(description="Assemble RV32IMFD .S into .hex")
    ap.add_argument("input", type=Path, help="Input .S file")
    ap.add_argument("-o", "--output", type=Path, required=True, help="Output .hex file")
    args = ap.parse_args()
    words = assemble(args.input)
    write_hex(words, args.output)
    print(f"Assembled {args.input} -> {args.output} ({len(words)} words)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
