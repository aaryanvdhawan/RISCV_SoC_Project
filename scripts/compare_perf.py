#!/usr/bin/env python3
"""
scripts/compare_perf.py - Automated Side-by-Side Branch Performance Comparison

Exports any two git refs (default: `main` vs `HEAD`) into temporary directories
using `git archive` (never dirtying the working tree), builds each ref's
Verilator `RISCV_SoC_sim` binary, executes identical pre-assembled `.hex`
workloads (`13_perf_kernels.S`, `10_l2_cache_amat.S`, and optional random
RV32IMFD seeds), and prints a formatted Markdown comparison table of:
  - Per-kernel `Cycles`, `Retired`, `IPC`, `cyc/op` (latency / AMAT), and `Speedup`
  - Full-program `10_l2_cache_amat.S` (`fast`, `rand_bp`) and optional random seeds

Usage:
  python3 scripts/compare_perf.py                    # compares main vs HEAD
  python3 scripts/compare_perf.py main HEAD          # explicit refs
  python3 scripts/compare_perf.py main WORKTREE      # compares main vs current dirty tree
  python3 scripts/compare_perf.py main HEAD --axi-mode rand_bp --random 3
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SCRIPT_DIR.parent

TELEMETRY_ADDR = 0x800F0000
TELEMETRY_WORDS = 36  # 4-word header + 8 kernels * 4 words
PERF_MAGIC = 0x50455246

KERNEL_META: Dict[int, Tuple[str, str]] = {
    1: ("K1: Dep ALU Chain (512)", "cyc/op"),
    2: ("K2: Wide ALU ILP (1024)", "cyc/op"),
    3: ("K3: Mixed INT+FP (512)", "cyc/op"),
    4: ("K4: L1D Ptr-Chase (512)", "cyc/ld"),
    5: ("K5: L2 Stream 8KB (512)", "cyc/ld"),
    6: ("K6: DRAM Stream 24KB (512)", "cyc/ld"),
    7: ("K7: Pred Branch (256)", "cyc/br"),
    8: ("K8: Unpred LFSR Br (256)", "cyc/br"),
}


@dataclass
class KernelSample:
    kernel_id: int
    cycles: int
    instret: int
    ops: int

    @property
    def ipc(self) -> float:
        return (self.instret / self.cycles) if self.cycles > 0 else 0.0

    @property
    def cyc_per_op(self) -> float:
        return (self.cycles / self.ops) if self.ops > 0 else 0.0


@dataclass
class SimRunResult:
    cycles: int
    retired: int
    axi_rd: int
    axi_wr: int
    kernels: Dict[int, KernelSample]


def run_cmd(
    cmd: List[str],
    cwd: Path,
    env: Optional[Dict[str, str]] = None,
    check: bool = True,
) -> subprocess.CompletedProcess:
    proc = subprocess.run(cmd, cwd=str(cwd), env=env, capture_output=True, text=True)
    if check and proc.returncode != 0:
        raise RuntimeError(
            f"Command failed (rc={proc.returncode}): {' '.join(cmd)}\n"
            f"STDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
        )
    return proc


def resolve_git_sha(ref: str) -> str:
    if ref.upper() == "WORKTREE":
        return "WORKTREE"
    p = run_cmd(["git", "rev-parse", "--short", ref], cwd=PROJECT_ROOT)
    return p.stdout.strip()


def inject_dump_mem_if_missing(sim_cpp: Path) -> None:
    """Adds --dump-mem support to an exported older ref's RISCV_SoC_sim.cpp in /tmp."""
    src = sim_cpp.read_text(encoding="utf-8")
    if "--dump-mem" in src:
        return

    anchor_var = '    std::string vcd_path    = "verif/System/RISCV_SoC_sim.vcd";'
    anchor_arg = '        } else if (arg == "--no-axi-check") {'
    anchor_out = '        if (enable_cosim) std::cout << " retired=" << retired_insns;\n        std::cout << "\\n";'

    if anchor_var not in src or anchor_arg not in src or anchor_out not in src:
        return

    src = src.replace(
        anchor_var,
        "    uint32_t    dump_mem_addr  = 0U;\n"
        "    uint32_t    dump_mem_words = 0U;\n"
        + anchor_var,
        1,
    )
    src = src.replace(
        anchor_arg,
        '        } else if (arg == "--dump-mem" && i + 1 < argc) {\n'
        '            std::string spec = argv[++i];\n'
        '            auto colon = spec.find(\':\');\n'
        '            if (colon != std::string::npos) {\n'
        '                dump_mem_addr  = static_cast<uint32_t>(std::stoul(spec.substr(0, colon), nullptr, 0));\n'
        '                dump_mem_words = static_cast<uint32_t>(std::stoul(spec.substr(colon + 1), nullptr, 0));\n'
        '            }\n'
        + anchor_arg,
        1,
    )
    src = src.replace(
        anchor_out,
        anchor_out
        + '\n        if (dump_mem_words > 0U) {\n'
        '            std::cout << "MEM_DUMP " << dv::fmt_hex32(dump_mem_addr) << ":";\n'
        '            for (uint32_t i = 0; i < dump_mem_words; ++i) {\n'
        '                std::cout << " " << dv::fmt_hex32(ram.mem.read_u32(dump_mem_addr + i * 4U));\n'
        '            }\n'
        '            std::cout << "\\n";\n'
        '        }',
        1,
    )
    sim_cpp.write_text(src, encoding="utf-8")


def build_sim_for_ref(ref: str, tmp_root: Path) -> Tuple[str, Path]:
    env = os.environ.copy()
    env.setdefault("CCACHE_DISABLE", "1")

    if ref.upper() == "WORKTREE":
        work_dir = PROJECT_ROOT
        sha = run_cmd(["git", "rev-parse", "--short", "HEAD"], cwd=PROJECT_ROOT).stdout.strip() + "+wt"
    else:
        sha = resolve_git_sha(ref)
        safe_name = re.sub(r"[^A-Za-z0-9_.-]+", "_", ref)
        work_dir = tmp_root / f"ref_{safe_name}_{sha}"
        work_dir.mkdir(parents=True, exist_ok=True)
        tar_proc = subprocess.Popen(
            ["git", "archive", ref],
            cwd=str(PROJECT_ROOT),
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        untar_proc = subprocess.Popen(
            ["tar", "-x", "-C", str(work_dir)],
            stdin=tar_proc.stdout,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        assert tar_proc.stdout is not None
        tar_proc.stdout.close()
        _, untar_err = untar_proc.communicate()
        _, tar_err = tar_proc.communicate()
        if tar_proc.returncode != 0 or untar_proc.returncode != 0:
            raise RuntimeError(
                f"Failed to export git ref '{ref}': {tar_err.decode()} {untar_err.decode()}"
            )
        inject_dump_mem_if_missing(work_dir / "verif" / "System" / "RISCV_SoC_sim.cpp")

    sim_bin = work_dir / "verif" / "System" / "build" / "VRISCV_SoC_Top"
    build_dir = work_dir / "verif" / "System" / "build"
    cpp_src = work_dir / "verif" / "System" / "RISCV_SoC_sim.cpp"
    rtl_f = work_dir / ".vscode" / "rtl.f"
    common_inc = work_dir / "verif" / "common"

    need_build = True
    if ref.upper() == "WORKTREE" and sim_bin.is_file():
        # Reuse up-to-date worktree binary if newer than key sources
        newest = max(
            p.stat().st_mtime
            for p in list((work_dir / "rtl").rglob("*.sv"))
            + [cpp_src, work_dir / "verif" / "System" / "rv32_iss.hpp"]
        )
        if sim_bin.stat().st_mtime >= newest:
            need_build = False

    if need_build:
        build_dir.mkdir(parents=True, exist_ok=True)
        print(f"[build] Compiling RISCV_SoC_sim for {ref} ({sha})...", file=sys.stderr, flush=True)
        cmd = [
            "verilator",
            "--cc",
            "--exe",
            "--build",
            "-j",
            "0",
            "-DBOOT_TO_RAM",
            "-DSIMULATION",
            "--trace",
            "-Wno-fatal",
            "-Wno-TIMESCALEMOD",
            "--top-module",
            "RISCV_SoC_Top",
            "-F",
            str(rtl_f),
            "-CFLAGS",
            f"-std=c++17 -O2 -I{common_inc}",
            str(cpp_src),
            "--Mdir",
            str(build_dir),
        ]
        run_cmd(cmd, cwd=work_dir, env=env)

    return sha, sim_bin


def assemble_hex(src_s: Path, out_hex: Path) -> Path:
    asm_py = PROJECT_ROOT / "tests" / "asm_rv32.py"
    run_cmd([sys.executable, str(asm_py), str(src_s), "-o", str(out_hex)], cwd=PROJECT_ROOT)
    return out_hex


def run_sim_hex(
    sim_bin: Path,
    hex_path: Path,
    axi_mode: str,
    max_cycles: int,
    seed: str,
    cosim: bool = True,
    dump_telemetry: bool = False,
) -> SimRunResult:
    cmd = [
        str(sim_bin),
        "--hex",
        str(hex_path),
        "--axi-mode",
        axi_mode,
        "--max-cycles",
        str(max_cycles),
        "--seed",
        seed,
    ]
    if cosim:
        cmd.append("--cosim")
    if dump_telemetry:
        cmd.extend(["--dump-mem", f"0x{TELEMETRY_ADDR:08X}:{TELEMETRY_WORDS}"])

    proc = run_cmd(cmd, cwd=PROJECT_ROOT)
    out = proc.stdout

    m_cyc = re.search(r"\bcycles=(\d+)", out)
    m_ret = re.search(r"\bretired=(\d+)", out)
    m_rd = re.search(r"\baxi_rd=(\d+)", out)
    m_wr = re.search(r"\baxi_wr=(\d+)", out)
    if not m_cyc:
        raise RuntimeError(f"Unexpected simulator output:\n{out}\n{proc.stderr}")

    kernels: Dict[int, KernelSample] = {}
    m_dump = re.search(r"^MEM_DUMP\s+0x[0-9a-fA-F]+:\s*(.+)$", out, flags=re.M)
    if m_dump:
        words = [int(tok, 16) for tok in m_dump.group(1).strip().split()]
        if len(words) >= 4 and words[0] == PERF_MAGIC:
            num_k = words[1]
            for i in range(num_k):
                off = 4 + i * 4
                if off + 3 < len(words):
                    kid, cyc, ins, ops = words[off : off + 4]
                    kernels[kid] = KernelSample(kid, cyc, ins, ops)

    return SimRunResult(
        cycles=int(m_cyc.group(1)),
        retired=int(m_ret.group(1)) if m_ret else 0,
        axi_rd=int(m_rd.group(1)) if m_rd else 0,
        axi_wr=int(m_wr.group(1)) if m_wr else 0,
        kernels=kernels,
    )


def main() -> int:
    ap = argparse.ArgumentParser(description="Compare RISC-V SoC IPC/AMAT across two git refs")
    ap.add_argument("base_ref", nargs="?", default="main", help="Baseline git ref (default: main)")
    ap.add_argument("target_ref", nargs="?", default="HEAD", help="Target git ref or WORKTREE (default: HEAD)")
    ap.add_argument("--axi-mode", default="fast", choices=["fast", "slow_wr", "rand_bp"],
                    help="AXI4 memory profile for 13_perf_kernels.S (default: fast)")
    ap.add_argument("--max-cycles", type=int, default=200000, help="Simulator watchdog cycle limit")
    ap.add_argument("--seed", default="0x20261203", help="AXI backpressure / random generator seed")
    ap.add_argument("--random", type=int, default=0, metavar="N",
                    help="Also compare N seeded random RV32IMFD programs")
    ap.add_argument("--no-cosim", action="store_true", help="Disable ISS cosim (faster, skips retired count on non-kernel tests)")
    args = ap.parse_args()

    tmp_root = Path(tempfile.mkdtemp(prefix="riscv_compare_perf_"))
    try:
        hex_dir = tmp_root / "hex"
        hex_dir.mkdir(parents=True, exist_ok=True)

        # Assemble identical .hex binaries from the current repo
        perf_hex = assemble_hex(PROJECT_ROOT / "tests" / "isa" / "13_perf_kernels.S", hex_dir / "13_perf_kernels.hex")
        amat_hex = assemble_hex(PROJECT_ROOT / "tests" / "isa" / "10_l2_cache_amat.S", hex_dir / "10_l2_cache_amat.hex")

        rand_hexes: List[Tuple[str, Path]] = []
        if args.random > 0:
            gen_py = PROJECT_ROOT / "tests" / "gen_random_rv32.py"
            base_seed = int(args.seed, 0)
            for idx in range(args.random):
                rseed = (base_seed + idx * 0x10001) & 0xFFFFFFFF
                out_s = hex_dir / f"rand_{idx:02d}.S"
                out_h = hex_dir / f"rand_{idx:02d}.hex"
                run_cmd([sys.executable, str(gen_py), "--seed", hex(rseed), "--insns", "5200", "-o", str(out_s)], cwd=PROJECT_ROOT)
                assemble_hex(out_s, out_h)
                rand_hexes.append((f"rand_0x{rseed:08x}", out_h))

        base_sha, base_bin = build_sim_for_ref(args.base_ref, tmp_root)
        tgt_sha, tgt_bin = build_sim_for_ref(args.target_ref, tmp_root)

        use_cosim = not args.no_cosim
        print(f"[run] Running 13_perf_kernels.S [{args.axi_mode}]...", file=sys.stderr, flush=True)
        b_perf = run_sim_hex(base_bin, perf_hex, args.axi_mode, args.max_cycles, args.seed, cosim=use_cosim, dump_telemetry=True)
        t_perf = run_sim_hex(tgt_bin, perf_hex, args.axi_mode, args.max_cycles, args.seed, cosim=use_cosim, dump_telemetry=True)

        print(f"[run] Running 10_l2_cache_amat.S [fast, rand_bp]...", file=sys.stderr, flush=True)
        b_amat_fast = run_sim_hex(base_bin, amat_hex, "fast", args.max_cycles, args.seed, cosim=use_cosim)
        t_amat_fast = run_sim_hex(tgt_bin, amat_hex, "fast", args.max_cycles, args.seed, cosim=use_cosim)
        b_amat_rbp = run_sim_hex(base_bin, amat_hex, "rand_bp", args.max_cycles, args.seed, cosim=use_cosim)
        t_amat_rbp = run_sim_hex(tgt_bin, amat_hex, "rand_bp", args.max_cycles, args.seed, cosim=use_cosim)

        b_label = f"{args.base_ref} ({base_sha})"
        t_label = f"{args.target_ref} ({tgt_sha})"

        print(f"\n### Pure-Kernel Microbenchmark Comparison (`13_perf_kernels.S`, AXI=`{args.axi_mode}`)")
        print(f"**Baseline:** `{b_label}`  vs.  **Target:** `{t_label}`\n")
        print("| Kernel | Base Cyc | Base IPC | Base cyc/op | Tgt Cyc | Tgt IPC | Tgt cyc/op | Speedup |")
        print("| :--- | ---: | ---: | ---: | ---: | ---: | ---: | :---: |")
        for kid in sorted(KERNEL_META):
            kname, _ = KERNEL_META[kid]
            bk = b_perf.kernels.get(kid)
            tk = t_perf.kernels.get(kid)
            if bk and tk:
                spd = (bk.cycles / tk.cycles) if tk.cycles > 0 else 0.0
                print(
                    f"| {kname} | {bk.cycles:,} | {bk.ipc:.3f} | {bk.cyc_per_op:.2f} "
                    f"| {tk.cycles:,} | {tk.ipc:.3f} | {tk.cyc_per_op:.2f} | **{spd:.2f}×** |"
                )
            elif tk:
                print(
                    f"| {kname} | — | — | — | {tk.cycles:,} | {tk.ipc:.3f} | {tk.cyc_per_op:.2f} | — |"
                )

        # Print estimated mispredict penalty delta (K8 - K7) / ~128 mispredicts
        if 7 in b_perf.kernels and 8 in b_perf.kernels and 7 in t_perf.kernels and 8 in t_perf.kernels:
            b_pen = b_perf.kernels[8].cycles - b_perf.kernels[7].cycles
            t_pen = t_perf.kernels[8].cycles - t_perf.kernels[7].cycles
            print(
                f"\n*Branch Mispredict Delta (`K8 - K7` over 256 LFSR branches, ~128 mispredicts):* "
                f"Base `{b_pen:+,}`c (~`{b_pen / 128.0:.1f}`c/mispred) vs. Target `{t_pen:+,}`c (~`{t_pen / 128.0:.1f}`c/mispred)\n"
            )

        print("### Full-Program Comparison (`10_l2_cache_amat.S`" + (" + Random RV32IMFD" if rand_hexes else "") + ")\n")
        print("| Workload | AXI Mode | Base Cyc | Base IPC | Tgt Cyc | Tgt IPC | Speedup |")
        print("| :--- | :---: | ---: | ---: | ---: | ---: | :---: |")

        def _row(wname: str, mode: str, b: SimRunResult, t: SimRunResult) -> None:
            b_ipc = f"{b.retired / b.cycles:.3f}" if b.retired else "—"
            t_ipc = f"{t.retired / t.cycles:.3f}" if t.retired else "—"
            spd = (b.cycles / t.cycles) if t.cycles > 0 else 0.0
            print(f"| `{wname}` | `{mode}` | {b.cycles:,} | {b_ipc} | {t.cycles:,} | {t_ipc} | **{spd:.2f}×** |")

        _row("13_perf_kernels.S (total)", args.axi_mode, b_perf, t_perf)
        _row("10_l2_cache_amat.S", "fast", b_amat_fast, t_amat_fast)
        _row("10_l2_cache_amat.S", "rand_bp", b_amat_rbp, t_amat_rbp)

        if rand_hexes:
            b_tot_c = t_tot_c = b_tot_r = t_tot_r = 0
            for rname, rhex in rand_hexes:
                br = run_sim_hex(base_bin, rhex, "fast", args.max_cycles, args.seed, cosim=use_cosim)
                tr = run_sim_hex(tgt_bin, rhex, "fast", args.max_cycles, args.seed, cosim=use_cosim)
                b_tot_c += br.cycles
                t_tot_c += tr.cycles
                b_tot_r += br.retired
                t_tot_r += tr.retired
            b_avg = SimRunResult(b_tot_c // len(rand_hexes), b_tot_r // len(rand_hexes), 0, 0, {})
            t_avg = SimRunResult(t_tot_c // len(rand_hexes), t_tot_r // len(rand_hexes), 0, 0, {})
            _row(f"rand_rv32imfd ({len(rand_hexes)}-seed avg)", "fast", b_avg, t_avg)

        return 0
    finally:
        shutil.rmtree(tmp_root, ignore_errors=True)


if __name__ == "__main__":
    sys.exit(main())
