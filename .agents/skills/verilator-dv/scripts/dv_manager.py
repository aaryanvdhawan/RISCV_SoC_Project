#!/usr/bin/env python3
"""
dv_manager.py - Black-Box Design Verification (DV) & Verilator Manager

Provides a strict guardrail between the DV Engineer agent and RTL source files:
1. Reads ONLY from `docs/rtl_docs_db/<Category>/<ModuleName>.json` to display
   module specifications and C++ Verilator port mappings.
2. Organizes all verification assets using the Hybrid Stage -> Module hierarchy:
   `verif/<Category>/<ModuleName>/`
     ├── <ModuleName>_tb.cpp         (Tracked: Layered C++ Verilator testbench: Gen/Drv/Mon/Chk)
     ├── <ModuleName>.trace          (Tracked: Cycle-by-cycle I/O & Sequence ID trace file)
     ├── <ModuleName>_dv_report.md   (Tracked: Black-box verification report & coverage summary)
     └── build/                      (Git-ignored: Verilator C++ build objects, binary, sim.log, .vcd)
3. Resolves RTL source files and submodule dependencies internally from the
   documentation database without exposing RTL logic to the agent.
4. Automatically generates a flattened SystemVerilog wrapper in `build/` when a
   module has `axi4_if` interface ports, allowing Verilator C++ testbenches to
   drive all documented signals directly.
5. Compiles and executes the C++ Verilator simulation while redacting any raw
   `.sv` source code snippets from Verilator diagnostic output.
"""

import argparse
import concurrent.futures
import datetime
import glob
import json
import os
import random
import re
import secrets
import shutil
import subprocess
import sys
import time
from pathlib import Path


def find_project_root() -> Path:
    """Dynamically locate the repository root containing `rtl/` and `docs/`."""
    script_path = Path(__file__).resolve()
    cwd = Path.cwd().resolve()
    candidates = [cwd, *script_path.parents, *cwd.parents]
    for base in [cwd, *script_path.parents]:
        for sub in (base, *([p for p in base.iterdir() if p.is_dir() and not p.name.startswith(".")] if base.exists() else [])):
            if sub not in candidates:
                candidates.append(sub)
    for candidate in candidates:
        if (candidate / "rtl").is_dir() or (candidate / "docs" / "rtl_docs_db").is_dir():
            return candidate
    return script_path.parents[3]


PROJECT_ROOT = find_project_root()
SCRIPTS_DIR = PROJECT_ROOT / "scripts"
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from batch_ui import (  # noqa: E402
    BatchConfig,
    BatchJob,
    BatchRunner,
    DEFAULT_JOBS,
    add_batch_args,
    fmt_duration,
    fmt_mem,
    print_failure_report,
    rel_path_str,
    tail_log_lines,
)

DOCS_DB_DIR = PROJECT_ROOT / "docs" / "rtl_docs_db"
PDF_DOC_PATH = PROJECT_ROOT / "docs" / "RTL_Documentation.pdf"
VERIF_ROOT = PROJECT_ROOT / "verif"
VERIF_COMMON_DIR = VERIF_ROOT / "common"
COVERAGE_DB_PATH = VERIF_ROOT / "coverage_db.json"
VERIF_README_PATH = VERIF_ROOT / "README.md"


def ensure_repo_env() -> None:
    """Auto-load repo env.sh via scripts/flow_utils.setup_environment when available."""
    scripts_dir = PROJECT_ROOT / "scripts"
    if (scripts_dir / "flow_utils.py").is_file():
        if str(scripts_dir) not in sys.path:
            sys.path.insert(0, str(scripts_dir))
        from flow_utils import setup_environment
        setup_environment(PROJECT_ROOT)


def load_all_docs() -> dict[str, dict]:
    """Load all module documentation JSON records indexed by module_name."""
    docs = {}
    for path_str in sorted(glob.glob(str(DOCS_DB_DIR / "**" / "*.json"), recursive=True)):
        p = Path(path_str)
        try:
            data = json.loads(p.read_text(encoding="utf-8"))
            mod_name = data.get("module_name", p.stem)
            data["_json_path"] = str(p.relative_to(PROJECT_ROOT))
            docs[mod_name] = data
        except Exception as exc:
            print(f"[WARN] Failed to parse {p}: {exc}", file=sys.stderr)
    return docs


def get_module_verif_dir(doc: dict) -> Path:
    """Return `verif/<Category>/<ModuleName>`."""
    cat = doc.get("category", "Other")
    mname = doc["module_name"]
    return VERIF_ROOT / cat / mname


def eval_width_bits(width_str: str, params: list[dict], custom_types: list[dict]) -> int:
    """Estimate bit width of a port from its documented width string and parameters."""
    w = width_str.strip()
    if not w or w == "1":
        return 1
    if w == "bus":
        return 0

    for ct in custom_types:
        if ct.get("name") == w:
            defn = ct.get("definition", "")
            bits = 0
            for m in re.finditer(r"logic\s*(?:\[(\d+):(\d+)\])?", defn):
                if m.group(1) is not None and m.group(2) is not None:
                    bits += abs(int(m.group(1)) - int(m.group(2))) + 1
                else:
                    bits += 1
            return bits if bits > 0 else 70

    param_map = {}
    for p in params:
        val = str(p.get("default", "")).strip()
        if val.isdigit():
            param_map[p["name"]] = int(val)

    m = re.match(r"^\[(.+):(.+)\]$", w)
    if m:
        msb_expr, lsb_expr = m.group(1).strip(), m.group(2).strip()
        for k, v in param_map.items():
            msb_expr = re.sub(rf"\b{re.escape(k)}\b", str(v), msb_expr)
            lsb_expr = re.sub(rf"\b{re.escape(k)}\b", str(v), lsb_expr)
        try:
            msb = int(eval(msb_expr, {"__builtins__": {}}, {}))
            lsb = int(eval(lsb_expr, {"__builtins__": {}}, {}))
            return abs(msb - lsb) + 1
        except Exception:
            return 32

    if w.isdigit():
        return int(w)
    return 32


def cpp_type_for_bits(bits: int) -> str:
    """Return the Verilator C++ port storage type for a given bit width."""
    if bits <= 8:
        return f"CData (uint8_t, {bits}-bit)"
    elif bits <= 16:
        return f"SData (uint16_t, {bits}-bit)"
    elif bits <= 32:
        return f"IData (uint32_t, 32-bit)" if bits == 32 else f"IData (uint32_t, {bits}-bit)"
    elif bits <= 64:
        return f"QData (uint64_t, {bits}-bit)"
    else:
        words = (bits + 31) // 32
        return f"VlWide<{words}> ({bits}-bit packed array of {words}x uint32_t)"


def raw_cpp_type(bits: int) -> str:
    if bits <= 8:
        return "uint8_t"
    elif bits <= 16:
        return "uint16_t"
    elif bits <= 32:
        return "uint32_t"
    elif bits <= 64:
        return "uint64_t"
    else:
        words = (bits + 31) // 32
        return f"VlWide<{words}>"


AXI4_MASTER_OUTPUTS = [
    ("araddr", "[ADDR_WIDTH-1:0]", 32, "Read Address byte address"),
    ("arlen", "[7:0]", 8, "Read burst length (beats = arlen + 1)"),
    ("arsize", "[2:0]", 3, "Read burst beat size (3'b010=4B, 3'b011=8B)"),
    ("arburst", "[1:0]", 2, "Read burst type (2'b01=INCR)"),
    ("arvalid", "1", 1, "Read Address valid"),
    ("rready", "1", 1, "Read Data ready"),
    ("awaddr", "[ADDR_WIDTH-1:0]", 32, "Write Address byte address"),
    ("awlen", "[7:0]", 8, "Write burst length (beats = awlen + 1)"),
    ("awsize", "[2:0]", 3, "Write burst beat size"),
    ("awburst", "[1:0]", 2, "Write burst type (2'b01=INCR)"),
    ("awvalid", "1", 1, "Write Address valid"),
    ("wdata", "[DATA_WIDTH-1:0]", 32, "Write Data bus"),
    ("wstrb", "[3:0]", 4, "Write byte-lane strobe"),
    ("wlast", "1", 1, "Write burst last beat"),
    ("wvalid", "1", 1, "Write Data valid"),
    ("bready", "1", 1, "Write Response ready"),
]

AXI4_SLAVE_OUTPUTS = [
    ("arready", "1", 1, "Read Address ready"),
    ("rdata", "[DATA_WIDTH-1:0]", 32, "Read Data bus"),
    ("rresp", "[1:0]", 2, "Read response (2'b00=OKAY)"),
    ("rlast", "1", 1, "Read burst last beat"),
    ("rvalid", "1", 1, "Read Data valid"),
    ("awready", "1", 1, "Write Address ready"),
    ("wready", "1", 1, "Write Data ready"),
    ("bresp", "[1:0]", 2, "Write response (2'b00=OKAY)"),
    ("bvalid", "1", 1, "Write Response valid"),
]


def expand_effective_ports(mod_doc: dict) -> tuple[list[dict], bool]:
    """
    Return the effective top-level ports exposed to C++ in Verilator.
    If the module has `axi4_if` interface ports, `dv_manager.py` automatically
    wraps the module so each interface port `<ifname>` is flattened to
    `<ifname>_<channel>` standard logic ports.
    """
    params = mod_doc.get("parameters", [])
    custom_types = mod_doc.get("custom_types", [])
    effective_ports = []
    needs_wrapper = False

    for pt in mod_doc.get("ports", []):
        direction = pt.get("direction", "")
        ptype = pt.get("type", "")
        pname = pt.get("name", "")
        pwidth = pt.get("width", "1")
        pdesc = pt.get("description", "")

        if direction == "interface" or "axi4_if" in ptype:
            needs_wrapper = True
            is_master_modport = "master" in ptype
            for ch_name, ch_w_str, ch_bits, ch_desc in AXI4_MASTER_OUTPUTS:
                ch_dir = "output" if is_master_modport else "input"
                effective_ports.append({
                    "name": f"{pname}_{ch_name}",
                    "direction": ch_dir,
                    "bits": ch_bits,
                    "width": ch_w_str.replace("[ADDR_WIDTH-1:0]", "[31:0]").replace("[DATA_WIDTH-1:0]", "[31:0]"),
                    "cpp_type": cpp_type_for_bits(ch_bits),
                    "description": f"[Flattened {pname} ({ptype})] {ch_desc}",
                    "_if_port": pname,
                    "_if_sig": ch_name,
                })
            for ch_name, ch_w_str, ch_bits, ch_desc in AXI4_SLAVE_OUTPUTS:
                ch_dir = "input" if is_master_modport else "output"
                effective_ports.append({
                    "name": f"{pname}_{ch_name}",
                    "direction": ch_dir,
                    "bits": ch_bits,
                    "width": ch_w_str.replace("[ADDR_WIDTH-1:0]", "[31:0]").replace("[DATA_WIDTH-1:0]", "[31:0]"),
                    "cpp_type": cpp_type_for_bits(ch_bits),
                    "description": f"[Flattened {pname} ({ptype})] {ch_desc}",
                    "_if_port": pname,
                    "_if_sig": ch_name,
                })
        else:
            bits = eval_width_bits(pwidth if pwidth != ptype else ptype, params, custom_types)
            effective_ports.append({
                "name": pname,
                "direction": direction,
                "bits": bits,
                "width": pwidth,
                "cpp_type": cpp_type_for_bits(bits),
                "description": pdesc,
            })

    return effective_ports, needs_wrapper


def generate_sv_wrapper(mod_doc: dict, wrap_path: Path) -> str:
    """
    Generate an internal SystemVerilog wrapper that flattens `axi4_if` interface
    ports into standard logic ports so Verilator can compile it as top-level.
    """
    mod_name = mod_doc["module_name"]
    wrap_mod_name = f"{mod_name}_dv_top"

    effective_ports, _ = expand_effective_ports(mod_doc)
    port_decls = []
    for ep in effective_ports:
        w = ep["width"]
        w_decl = "" if w == "1" else f" {w}"
        port_decls.append(f"    {ep['direction']} logic{w_decl} {ep['name']}")

    if_ports = [
        pt for pt in mod_doc.get("ports", [])
        if pt.get("direction") == "interface" or "axi4_if" in pt.get("type", "")
    ]

    params = [
        p for p in mod_doc.get("parameters", [])
        if p.get("kind", "parameter") == "parameter" and p.get("default", "") != ""
    ]
    param_header = ""
    if params:
        p_decls = [f"    parameter {p.get('type', 'int')} {p['name']} = {p['default']}" for p in params]
        param_header = " #(\n" + ",\n".join(p_decls) + "\n)"

    lines = [
        f"// Auto-generated by dv_manager.py for Verilator black-box DV of {mod_name}",
        "`timescale 1ns / 1ps",
        f"module {wrap_mod_name}{param_header} (",
        ",\n".join(port_decls),
        ");",
        "",
    ]

    for pt in if_ports:
        ifname = pt["name"]
        lines.append(f"    axi4_if #(.ADDR_WIDTH(32), .DATA_WIDTH(32)) {ifname}_inst();")

    lines.append("")
    for ep in effective_ports:
        if "_if_port" in ep:
            ifname = ep["_if_port"]
            sig = ep["_if_sig"]
            if ep["direction"] == "input":
                lines.append(f"    assign {ifname}_inst.{sig} = {ep['name']};")
            else:
                lines.append(f"    assign {ep['name']} = {ifname}_inst.{sig};")

    lines.append("")
    conn_list = []
    for pt in mod_doc.get("ports", []):
        pname = pt["name"]
        if pt.get("direction") == "interface" or "axi4_if" in pt.get("type", ""):
            conn_list.append(f"        .{pname}({pname}_inst)")
        else:
            conn_list.append(f"        .{pname}({pname})")

    if params:
        p_conns = ", ".join(f".{p['name']}({p['name']})" for p in params)
        lines.append(f"    {mod_name} #({p_conns}) dut_inst (")
    else:
        lines.append(f"    {mod_name} dut_inst (")
    lines.append(",\n".join(conn_list))
    lines.append("    );")
    lines.append("endmodule")
    lines.append("")

    wrap_path.write_text("\n".join(lines), encoding="utf-8")
    return wrap_mod_name


def resolve_sv_sources(mod_name: str, all_docs: dict[str, dict]) -> list[Path]:
    """
    Resolve all required SystemVerilog source files for `mod_name` and its
    transitive submodules using ONLY the documentation database metadata.
    """
    visited_mods = set()
    ordered_files = []
    seen_files = set()

    # Prepend SystemVerilog package files (e.g., rtl/**/*_pkg.sv) so package imports resolve
    rtl_dir = PROJECT_ROOT / "rtl"
    if rtl_dir.is_dir():
        for pkg_path in sorted(rtl_dir.rglob("*_pkg.sv")):
            if pkg_path not in seen_files and pkg_path.exists():
                seen_files.add(pkg_path)
                ordered_files.append(pkg_path)

    def dfs(mname: str):
        if mname in visited_mods:
            return
        visited_mods.add(mname)
        doc = all_docs.get(mname)
        if not doc:
            return

        for pt in doc.get("ports", []):
            if "axi4_if" in pt.get("type", ""):
                dfs("axi4_if")

        for sub in doc.get("hierarchy", {}).get("submodules", []):
            sub_type = sub.get("module_type")
            if sub_type:
                dfs(sub_type)

        rel_src = doc.get("source_file")
        if rel_src:
            full_path = PROJECT_ROOT / rel_src
            if full_path not in seen_files and full_path.exists():
                seen_files.add(full_path)
                ordered_files.append(full_path)

    dfs(mod_name)
    return ordered_files


def redact_rtl_snippets(output: str) -> str:
    """
    Guardrail filter: strip any quoted RTL source lines from Verilator warnings
    or errors referencing `rtl/*.sv` so internal RTL implementation logic is
    never leaked to the black-box DV engineer.
    """
    sanitized_lines = []
    skip_quoted_block = False

    for line in output.splitlines():
        if re.search(r"rtl/[^\s:]+\.sv:\d+", line):
            cleaned = re.sub(r"([^\s:]*rtl/[^\s:]+\.sv):\d+(:\d+)?", r"[RTL_SOURCE_REDACTED]", line)
            sanitized_lines.append(cleaned)
            skip_quoted_block = True
            continue

        if skip_quoted_block:
            if re.match(r"^\s*(\d+\s*\||\|)", line):
                continue
            else:
                skip_quoted_block = False

        sanitized_lines.append(line)

    return "\n".join(sanitized_lines)


def cmd_list(args):
    all_docs = load_all_docs()
    if not all_docs:
        print("No module documentation found in docs/rtl_docs_db/.")
        sys.exit(1)

    print(f"{'Stage / Category':<16} | {'Module Name':<22} | {'Kind':<9} | {'C++ Testbench Path (verif/<Stage>/<Module>/)'}")
    print("-" * 100)
    by_cat = sorted(all_docs.values(), key=lambda d: (d.get("category", ""), d.get("module_name", "")))
    for d in by_cat:
        mname = d["module_name"]
        cat = d.get("category", "Other")
        kind = d.get("unit_kind", "module")
        mod_dir = get_module_verif_dir(d)
        tb_file = mod_dir / f"{mname}_tb.cpp"
        status = f"FOUND ({tb_file.relative_to(PROJECT_ROOT)})" if tb_file.exists() else f"MISSING (expected: {tb_file.relative_to(PROJECT_ROOT)})"
        print(f"{cat:<16} | {mname:<22} | {kind:<9} | {status}")


def cmd_spec(args):
    all_docs = load_all_docs()
    mod_name = args.module
    if mod_name not in all_docs:
        print(f"[ERROR] Module '{mod_name}' not found in documentation database.", file=sys.stderr)
        print(f"Available modules: {', '.join(sorted(all_docs.keys()))}", file=sys.stderr)
        sys.exit(1)

    doc = all_docs[mod_name]
    mod_dir = get_module_verif_dir(doc)
    effective_ports, needs_wrapper = expand_effective_ports(doc)

    print("=" * 80)
    print(f"BLACK-BOX DV SPECIFICATION: {mod_name} (Stage/Category: {doc.get('category', 'Unknown')})")
    print(f"Documentation Source: {doc['_json_path']} & docs/RTL_Documentation.pdf")
    print(f"Target Verif Folder:  {mod_dir.relative_to(PROJECT_ROOT)}/")
    print("=" * 80)
    print(f"\n## 1. Architectural Overview\n{doc.get('overview', 'N/A')}\n")

    params = doc.get("parameters", [])
    if params:
        print("## 2. Documented Parameters & Localparams")
        for p in params:
            print(f"  - {p['name']} ({p.get('kind', 'param')}) = {p.get('default', '?')}: {p.get('description', '')}")
        print()

    ctypes = doc.get("custom_types", [])
    if ctypes:
        print("## 3. Custom Types & Encodings")
        for ct in ctypes:
            print(f"  - {ct['name']} ({ct.get('kind', 'type')}): `{ct.get('definition', '')}`")
            print(f"    {ct.get('description', '')}")
        print()

    print("## 4. Verilator C++ Top-Level Port Mapping (`dut-><port_name>`)")
    if needs_wrapper:
        print("  [NOTE] This module uses `axi4_if` SystemVerilog interfaces. `dv_manager.py`")
        print("         automatically wraps this module during compilation so all interface")
        print("         channels are exposed as standard C++ ports on `dut` as listed below:\n")
    for ep in effective_ports:
        print(f"  - dut->{ep['name']:<24} | {ep['direction'].upper():<6} | {ep['cpp_type']}")
        print(f"      Spec: {ep['description']}")
    print()

    fsms = doc.get("state_machines", [])
    if fsms:
        print("## 5. Documented State Machines (FSMs)")
        for fsm in fsms:
            print(f"  ### {fsm.get('name', 'FSM')}: `{fsm.get('state_enum', '')}`")
            print(f"  Summary: {fsm.get('summary', '')}")
            for st in fsm.get("states", []):
                print(f"    * State `{st['name']}` (encoding {st.get('encoding', '?')}):")
                print(f"      - Behavior:    {st.get('behavior', '')}")
                print(f"      - Transitions: {st.get('transitions', '')}")
        print()

    datapath = doc.get("datapath_and_logic", [])
    if datapath:
        print("## 6. Documented Datapath & Functional Rules")
        for dp in datapath:
            print(f"  - [{dp.get('section', 'Logic')}]: {dp.get('description', '')}")
        print()


def cmd_scaffold(args):
    all_docs = load_all_docs()
    mod_name = args.module
    if mod_name not in all_docs:
        print(f"[ERROR] Module '{mod_name}' not found in documentation database.", file=sys.stderr)
        sys.exit(1)

    doc = all_docs[mod_name]
    mod_dir = get_module_verif_dir(doc)
    mod_dir.mkdir(parents=True, exist_ok=True)
    VERIF_COMMON_DIR.mkdir(parents=True, exist_ok=True)

    effective_ports, _ = expand_effective_ports(doc)
    out_path = Path(args.output) if args.output else (mod_dir / f"{mod_name}_tb.cpp")
    if out_path.exists() and not args.force:
        print(f"[ERROR] {out_path} already exists. Pass --force to overwrite.", file=sys.stderr)
        sys.exit(1)

    port_comments = []
    tx_in_fields = []
    tx_out_fields = []
    init_lines = []

    for p in effective_ports:
        port_comments.append(f"//   dut->{p['name']:<22} [{p['direction'].upper():<6}] {p['cpp_type']} - {p['description']}")
        ctype = raw_cpp_type(p["bits"])
        if p["direction"] == "input":
            if p["name"] not in ("clk", "reset"):
                tx_in_fields.append(f"    {ctype} {p['name']}{{}};")
            if p["bits"] > 64:
                words = (p["bits"] + 31) // 32
                for w in range(words):
                    init_lines.append(f"        dut->{p['name']}[{w}] = 0;")
            else:
                init_lines.append(f"        dut->{p['name']} = 0;")
        elif p["direction"] == "output":
            tx_out_fields.append(f"    {ctype} {p['name']}{{}};")

    template = f"""// ============================================================================
// Layered Black-Box Verilator C++ Testbench for: {mod_name} ({doc.get('category')})
// Location: verif/{doc.get('category')}/{mod_name}/{mod_name}_tb.cpp
// Generated strictly from RTL Documentation (docs/rtl_docs_db/{doc.get('category')}/{mod_name}.json)
//
// Shared verif/common/ headers:
//   - dv_harness.hpp   : CLI (--seed, --len, --trace, --trace-file), SimContext, summary
//   - trace_logger.hpp : Cycle-collapsed aligned .trace logger
//   - dv_monitor.hpp   : Passive GenericHandshakeMonitor / SingleCycleMonitor (const VDut*)
//   - dv_rand.hpp      : DvRng, WeightedPicker, NegPolicy (GIGO), corner pools
//   - (Optional) fp_types.hpp / fp_golden.hpp / axi4_dv.hpp
// ============================================================================
// Documented C++ Port Map:
{chr(10).join(port_comments)}
// ============================================================================

#include "V{mod_name}_dv.h"
#include "dv_coverage.hpp"
#include "dv_harness.hpp"
#include "dv_monitor.hpp"
#include "dv_rand.hpp"
#include "trace_logger.hpp"

#include <cstdint>
#include <iostream>
#include <map>
#include <queue>
#include <sstream>
#include <string>

struct {mod_name}_InTx {{
    uint64_t      seq_id      = 0;
    uint64_t      start_cycle = 0;
    dv::NegPolicy neg_policy  = dv::NegPolicy::NORMAL;
    std::string   desc;
{chr(10).join(tx_in_fields)}
}};

struct {mod_name}_OutTx {{
    uint64_t seq_id         = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0;
{chr(10).join(tx_out_fields)}
}};

// 1. GENERATOR: Directed + Corner Tables + Weighted Constrained-Random Bank
class {mod_name}_Generator {{
public:
    std::queue<{mod_name}_InTx> tx_queue;

    void generate(uint32_t seed, uint64_t len_override = 0) {{
        dv::DvRng rng(seed);
        uint64_t rand_len = rng.pick_test_length(100, 250, len_override);
        (void)rand_len;
        // TODO: Push directed vectors, corner tables, and weighted random/negative
        //       {mod_name}_InTx items into tx_queue.
    }}

    bool has_next() const {{ return !tx_queue.empty(); }}
    {mod_name}_InTx next() {{
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }}
}};

// 2. CHECKER / SCOREBOARD (Independent Golden Reference Model from Spec)
class {mod_name}_Checker {{
public:
    std::map<uint64_t, {mod_name}_InTx> pending_in;
    int total_checked = 0;
    int pass_count    = 0;
    int fail_count    = 0;

    void write_input(const {mod_name}_InTx& in_tx) {{ pending_in[in_tx.seq_id] = in_tx; }}
    void on_reset() {{ pending_in.clear(); }}

    std::string check_handshake(const {mod_name}_InTx&, const {mod_name}_OutTx&, bool, uint64_t) {{
        return "";
    }}

    std::string write_output(const {mod_name}_OutTx& out_tx) {{
        auto it = pending_in.find(out_tx.seq_id);
        if (it == pending_in.end()) {{
            fail_count++;
            std::cerr << "[CHECKER-ERROR] Unexpected output for unrecorded seq_id=" << out_tx.seq_id << "\\n";
            return "FAIL [Unknown SeqID]";
        }}
        const auto in_tx = it->second;
        pending_in.erase(it);
        total_checked++;
        (void)in_tx;
        // TODO: Compute golden reference from in_tx (handling DOC_ERROR / PURE_GIGO per policy)
        bool ok = true;
        if (ok) {{ pass_count++; return "PASS"; }}
        fail_count++;
        return "FAIL";
    }}
}};

// 3. PASSIVE PIN ADAPTER (Strictly const V{mod_name}_dv* ONLY)
// Use dv::GenericHandshakeMonitor (multi-cycle) or dv::SingleCycleMonitor (1-cycle).
struct {mod_name}_PinAdapter {{
    static bool is_reset(const V{mod_name}_dv* d)      {{ (void)d; return false; /* TODO: d->reset != 0 */ }}
    static bool is_req_active(const V{mod_name}_dv* d) {{ (void)d; return false; /* TODO: d->start != 0 */ }}
    static bool is_complete(const V{mod_name}_dv* d)   {{ (void)d; return false; /* TODO: d->valid != 0 */ }}
    static {mod_name}_InTx  sample_in(const V{mod_name}_dv* d)  {{ (void)d; return {mod_name}_InTx{{}}; }}
    static {mod_name}_OutTx sample_out(const V{mod_name}_dv* d) {{ (void)d; return {mod_name}_OutTx{{}}; }}
    static bool inputs_equal(const {mod_name}_InTx&, const {mod_name}_InTx&) {{ return true; }}
}};

using {mod_name}_Monitor = dv::GenericHandshakeMonitor<
    V{mod_name}_dv, {mod_name}_InTx, {mod_name}_OutTx, {mod_name}_PinAdapter>;

int main(int argc, char** argv) {{
    auto opt = dv::parse_dv_cli(argc, argv, "../{mod_name}.trace");
    dv::SimContext<V{mod_name}_dv> sim(opt.vcd_trace, "{mod_name}_waveform.vcd");

    {mod_name}_Generator gen;
    gen.generate(opt.seed, opt.len);
    {mod_name}_Monitor   mon(sim.dut.get());
    {mod_name}_Checker   chk;
    dv::CycleTraceLogger log;

    const std::string hdr = "   Cycle    |  SeqID   | Event & Verdict";
    const std::string sep = "------------+----------+-------------------------";
    if (!log.open(opt.trace_file_path, "{mod_name}", opt.seed, hdr, sep, 60)) return 1;

    (void)mon;
    // TODO: Drive reset + main stimulus loop using sim.eval(), mon.sample_input/output(),
    //       log.log_row(...), mon.on_cycle_end(), and sim.tick().

    log.log_footer(opt.seed, sim.cycle, chk.total_checked, chk.pass_count, chk.fail_count);
    // TODO: Record functional coverage bins via dv::CoverageCollector and call write_json(opt.cov_out_path, ...).
    dv::print_dv_summary("{mod_name}", opt.seed, sim.cycle, chk.total_checked,
                         chk.pass_count, chk.fail_count,
                         "verif/{doc.get('category')}/{mod_name}/{mod_name}.trace");
    return (chk.fail_count == 0 && chk.total_checked > 0) ? 0 : 1;
}}
"""
    out_path.write_text(template, encoding="utf-8")
    rel_out = out_path.relative_to(PROJECT_ROOT) if out_path.is_relative_to(PROJECT_ROOT) else out_path
    print(f"[OK] Scaffolded layered C++ testbench at: {rel_out}")


def generate_seeds(num_seeds: int, user_seed: str | None) -> tuple[list[int], int | None]:
    """
    Generate a list of `num_seeds` distinct non-zero 32-bit seeds.
    - When `num_seeds == 1`: returns `[parsed_seed]` or `[random_seed]`.
    - When `num_seeds > 1` and `user_seed` is provided: treats `user_seed` as a
      reproducible master seed (always including it first) and derives the rest
      deterministically.
    """
    if num_seeds < 1:
        print("[ERROR] --num-seeds must be >= 1.", file=sys.stderr)
        sys.exit(1)

    if user_seed is not None:
        try:
            base_seed = int(str(user_seed), 0) & 0xFFFFFFFF
        except ValueError:
            print(f"[ERROR] Invalid --seed value '{user_seed}'. Use decimal or 0x hex.", file=sys.stderr)
            sys.exit(1)
        if num_seeds == 1:
            return [base_seed], None
        rng = random.Random(base_seed)
        seeds = [base_seed if base_seed != 0 else 1]
        seen = set(seeds)
        while len(seeds) < num_seeds:
            cand = rng.getrandbits(32) or 1
            if cand not in seen:
                seen.add(cand)
                seeds.append(cand)
        return seeds, base_seed

    seeds = []
    seen = set()
    while len(seeds) < num_seeds:
        cand = secrets.randbits(32) or 1
        if cand not in seen:
            seen.add(cand)
            seeds.append(cand)
    return seeds, None


def parse_sim_metrics(stdout_text: str) -> dict:
    """Opportunistically extract summary metrics from a testbench stdout log."""
    metrics: dict[str, int | None] = {
        "sequences": None,
        "passed": None,
        "failed": None,
        "cycles": None,
    }
    patterns = {
        "sequences": r"(?:Sequences Verified|Instructions Verified|Seq Verified)\s*[:=]\s*(\d+)",
        "passed": r"Passed(?:\s*\([^)]*\))?\s*[:=]\s*(\d+)",
        "failed": r"Failed(?:\s*\([^)]*\))?\s*[:=]\s*(\d+)",
        "cycles": r"(?:Total Simulation Cycles|Total Cycles)\s*[:=]\s*(\d+)",
    }
    for key, pat in patterns.items():
        m = re.search(pat, stdout_text)
        if m:
            metrics[key] = int(m.group(1))
    return metrics


def compile_module(
    mod_name: str,
    doc: dict,
    all_docs: dict[str, dict],
    tb_override: str | None = None,
    no_build: bool = False,
) -> tuple[bool, Path | None, Path, Path, str]:
    """
    Compile the Verilator simulation binary for `mod_name` once.
    Returns: (ok, exe_path, build_dir, mod_dir, error_message)
    """
    mod_dir = get_module_verif_dir(doc)
    tb_path = Path(tb_override).resolve() if tb_override else (mod_dir / f"{mod_name}_tb.cpp")
    build_dir = mod_dir / "build"
    prefix = f"V{mod_name}_dv"
    exe_path = build_dir / prefix

    if not tb_path.exists():
        return False, None, build_dir, mod_dir, f"Testbench file not found: {tb_path}"

    if no_build and exe_path.exists():
        print(f"[DV-BUILD] Reusing existing binary for '{mod_name}' (--no-build): {exe_path.relative_to(PROJECT_ROOT)}")
        return True, exe_path, build_dir, mod_dir, ""

    verilator_bin = shutil.which("verilator") or "verilator"
    ver_res = subprocess.run([verilator_bin, "--version"], capture_output=True, text=True)
    verilator_sig = f"{verilator_bin}\n{ver_res.stdout.strip()}\n"
    sig_file = build_dir / ".verilator_sig"
    if build_dir.exists() and (not sig_file.exists() or sig_file.read_text(encoding="utf-8", errors="ignore") != verilator_sig):
        # Wipe stale object/.d files left by an earlier Verilator prefix or version
        shutil.rmtree(build_dir, ignore_errors=True)
    build_dir.mkdir(parents=True, exist_ok=True)
    sig_file.write_text(verilator_sig, encoding="utf-8")
    VERIF_COMMON_DIR.mkdir(parents=True, exist_ok=True)

    sv_sources = resolve_sv_sources(mod_name, all_docs)
    if not sv_sources:
        return False, None, build_dir, mod_dir, f"Could not resolve RTL sources for '{mod_name}' from documentation DB."

    _, needs_wrapper = expand_effective_ports(doc)
    top_module = mod_name
    extra_sv = []
    if needs_wrapper:
        wrap_file = build_dir / f"{mod_name}_dv_top.sv"
        top_module = generate_sv_wrapper(doc, wrap_file)
        extra_sv.append(str(wrap_file))

    cflags = f"-std=c++17 -O2 -I{mod_dir} -I{VERIF_COMMON_DIR}"
    verilator_cmd = [
        "verilator",
        "--cc",
        "--exe",
        "--build",
        "--trace",
        "-j", "0",
        "-Wno-fatal",
        "--top-module", top_module,
        "--prefix", prefix,
        "--Mdir", str(build_dir),
        "-CFLAGS", cflags,
    ]

    verilator_cmd.extend(str(p) for p in sv_sources)
    verilator_cmd.extend(extra_sv)
    verilator_cmd.append(str(tb_path))

    rel_tb = tb_path.relative_to(PROJECT_ROOT) if tb_path.is_relative_to(PROJECT_ROOT) else tb_path
    print(f"[DV-BUILD] Compiling Verilator model for '{mod_name}' ({rel_tb})...")
    build_env = os.environ.copy()
    if "CCACHE_DIR" not in build_env and "CCACHE_DISABLE" not in build_env:
        ccache_dir = Path.home() / ".cache" / "ccache"
        probe_dir = ccache_dir if ccache_dir.exists() else (Path.home() / ".cache")
        cache_writable = False
        try:
            probe = probe_dir / f".dv_ccache_probe_{os.getpid()}"
            probe.write_text("", encoding="utf-8")
            probe.unlink()
            cache_writable = True
        except OSError:
            cache_writable = False
        if not cache_writable:
            build_env["CCACHE_DISABLE"] = "1"
            verilator_cmd.extend(["-MAKEFLAGS", "OBJCACHE="])

    proc = subprocess.run(
        verilator_cmd,
        cwd=str(PROJECT_ROOT),
        env=build_env,
        capture_output=True,
        text=True,
    )

    if proc.returncode != 0:
        err_parts = ["[DV-BUILD] Compilation FAILED (RTL source snippets redacted per guardrail):"]
        if proc.stdout:
            err_parts.append(redact_rtl_snippets(proc.stdout))
        if proc.stderr:
            err_parts.append(redact_rtl_snippets(proc.stderr))
        return False, None, build_dir, mod_dir, "\n".join(err_parts)

    if not exe_path.exists():
        return False, None, build_dir, mod_dir, f"Expected simulation binary not found at {exe_path}"

    return True, exe_path, build_dir, mod_dir, ""


def load_coverage_db() -> dict:
    """Load persistent project-wide coverage database from verif/coverage_db.json."""
    if COVERAGE_DB_PATH.exists():
        try:
            return json.loads(COVERAGE_DB_PATH.read_text(encoding="utf-8"))
        except Exception:
            pass
    return {
        "schema_version": 1,
        "updated_at": None,
        "totals": {
            "lifetime_runs": 0,
            "lifetime_seeds": 0,
            "lifetime_sequences": 0,
            "lifetime_cycles": 0,
        },
        "modules": {},
    }


def is_active_cpp_module(mod_name: str, stage: str) -> bool:
    """Return True if the module currently has an active C++ Verilator testbench in verif/."""
    return (VERIF_ROOT / stage / mod_name / f"{mod_name}_tb.cpp").exists()


def retired_replacement_tier(mod_name: str) -> str:
    """Identify the active verification tier that superseded a retired C++ unit testbench."""
    if (VERIF_ROOT / "formal" / mod_name / f"{mod_name}.sby").exists():
        return "Tier 1 Formal (`sby`)"
    if (VERIF_ROOT / "cocotb" / f"test_{mod_name}.py").exists():
        return "Tier 4 `cocotb`"
    return "Archived"


def render_readme_coverage(db: dict) -> bool:
    """Refresh the <!-- COVERAGE:START --> ... <!-- COVERAGE:END --> block in verif/README.md."""
    if not VERIF_README_PATH.exists():
        return False
    text = VERIF_README_PATH.read_text(encoding="utf-8")
    start_tag = "<!-- COVERAGE:START -->"
    end_tag = "<!-- COVERAGE:END -->"
    if start_tag not in text or end_tag not in text:
        return False

    totals = db.get("totals", {})
    updated = db.get("updated_at") or "never"
    mods = db.get("modules", {})

    active_names = [
        k for k in sorted(mods.keys(), key=lambda x: (mods[x].get("stage", ""), x))
        if is_active_cpp_module(k, mods[k].get("stage", "Other"))
    ]
    retired_names = [
        k for k in sorted(mods.keys(), key=lambda x: (mods[x].get("stage", ""), x))
        if not is_active_cpp_module(k, mods[k].get("stage", "Other"))
    ]

    lines = [
        start_tag,
        f"*Last Updated:* `{updated}` *(auto-updated by `dv_manager.py` from `verif/coverage_db.json`)*",
        "",
        "### Project-Wide Lifetime Totals",
        "",
        "| Metric | Cumulative Lifetime Count |",
        "| :--- | ---: |",
        f"| **Total Regression Runs** | `{totals.get('lifetime_runs', 0):,}` |",
        f"| **Total Seeds Executed** | `{totals.get('lifetime_seeds', 0):,}` |",
        f"| **Total Sequences Verified** | `{totals.get('lifetime_sequences', 0):,}` |",
        f"| **Total Simulation Cycles** | `{totals.get('lifetime_cycles', 0):,}` |",
        "",
        f"### Active C++ Unit DV Coverage & Event Counters ({len(active_names)} Units)",
        "",
        "| Stage | Module | Latest Seeds | Latest Bins (Goal Met / Total) | Latest Seqs | Lifetime Seeds | Lifetime Seqs | Lifetime Cycles | Holes |",
        "| :--- | :--- | :---: | :---: | ---: | ---: | ---: | ---: | :---: |",
    ]

    holes_list = []
    for mname in active_names:
        m = mods[mname]
        st = m.get("stage", "Other")
        lat = m.get("latest", {})
        life = m.get("lifetime", {})
        b_tot = lat.get("bins_total", 0)
        b_met = lat.get("bins_goal_met", 0)
        b_pct = (100.0 * b_met / b_tot) if b_tot > 0 else 0.0
        mod_holes = [bn for bn, bv in sorted(lat.get("bins", {}).items()) if bv.get("hits", 0) < bv.get("goal", 1)]
        for h in mod_holes:
            hv = lat["bins"][h]
            holes_list.append((mname, h, hv.get("hits", 0), hv.get("goal", 1)))
        hole_str = "✅ `0`" if not mod_holes else f"⚠️ `{len(mod_holes)}`"
        lines.append(
            f"| `{st}` | **`{mname}`** | `{lat.get('seeds_passed', 0)}/{lat.get('seeds_run', 0)}` "
            f"| `{b_met}/{b_tot}` ({b_pct:.0f}%) | `{lat.get('sequences', 0):,}` "
            f"| `{life.get('seeds_run', 0):,}` | `{life.get('sequences', 0):,}` "
            f"| `{life.get('cycles', 0):,}` | {hole_str} |"
        )

    if holes_list:
        lines.append("")
        lines.append("#### Active Coverage Holes (Latest Run Below Goal)")
        lines.append("")
        lines.append("| Module | Event Bin | Hits / Goal |")
        lines.append("| :--- | :--- | :---: |")
        for mname, bname, hits, goal in holes_list:
            lines.append(f"| `{mname}` | `{bname}` | `{hits} / {goal}` |")
    else:
        lines.append("")
        lines.append("> All defined event bins across all active C++ unit DV modules meet their target goals (`0` coverage holes).")

    if retired_names:
        lines.append("")
        lines.append("<details>")
        lines.append(f"<summary>Retired / Migrated C++ Unit Suites ({len(retired_names)} modules — historical lifetime totals preserved above)</summary>")
        lines.append("")
        lines.append("| Stage | Module | Superseded By | Lifetime Seeds | Lifetime Seqs | Lifetime Cycles |")
        lines.append("| :--- | :--- | :--- | ---: | ---: | ---: |")
        for mname in retired_names:
            m = mods[mname]
            st = m.get("stage", "Other")
            life = m.get("lifetime", {})
            lines.append(
                f"| `{st}` | `{mname}` | {retired_replacement_tier(mname)} "
                f"| `{life.get('seeds_run', 0):,}` | `{life.get('sequences', 0):,}` "
                f"| `{life.get('cycles', 0):,}` |"
            )
        lines.append("")
        lines.append("</details>")

    lines.append(end_tag)
    new_block = "\n".join(lines)
    pattern = re.compile(re.escape(start_tag) + r".*?" + re.escape(end_tag), re.DOTALL)
    new_text = pattern.sub(new_block, text, count=1)
    VERIF_README_PATH.write_text(new_text, encoding="utf-8")
    return True


def merge_and_record_coverage(mod_name: str, stage: str, seed_results: list[dict]) -> dict | None:
    """Merge per-seed coverage JSONs, update verif/coverage_db.json and verif/README.md."""
    cov_items = [r["cov_data"] for r in seed_results if r.get("cov_data")]
    if not cov_items:
        return None

    merged_bins: dict[str, dict[str, int]] = {}
    run_cycles = 0
    run_seqs = 0
    for c in cov_items:
        run_cycles += int(c.get("cycles", 0))
        run_seqs += int(c.get("sequences", 0))
        for bname, bval in c.get("bins", {}).items():
            hits = int(bval.get("hits", 0))
            goal = int(bval.get("goal", 1))
            if bname not in merged_bins:
                merged_bins[bname] = {"hits": hits, "goal": goal}
            else:
                merged_bins[bname]["hits"] += hits
                merged_bins[bname]["goal"] = max(merged_bins[bname]["goal"], goal)

    seeds_run = len(seed_results)
    seeds_passed = sum(1 for r in seed_results if r.get("passed"))
    bins_total = len(merged_bins)
    bins_hit = sum(1 for v in merged_bins.values() if v["hits"] > 0)
    bins_goal_met = sum(1 for v in merged_bins.values() if v["hits"] >= v["goal"])
    now_iso = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%d %H:%M:%S UTC")

    db = load_coverage_db()
    db["updated_at"] = now_iso
    t = db.setdefault("totals", {"lifetime_runs": 0, "lifetime_seeds": 0, "lifetime_sequences": 0, "lifetime_cycles": 0})
    t["lifetime_runs"] = int(t.get("lifetime_runs", 0)) + 1
    t["lifetime_seeds"] = int(t.get("lifetime_seeds", 0)) + seeds_run
    t["lifetime_sequences"] = int(t.get("lifetime_sequences", 0)) + run_seqs
    t["lifetime_cycles"] = int(t.get("lifetime_cycles", 0)) + run_cycles

    mod_entry = db.setdefault("modules", {}).setdefault(mod_name, {
        "stage": stage,
        "latest": {},
        "lifetime": {"runs": 0, "seeds_run": 0, "seeds_passed": 0, "sequences": 0, "cycles": 0, "bins": {}},
    })
    mod_entry["stage"] = stage
    mod_entry["latest"] = {
        "timestamp": now_iso,
        "seeds_run": seeds_run,
        "seeds_passed": seeds_passed,
        "sequences": run_seqs,
        "cycles": run_cycles,
        "bins_total": bins_total,
        "bins_hit": bins_hit,
        "bins_goal_met": bins_goal_met,
        "bins": merged_bins,
    }
    life = mod_entry["lifetime"]
    life["runs"] = int(life.get("runs", 0)) + 1
    life["seeds_run"] = int(life.get("seeds_run", 0)) + seeds_run
    life["seeds_passed"] = int(life.get("seeds_passed", 0)) + seeds_passed
    life["sequences"] = int(life.get("sequences", 0)) + run_seqs
    life["cycles"] = int(life.get("cycles", 0)) + run_cycles
    life_bins = life.setdefault("bins", {})
    for bname, bval in merged_bins.items():
        if bname not in life_bins:
            life_bins[bname] = {"hits": bval["hits"], "goal": bval["goal"]}
        else:
            life_bins[bname]["hits"] = int(life_bins[bname].get("hits", 0)) + bval["hits"]
            life_bins[bname]["goal"] = max(int(life_bins[bname].get("goal", 1)), bval["goal"])

    COVERAGE_DB_PATH.write_text(json.dumps(db, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    render_readme_coverage(db)
    return mod_entry["latest"]


def run_single_seed(
    exe_path: Path,
    run_dir: Path,
    seed_val: int,
    trace_file_path: Path,
    log_path: Path,
    enable_vcd: bool,
    timeout: int,
    cov_out_path: Path | None = None,
) -> dict:
    """Execute one simulation seed inside `run_dir` and return a structured result."""
    run_dir.mkdir(parents=True, exist_ok=True)
    trace_file_path.parent.mkdir(parents=True, exist_ok=True)
    seed_hex = f"0x{seed_val:08X}"

    sim_cmd = [str(exe_path), "--seed", seed_hex, "--trace-file", str(trace_file_path)]
    if cov_out_path is not None:
        cov_out_path.parent.mkdir(parents=True, exist_ok=True)
        sim_cmd.extend(["--cov-out", str(cov_out_path)])
    if enable_vcd:
        sim_cmd.append("--trace")

    t0 = time.monotonic()
    timed_out = False
    try:
        sim_proc = subprocess.run(
            sim_cmd,
            cwd=str(run_dir),
            capture_output=True,
            text=True,
            timeout=timeout,
        )
        returncode = sim_proc.returncode
        clean_stdout = redact_rtl_snippets(sim_proc.stdout) if sim_proc.stdout else ""
        clean_stderr = redact_rtl_snippets(sim_proc.stderr) if sim_proc.stderr else ""
    except subprocess.TimeoutExpired as exc:
        timed_out = True
        returncode = 124
        out_raw = exc.stdout.decode("utf-8", errors="ignore") if isinstance(exc.stdout, bytes) else (exc.stdout or "")
        err_raw = exc.stderr.decode("utf-8", errors="ignore") if isinstance(exc.stderr, bytes) else (exc.stderr or "")
        clean_stdout = redact_rtl_snippets(out_raw)
        clean_stderr = redact_rtl_snippets(err_raw) + f"\n[DV-SIM] TIMEOUT: Simulation exceeded {timeout} seconds (possible infinite FSM/stall loop).\n"

    elapsed_s = time.monotonic() - t0
    log_path.write_text(clean_stdout + ("\n" + clean_stderr if clean_stderr else ""), encoding="utf-8")

    vcds = sorted(run_dir.glob("*.vcd")) if enable_vcd else []
    vcd_path = vcds[0] if vcds else None
    metrics = parse_sim_metrics(clean_stdout)
    cov_data = None
    if cov_out_path is not None and cov_out_path.exists():
        try:
            cov_data = json.loads(cov_out_path.read_text(encoding="utf-8"))
        except Exception:
            cov_data = None

    return {
        "seed": seed_val,
        "seed_hex": seed_hex,
        "returncode": returncode,
        "passed": (returncode == 0 and not timed_out),
        "timed_out": timed_out,
        "elapsed_s": elapsed_s,
        "stdout": clean_stdout,
        "stderr": clean_stderr,
        "log_path": log_path,
        "trace_path": trace_file_path if (trace_file_path != Path("/dev/null") and trace_file_path.exists()) else None,
        "vcd_path": vcd_path,
        "metrics": metrics,
        "cov_data": cov_data,
    }


def run_module_regression(
    mod_name: str,
    doc: dict,
    all_docs: dict[str, dict],
    num_seeds: int,
    user_seed: str | None,
    jobs: int | None,
    enable_vcd: bool,
    vcd_on_fail: bool,
    vcd_out: str | None,
    timeout: int,
    tb_override: str | None = None,
    keep_all_traces: bool = False,
    io_trace: bool = False,
    fail_fast: bool = False,
    no_build: bool = False,
    verbose_single: bool = True,
    record_coverage: bool = True,
) -> dict:
    """
    Compile `mod_name` once and run 1 or N randomized seeds (in parallel when N > 1).
    Returns a summary dictionary for single-module or multi-module reporting.
    """
    stage = doc.get("category", "Other")
    t_start = time.monotonic()

    print(f"[DV-PHASE] building", flush=True)
    ok, exe_path, build_dir, mod_dir, err_msg = compile_module(
        mod_name, doc, all_docs, tb_override=tb_override, no_build=no_build
    )
    if not ok or exe_path is None:
        print(err_msg, file=sys.stderr, flush=True)
        return {
            "module": mod_name,
            "stage": stage,
            "build_ok": False,
            "error": err_msg,
            "num_seeds": num_seeds,
            "seeds_run": 0,
            "seeds_passed": 0,
            "seeds_failed": 0,
            "total_sequences": 0,
            "total_failures": 0,
            "elapsed_s": time.monotonic() - t_start,
            "results": [],
        }

    seeds, master_seed = generate_seeds(num_seeds, user_seed)
    canonical_trace_path = mod_dir / f"{mod_name}.trace" if io_trace else Path("/dev/null")
    canonical_log_path = build_dir / "sim.log"

    # Single-seed path: exact direct execution in build_dir (preserves legacy UX)
    if num_seeds == 1:
        seed_val = seeds[0]
        seed_hex = f"0x{seed_val:08X}"
        if user_seed is not None:
            print(f"[DV-SEED] Using user-specified seed: {seed_hex} ({seed_val})", flush=True)
        else:
            print(f"[DV-SEED] Generated random seed: {seed_hex} ({seed_val}) -> Re-run with `--seed {seed_hex}` to reproduce", flush=True)

        print(f"[DV-PHASE] seeds 0/1", flush=True)
        print(f"[DV-SIM] Running simulation for '{mod_name}' (timeout={timeout}s)...", flush=True)
        res = run_single_seed(
            exe_path=exe_path,
            run_dir=build_dir,
            seed_val=seed_val,
            trace_file_path=canonical_trace_path,
            log_path=canonical_log_path,
            enable_vcd=enable_vcd,
            timeout=timeout,
            cov_out_path=build_dir / "cov.json",
        )
        print(f"[DV-PHASE] seeds 1/1", flush=True)
        if record_coverage:
            cov_latest = merge_and_record_coverage(mod_name, stage, [res])
            if cov_latest:
                print(f"[DV-COV] Recorded coverage for '{mod_name}': {cov_latest['bins_goal_met']}/{cov_latest['bins_total']} bins goal-met -> verif/coverage_db.json", flush=True)

        if verbose_single:
            if res["stdout"]:
                print(res["stdout"], end="" if res["stdout"].endswith("\n") else "\n", flush=True)
            if res["stderr"]:
                print(res["stderr"], file=sys.stderr, end="" if res["stderr"].endswith("\n") else "\n", flush=True)

        if io_trace and canonical_trace_path.exists():
            print(f"[DV-TRACE-LOG] Cycle-by-cycle I/O trace saved to: {canonical_trace_path.relative_to(PROJECT_ROOT)}", flush=True)
        print(f"[DV-LOG] Simulation log saved to: {canonical_log_path.relative_to(PROJECT_ROOT)}", flush=True)

        if enable_vcd:
            if res["vcd_path"] and res["vcd_path"].exists():
                vcd_src = res["vcd_path"]
                rel_vcd = vcd_src.relative_to(PROJECT_ROOT) if vcd_src.is_relative_to(PROJECT_ROOT) else vcd_src
                print(f"[DV-VCD] Waveform saved to: {rel_vcd}", flush=True)
                if vcd_out:
                    dest = Path(vcd_out).expanduser().resolve()
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    shutil.copy2(vcd_src, dest)
                    rel_dest = dest.relative_to(PROJECT_ROOT) if dest.is_relative_to(PROJECT_ROOT) else dest
                    print(f"[DV-VCD] Waveform copied to: {rel_dest}", flush=True)
            else:
                print(f"[DV-VCD] Warning: --trace was enabled, but no .vcd file was generated in {build_dir.relative_to(PROJECT_ROOT)}.", file=sys.stderr, flush=True)

        seqs = res["metrics"].get("sequences") or 0
        fails = res["metrics"].get("failed") or (0 if res["passed"] else 1)
        return {
            "module": mod_name,
            "stage": stage,
            "build_ok": True,
            "master_seed": None,
            "num_seeds": 1,
            "seeds_run": 1,
            "seeds_passed": 1 if res["passed"] else 0,
            "seeds_failed": 0 if res["passed"] else 1,
            "total_sequences": seqs,
            "total_failures": fails,
            "elapsed_s": time.monotonic() - t_start,
            "results": [res],
        }

    # Multi-seed parallel regression path
    effective_jobs = max(1, min(jobs if jobs is not None else DEFAULT_JOBS, num_seeds))
    regress_dir = build_dir / "regress"
    if regress_dir.exists():
        shutil.rmtree(regress_dir, ignore_errors=True)
    regress_dir.mkdir(parents=True, exist_ok=True)

    master_note = f" | Master Seed: 0x{master_seed:08X}" if master_seed is not None else ""
    print(f"[DV-PHASE] seeds 0/{num_seeds}", flush=True)
    print(f"[DV-REGRESS] Launching {num_seeds} randomized seeds for '{mod_name}' across {effective_jobs} parallel worker(s) (timeout={timeout}s/seed{master_note})...", flush=True)

    results_by_idx: dict[int, dict] = {}
    stop_launching = False

    def _worker(idx: int, s_val: int) -> tuple[int, dict]:
        s_hex = f"0x{s_val:08X}"
        seed_dir = regress_dir / f"seed_{s_hex}"
        t_path = (seed_dir / f"{mod_name}.trace") if io_trace else Path("/dev/null")
        l_path = seed_dir / "sim.log"
        r = run_single_seed(
            exe_path=exe_path,
            run_dir=seed_dir,
            seed_val=s_val,
            trace_file_path=t_path,
            log_path=l_path,
            enable_vcd=enable_vcd,
            timeout=timeout,
            cov_out_path=seed_dir / "cov.json",
        )
        return idx, r

    with concurrent.futures.ThreadPoolExecutor(max_workers=effective_jobs) as pool:
        future_map: dict[concurrent.futures.Future, int] = {}
        for idx, s_val in enumerate(seeds):
            fut = pool.submit(_worker, idx, s_val)
            future_map[fut] = idx

        for fut in concurrent.futures.as_completed(future_map):
            if fut.cancelled():
                continue
            idx, res = fut.result()
            results_by_idx[idx] = res
            done_n = len(results_by_idx)
            status = "PASS" if res["passed"] else ("TIMEOUT" if res["timed_out"] else f"FAIL(rc={res['returncode']})")
            seq_val = res["metrics"].get("sequences")
            seq_str = f" | seqs={seq_val}" if seq_val is not None else ""
            print(f"[DV-PHASE] seeds {done_n}/{num_seeds}", flush=True)
            print(f"  [{done_n:>{len(str(num_seeds))}}/{num_seeds}] {mod_name} seed={res['seed_hex']} -> {status:<10}{seq_str} ({res['elapsed_s']:.2f}s)", flush=True)
            if fail_fast and not res["passed"] and not stop_launching:
                stop_launching = True
                for pending_fut in future_map:
                    pending_fut.cancel()

    ordered_results = [results_by_idx[i] for i in sorted(results_by_idx.keys())]

    # Optional VCD re-run on failing seeds when --vcd-on-fail is set (and --trace wasn't already on)
    if vcd_on_fail and not enable_vcd:
        failed_list = [r for r in ordered_results if not r["passed"]]
        for r in failed_list:
            seed_dir = regress_dir / f"seed_{r['seed_hex']}"
            print(f"[DV-PHASE] vcd-on-fail {r['seed_hex']}", flush=True)
            print(f"[DV-VCD-ON-FAIL] Re-running failed seed {r['seed_hex']} with --trace to capture waveform...", flush=True)
            vcd_res = run_single_seed(
                exe_path=exe_path,
                run_dir=seed_dir,
                seed_val=r["seed"],
                trace_file_path=(seed_dir / f"{mod_name}.trace") if io_trace else Path("/dev/null"),
                log_path=seed_dir / "sim_vcd.log",
                enable_vcd=True,
                timeout=timeout,
            )
            r["vcd_path"] = vcd_res["vcd_path"]

    # Choose representative trace: first failing seed if any failed, else first seed
    failing_results = [r for r in ordered_results if not r["passed"]]
    if io_trace:
        rep_res = failing_results[0] if failing_results else (ordered_results[0] if ordered_results else None)
        if rep_res and rep_res["trace_path"] and rep_res["trace_path"].exists():
            shutil.copy2(rep_res["trace_path"], canonical_trace_path)

    # Prune passing seeds' large .trace files unless --keep-all-traces was requested
    if not keep_all_traces:
        for r in ordered_results:
            if r["passed"] and r["trace_path"] and r["trace_path"].exists():
                try:
                    r["trace_path"].unlink()
                    r["trace_path"] = None
                except OSError:
                    pass

    seeds_passed = sum(1 for r in ordered_results if r["passed"])
    seeds_failed = len(ordered_results) - seeds_passed
    total_sequences = sum((r["metrics"].get("sequences") or 0) for r in ordered_results)
    total_failures = sum((r["metrics"].get("failed") or (0 if r["passed"] else 1)) for r in ordered_results)
    elapsed_total = time.monotonic() - t_start

    # Write combined human-readable regression log to build/sim.log and JSON summary to build/regress/summary.json
    log_lines = [
        "=" * 84,
        f" {mod_name} MULTI-SEED REGRESSION SUMMARY ({stage})",
        "-" * 84,
        f" Seeds Run       : {len(ordered_results)} / {num_seeds} (Workers: {effective_jobs})",
        f" Seeds Passed    : {seeds_passed}",
        f" Seeds Failed    : {seeds_failed}",
        f" Total Sequences : {total_sequences}",
        f" Wall Time       : {elapsed_total:.2f}s",
    ]
    if master_seed is not None:
        log_lines.append(f" Master Seed     : 0x{master_seed:08X} (reproduce sweep with --seed 0x{master_seed:08X} --num-seeds {num_seeds})")
    log_lines.append("-" * 84)
    for r in ordered_results:
        st = "PASS" if r["passed"] else ("TIMEOUT" if r["timed_out"] else f"FAIL(rc={r['returncode']})")
        sq = r["metrics"].get("sequences")
        log_lines.append(f"  seed={r['seed_hex']} | {st:<10} | seqs={sq if sq is not None else '-':<6} | {r['elapsed_s']:.2f}s")
    if failing_results:
        log_lines.append("-" * 84)
        log_lines.append(" Failing Seed Reproduction Commands:")
        for r in failing_results:
            log_lines.append(f"  python3 .agents/skills/verilator-dv/scripts/dv_manager.py run {mod_name} --seed {r['seed_hex']} --trace")
            if r["trace_path"]:
                rel_t = r["trace_path"].relative_to(PROJECT_ROOT) if r["trace_path"].is_relative_to(PROJECT_ROOT) else r["trace_path"]
                log_lines.append(f"    Trace : {rel_t}")
            if r["vcd_path"]:
                rel_v = r["vcd_path"].relative_to(PROJECT_ROOT) if r["vcd_path"].is_relative_to(PROJECT_ROOT) else r["vcd_path"]
                log_lines.append(f"    VCD   : {rel_v}")
    log_lines.append("=" * 84)
    summary_text = "\n".join(log_lines) + "\n"
    canonical_log_path.write_text(summary_text, encoding="utf-8")

    json_summary = {
        "module": mod_name,
        "stage": stage,
        "num_seeds_requested": num_seeds,
        "seeds_run": len(ordered_results),
        "seeds_passed": seeds_passed,
        "seeds_failed": seeds_failed,
        "master_seed": f"0x{master_seed:08X}" if master_seed is not None else None,
        "total_sequences": total_sequences,
        "total_failures": total_failures,
        "elapsed_s": round(elapsed_total, 3),
        "representative_trace": str(canonical_trace_path.relative_to(PROJECT_ROOT)) if (io_trace and canonical_trace_path.exists()) else None,
        "seeds": [
            {
                "seed": r["seed_hex"],
                "passed": r["passed"],
                "timed_out": r["timed_out"],
                "returncode": r["returncode"],
                "elapsed_s": round(r["elapsed_s"], 3),
                "metrics": r["metrics"],
                "log": str(r["log_path"].relative_to(PROJECT_ROOT)) if r["log_path"].is_relative_to(PROJECT_ROOT) else str(r["log_path"]),
                "trace": (str(r["trace_path"].relative_to(PROJECT_ROOT)) if r["trace_path"] and r["trace_path"].is_relative_to(PROJECT_ROOT) else None),
                "vcd": (str(r["vcd_path"].relative_to(PROJECT_ROOT)) if r["vcd_path"] and r["vcd_path"].is_relative_to(PROJECT_ROOT) else None),
            }
            for r in ordered_results
        ],
    }
    json_path = regress_dir / "summary.json"
    json_path.write_text(json.dumps(json_summary, indent=2) + "\n", encoding="utf-8")

    print(summary_text, end="")
    if io_trace and canonical_trace_path.exists() and rep_res:
        tag = "first failing seed" if failing_results else "representative seed"
        print(f"[DV-TRACE-LOG] Saved {tag} ({rep_res['seed_hex']}) trace to: {canonical_trace_path.relative_to(PROJECT_ROOT)}")
    print(f"[DV-REGRESS] Regression JSON saved to: {json_path.relative_to(PROJECT_ROOT)}", flush=True)
    if record_coverage:
        cov_latest = merge_and_record_coverage(mod_name, stage, ordered_results)
        if cov_latest:
            print(f"[DV-COV] Recorded coverage for '{mod_name}': {cov_latest['bins_goal_met']}/{cov_latest['bins_total']} bins goal-met -> verif/coverage_db.json", flush=True)

    return {
        "module": mod_name,
        "stage": stage,
        "build_ok": True,
        "master_seed": f"0x{master_seed:08X}" if master_seed is not None else None,
        "num_seeds": num_seeds,
        "seeds_run": len(ordered_results),
        "seeds_passed": seeds_passed,
        "seeds_failed": seeds_failed,
        "total_sequences": total_sequences,
        "total_failures": total_failures,
        "elapsed_s": elapsed_total,
        "results": ordered_results,
    }


RE_DV_PHASE = re.compile(r"\[DV-PHASE\]\s+(.*)")


def _serialize_worker_summary(summary: dict) -> dict:
    """Convert Path objects inside a module summary into JSON-safe repo-relative strings."""
    out = {k: v for k, v in summary.items() if k != "results"}
    ser_results = []
    for r in summary.get("results", []):
        ser_results.append({
            "seed": r["seed"],
            "seed_hex": r["seed_hex"],
            "returncode": r["returncode"],
            "passed": r["passed"],
            "timed_out": r["timed_out"],
            "elapsed_s": r["elapsed_s"],
            "log_path": rel_path_str(r["log_path"], PROJECT_ROOT) if r.get("log_path") else None,
            "trace_path": rel_path_str(r["trace_path"], PROJECT_ROOT) if r.get("trace_path") else None,
            "vcd_path": rel_path_str(r["vcd_path"], PROJECT_ROOT) if r.get("vcd_path") else None,
            "metrics": r.get("metrics", {}),
            "cov_data": r.get("cov_data"),
        })
    out["results"] = ser_results
    return out


def cmd_worker(args):
    """Internal isolated per-module worker invoked by `BatchRunner`."""
    all_docs = load_all_docs()
    mod_name = args.module
    if mod_name not in all_docs:
        print(f"[ERROR] Module '{mod_name}' not found in documentation database.", file=sys.stderr, flush=True)
        sys.exit(1)

    summary = run_module_regression(
        mod_name=mod_name,
        doc=all_docs[mod_name],
        all_docs=all_docs,
        num_seeds=args.num_seeds,
        user_seed=args.seed,
        jobs=args.seed_jobs,
        enable_vcd=args.trace,
        vcd_on_fail=args.vcd_on_fail,
        vcd_out=args.vcd_out,
        timeout=args.timeout,
        tb_override=args.tb,
        keep_all_traces=args.keep_all_traces,
        io_trace=args.io_trace,
        fail_fast=args.fail_fast,
        no_build=args.no_build,
        verbose_single=args.verbose_single,
        record_coverage=False,
    )

    if args.result_json:
        res_path = Path(args.result_json)
        res_path.parent.mkdir(parents=True, exist_ok=True)
        res_path.write_text(json.dumps(_serialize_worker_summary(summary), indent=2) + "\n", encoding="utf-8")

    if not summary["build_ok"]:
        sys.exit(2)
    if summary["seeds_failed"] > 0:
        if summary["num_seeds"] == 1 and summary["results"]:
            sys.exit(summary["results"][0]["returncode"] or 1)
        sys.exit(1)
    sys.exit(0)


def _poll_dv_step(job: BatchJob) -> str:
    lines = tail_log_lines(job.log_path, max_lines=25, max_bytes=8192)
    phase = job.step or "starting"
    for ln in lines:
        m = RE_DV_PHASE.search(ln)
        if m:
            phase = m.group(1).strip()
    return phase


def _parse_dv_worker_result(job: BatchJob) -> None:
    res_json: Path = job.meta["result_json"]
    data: dict | None = None
    if res_json.is_file():
        try:
            data = json.loads(res_json.read_text(encoding="utf-8"))
        except Exception:
            data = None
    job.meta["worker_summary"] = data

    if data is None:
        job.status = "PASS" if job.rc == 0 else "FAIL"
        job.result_summary = "PASS" if job.rc == 0 else f"rc={job.rc}"
        if job.rc != 0:
            job.error_hint = f"worker exited rc={job.rc}"
        return

    if not data.get("build_ok", False):
        job.status = "FAIL"
        job.error_hint = "build failed"
        job.result_summary = "BUILD_FAIL"
        err_txt = str(data.get("error", "")).splitlines()
        job.error_lines = [ln for ln in err_txt if ln.strip()][-8:]
        return

    seeds_passed = int(data.get("seeds_passed", 0))
    seeds_run = int(data.get("seeds_run", 0))
    seeds_failed = int(data.get("seeds_failed", 0))
    total_seqs = int(data.get("total_sequences", 0))

    # Capture first failing seed's VCD or trace path for failure report
    for r in data.get("results", []):
        if not r.get("passed"):
            if r.get("vcd_path"):
                job.trace_path = str(r["vcd_path"])
                break
            if r.get("trace_path"):
                job.trace_path = str(r["trace_path"])
                break

    if seeds_failed == 0 and job.rc == 0:
        job.status = "PASS"
        job.result_summary = f"{seeds_passed}/{seeds_run} PASS | {total_seqs:,} seqs"
    else:
        job.status = "FAIL"
        job.error_hint = f"{seeds_failed}/{seeds_run} seed(s) failed"
        job.result_summary = f"{seeds_passed}/{seeds_run} PASS | {seeds_failed} FAIL"


def _run_modules_batch(
    target_modules: list[str],
    all_docs: dict[str, dict],
    num_seeds: int,
    user_seed: str | None,
    max_jobs: int,
    enable_vcd: bool,
    vcd_on_fail: bool,
    vcd_out: str | None,
    timeout: int,
    tb_override: str | None,
    keep_all_traces: bool,
    io_trace: bool,
    fail_fast: bool,
    no_build: bool,
    verbose: bool,
    title: str,
) -> tuple[int, list[BatchJob]]:
    """Run one or more DV modules under `scripts/batch_ui.py` and aggregate coverage."""
    script_self = Path(__file__).resolve()
    single_mod = len(target_modules) == 1
    # Bound inner seed concurrency so total active processes stay within `-j N`
    inner_seed_jobs = max(1, min(max_jobs, num_seeds)) if single_mod else 1

    jobs: list[BatchJob] = []
    for mname in target_modules:
        doc = all_docs[mname]
        mod_dir = get_module_verif_dir(doc)
        build_dir = mod_dir / "build"
        build_dir.mkdir(parents=True, exist_ok=True)
        res_json = build_dir / "dv_worker_result.json"
        if res_json.is_file():
            try:
                res_json.unlink()
            except OSError:
                pass

        cmd = [
            sys.executable,
            str(script_self),
            "_worker",
            mname,
            "--num-seeds",
            str(num_seeds),
            "--seed-jobs",
            str(inner_seed_jobs),
            "--timeout",
            str(timeout),
            "--result-json",
            str(res_json),
        ]
        if tb_override:
            cmd.extend(["--tb", tb_override])
        if user_seed is not None:
            cmd.extend(["--seed", str(user_seed)])
        if enable_vcd:
            cmd.append("--trace")
        if vcd_on_fail:
            cmd.append("--vcd-on-fail")
        if vcd_out and single_mod:
            cmd.extend(["--vcd-out", vcd_out])
        if io_trace:
            cmd.append("--io-trace")
        if keep_all_traces:
            cmd.append("--keep-all-traces")
        if fail_fast:
            cmd.append("--fail-fast")
        else:
            cmd.append("--no-fail-fast")
        if no_build:
            cmd.append("--no-build")
        if single_mod:
            cmd.append("--verbose-single")

        jobs.append(
            BatchJob(
                name=mname,
                cwd=PROJECT_ROOT,
                env=os.environ.copy(),
                cmd=cmd,
                log_path=build_dir / "dv_worker.log",
                meta={
                    "stage": doc.get("category", "Other"),
                    "result_json": res_json,
                },
            )
        )

    result = BatchRunner(
        jobs,
        BatchConfig(
            title=title,
            item_header="Module",
            max_jobs=max_jobs,
            fail_fast=fail_fast,
            poll_interval=0.25,
            show_single_detail=True,
            single_detail_lines=2,
            verbose=verbose,
            verbose_passthrough=True,
            project_root=PROJECT_ROOT,
            step_poller=_poll_dv_step,
            result_parser=_parse_dv_worker_result,
        ),
    ).run()

    if result.interrupted:
        return 130, result.jobs

    # Sequentially merge coverage into verif/coverage_db.json and refresh verif/README.md
    cov_recorded: list[tuple[str, int, int]] = []
    for j in result.jobs:
        ws = j.meta.get("worker_summary")
        if ws and ws.get("build_ok") and ws.get("results"):
            cov_latest = merge_and_record_coverage(j.name, ws.get("stage", j.meta["stage"]), ws["results"])
            if cov_latest:
                cov_recorded.append((j.name, cov_latest["bins_goal_met"], cov_latest["bins_total"]))

    # Print consolidated summary table
    any_fail = False
    print("\n" + "=" * 106)
    print(f" OVERALL DV REGRESSION SUMMARY (Walltime: {fmt_duration(result.wall_sec)})")
    print("=" * 106)
    print(f" {'Stage':<12} | {'Module':<20} | {'Seeds (Pass/Run)':<16} | {'Total Seqs':>10} | {'PeakRAM':>8} | {'Time':>7} | {'Status'}")
    print("-" * 106)
    total_seeds_pass = 0
    total_seeds_run = 0
    total_seqs_all = 0
    repro_cmds: list[str] = []

    for j in result.jobs:
        stage = str(j.meta.get("stage", "Other"))
        ws = j.meta.get("worker_summary")
        ram_s = fmt_mem(j.peak_rss_mb) if j.peak_rss_mb > 0.0 else "-"
        if j.status in ("ABORTED", "SKIPPED"):
            any_fail = True
            seed_ratio = "—"
            seqs = 0
            status = j.status
        elif not ws:
            any_fail = True
            seed_ratio = "0/0"
            seqs = 0
            status = f"FAIL(rc={j.rc})"
        elif not ws.get("build_ok", False):
            any_fail = True
            seed_ratio = "0/0"
            seqs = 0
            status = "BUILD_FAIL"
        else:
            sp = int(ws.get("seeds_passed", 0))
            sr = int(ws.get("seeds_run", 0))
            sf = int(ws.get("seeds_failed", 0))
            seqs = int(ws.get("total_sequences", 0))
            total_seeds_pass += sp
            total_seeds_run += sr
            total_seqs_all += seqs
            seed_ratio = f"{sp}/{sr}"
            if sf > 0:
                status = f"FAIL ({sf} seed(s))"
                any_fail = True
                for r in ws.get("results", []):
                    if not r.get("passed"):
                        repro_cmds.append(
                            f"  python3 .agents/skills/verilator-dv/scripts/dv_manager.py run {j.name} --seed {r['seed_hex']} --trace"
                        )
            else:
                status = "PASS"
        print(
            f" {stage:<12} | {j.name:<20} | {seed_ratio:<16} | "
            f"{seqs:>10} | {ram_s:>8} | {j.elapsed():>6.2f}s | {status}"
        )

    print("-" * 106)
    overall_status = "FAIL" if any_fail else "PASS"
    print(
        f" {'TOTAL':<12} | {f'{len(result.jobs)} module(s)':<20} | "
        f"{f'{total_seeds_pass}/{total_seeds_run}':<16} | {total_seqs_all:>10} | {'—':>8} | {result.wall_sec:>6.2f}s | {overall_status}"
    )
    print("=" * 106)

    if cov_recorded:
        cov_summary = ", ".join(f"{m}:{met}/{tot}" for m, met, tot in cov_recorded)
        print(f"[DV-COV] Updated verif/coverage_db.json & verif/README.md ({cov_summary})")

    if any_fail:
        print_failure_report(result, project_root=PROJECT_ROOT)
        if repro_cmds:
            print("\nReproduce failing seed(s) with:")
            for line in repro_cmds:
                print(line)
        if single_mod:
            ws0 = result.jobs[0].meta.get("worker_summary")
            if ws0 and not ws0.get("build_ok", True):
                return 2, result.jobs
            if ws0 and ws0.get("num_seeds") == 1 and ws0.get("results"):
                return (ws0["results"][0].get("returncode") or 1), result.jobs
        return 1, result.jobs
    return 0, result.jobs


def cmd_run(args):
    all_docs = load_all_docs()
    mod_name = args.module
    if mod_name not in all_docs:
        print(f"[ERROR] Module '{mod_name}' not found in documentation database.", file=sys.stderr)
        sys.exit(1)

    doc = all_docs[mod_name]
    if doc.get("unit_kind") == "interface":
        print(f"[ERROR] '{mod_name}' is a SystemVerilog interface, not a standalone module.", file=sys.stderr)
        sys.exit(1)

    rc, _ = _run_modules_batch(
        target_modules=[mod_name],
        all_docs=all_docs,
        num_seeds=args.num_seeds,
        user_seed=args.seed,
        max_jobs=args.jobs,
        enable_vcd=args.trace,
        vcd_on_fail=args.vcd_on_fail,
        vcd_out=args.vcd_out,
        timeout=args.timeout,
        tb_override=args.tb,
        keep_all_traces=args.keep_all_traces,
        io_trace=args.io_trace,
        fail_fast=args.fail_fast,
        no_build=args.no_build,
        verbose=args.verbose,
        title=f"Black-Box DV Run ({mod_name})",
    )
    sys.exit(rc)


def cmd_regress(args):
    all_docs = load_all_docs()
    if not all_docs:
        print("[ERROR] No module documentation found in docs/rtl_docs_db/.", file=sys.stderr)
        sys.exit(1)

    target_modules: list[str] = []
    if args.modules:
        for m in args.modules:
            if m not in all_docs:
                print(f"[ERROR] Module '{m}' not found in documentation database.", file=sys.stderr)
                sys.exit(1)
            if all_docs[m].get("unit_kind") == "interface":
                print(f"[WARN] Skipping SystemVerilog interface '{m}'.", file=sys.stderr)
                continue
            if m not in target_modules:
                target_modules.append(m)
    else:
        stage_filter = args.stage.lower() if args.stage else None
        for d in sorted(all_docs.values(), key=lambda x: (x.get("category", ""), x.get("module_name", ""))):
            if d.get("unit_kind") == "interface":
                continue
            if stage_filter and d.get("category", "").lower() != stage_filter:
                continue
            mname = d["module_name"]
            tb_file = get_module_verif_dir(d) / f"{mname}_tb.cpp"
            if tb_file.exists():
                target_modules.append(mname)

    if not target_modules:
        if args.stage:
            print(f"[ERROR] No verified modules with testbenches found in stage '{args.stage}'.", file=sys.stderr)
        else:
            print("[ERROR] No modules specified and no existing testbenches found under verif/. Pass module names or --all.", file=sys.stderr)
        sys.exit(1)

    rc, _ = _run_modules_batch(
        target_modules=target_modules,
        all_docs=all_docs,
        num_seeds=args.num_seeds,
        user_seed=args.seed,
        max_jobs=args.jobs,
        enable_vcd=args.trace,
        vcd_on_fail=args.vcd_on_fail,
        vcd_out=None,
        timeout=args.timeout,
        tb_override=None,
        keep_all_traces=args.keep_all_traces,
        io_trace=args.io_trace,
        fail_fast=args.fail_fast,
        no_build=args.no_build,
        verbose=args.verbose,
        title=f"Black-Box DV Regression ({args.num_seeds} seed(s)/mod)",
    )
    sys.exit(rc)


def cmd_coverage(args):
    """Display persistent live functional coverage & event counters from verif/coverage_db.json."""
    db = load_coverage_db()
    if args.render_readme:
        if render_readme_coverage(db):
            print("[DV-COV] Updated live coverage section in verif/README.md")
        else:
            print("[DV-COV] Warning: verif/README.md missing COVERAGE markers.", file=sys.stderr)
        return

    mods = db.get("modules", {})
    if not mods:
        print("No coverage data recorded yet. Run `dv_manager.py regress --all` first.")
        return

    if args.module:
        if args.module not in mods:
            print(f"[ERROR] No coverage data for module '{args.module}'.", file=sys.stderr)
            sys.exit(1)
        m = mods[args.module]
        lat = m.get("latest", {})
        life = m.get("lifetime", {})
        print("=" * 84)
        print(f" {args.module} ({m.get('stage')}) LIVE EVENT COUNTERS | Updated: {lat.get('timestamp')}")
        print(f" Latest: {lat.get('seeds_passed',0)}/{lat.get('seeds_run',0)} seeds, {lat.get('sequences',0):,} seqs, {lat.get('cycles',0):,} cyc")
        print(f" Lifetime: {life.get('runs',0)} runs, {life.get('seeds_run',0)} seeds, {life.get('sequences',0):,} seqs, {life.get('cycles',0):,} cyc")
        print("-" * 84)
        print(f" {'Event Bin':<36} | {'Latest':>10} | {'Goal':>6} | {'Lifetime':>12} | {'Status'}")
        print("-" * 84)
        for bname, bv in sorted(lat.get("bins", {}).items()):
            lh = bv.get("hits", 0)
            gl = bv.get("goal", 1)
            cum = life.get("bins", {}).get(bname, {}).get("hits", lh)
            st = "OK" if lh >= gl else ("HOLE(0)" if lh == 0 else "UNDER")
            if args.holes and st == "OK":
                continue
            print(f" {bname:<36} | {lh:>10,} | {gl:>6,} | {cum:>12,} | {st}")
        print("=" * 84)
        return

    t = db.get("totals", {})
    include_retired = getattr(args, "include_retired", False)
    retired_skipped = 0
    rows_printed = 0
    print("=" * 102)
    print(f" PROJECT-WIDE LIVE DV COVERAGE | Updated: {db.get('updated_at')}")
    print(f" Lifetime Totals: {t.get('lifetime_runs',0):,} runs | {t.get('lifetime_seeds',0):,} seeds | "
          f"{t.get('lifetime_sequences',0):,} seqs | {t.get('lifetime_cycles',0):,} cycles")
    print("=" * 102)
    print(f" {'Stage':<10} | {'Module':<16} | {'Bins Met':<12} | {'Lat Seqs':>9} | {'Life Seeds':>10} | {'Life Seqs':>11} | {'Holes':>5}")
    print("-" * 102)
    for mname in sorted(mods.keys(), key=lambda k: (mods[k].get("stage", ""), k)):
        m = mods[mname]
        st = m.get("stage", "Other")
        if not include_retired and not is_active_cpp_module(mname, st):
            retired_skipped += 1
            continue
        lat = m.get("latest", {})
        life = m.get("lifetime", {})
        bt, bm = lat.get("bins_total", 0), lat.get("bins_goal_met", 0)
        holes = sum(1 for bv in lat.get("bins", {}).values() if bv.get("hits", 0) < bv.get("goal", 1))
        if args.holes and holes == 0:
            continue
        pct = f"{bm}/{bt} ({100*bm//bt if bt else 0}%)"
        print(
            f" {st:<10} | {mname:<16} | {pct:<12} | {lat.get('sequences',0):>9,} "
            f"| {life.get('seeds_run',0):>10,} | {life.get('sequences',0):>11,} | {holes:>5}"
        )
        rows_printed += 1
    if args.holes and rows_printed == 0:
        print(" (0 coverage holes across all active C++ DV modules)")
    print("=" * 102)
    if retired_skipped > 0:
        print(f" ({retired_skipped} retired C++ suites migrated to Formal/cocotb excluded; pass --include-retired to view)")


def main():
    ensure_repo_env()
    parser = argparse.ArgumentParser(
        description="Black-Box Design Verification (DV) & Verilator Testbench Manager"
    )
    sub = parser.add_subparsers(dest="subcommand", required=True)

    sub.add_parser("list", help="List all documented modules and their C++ testbench status in verif/<Stage>/<Module>/")

    p_spec = sub.add_parser("spec", help="Display black-box DV specification and Verilator C++ port map from docs")
    p_spec.add_argument("module", help="Target module name (e.g., ALU, RV32M, FPU, L1I_Cache)")

    p_scaf = sub.add_parser("scaffold", help="Generate a starter C++ Verilator testbench in verif/<Stage>/<Module>/")
    p_scaf.add_argument("module", help="Target module name")
    p_scaf.add_argument("-o", "--output", help="Custom output C++ path")
    p_scaf.add_argument("-f", "--force", action="store_true", help="Overwrite existing testbench file")

    p_run = sub.add_parser("run", help="Compile and run single- or multi-seed C++ Verilator testbench for a documented module")
    p_run.add_argument("module", help="Target module name")
    p_run.add_argument("--tb", help="Path to C++ testbench file (default: verif/<Stage>/<Module>/<Module>_tb.cpp)")
    p_run.add_argument("--seed", help="32-bit seed (decimal or 0x hex). With --num-seeds > 1, acts as reproducible master seed")
    p_run.add_argument("-n", "--num-seeds", type=int, default=1, help="Number of randomized seeds to run (default: 1)")
    add_batch_args(p_run, default_jobs=DEFAULT_JOBS, include_verbose=True, jobs_help=f"Max parallel simulation workers (default: {DEFAULT_JOBS}).")
    p_run.add_argument("--trace", "--vcd", dest="trace", action="store_true", help="Enable VCD waveform generation (--trace / --vcd)")
    p_run.add_argument("--vcd-on-fail", action="store_true", help="In multi-seed runs, automatically re-run any failing seed with --trace to dump a .vcd")
    p_run.add_argument("--vcd-out", default=None, help="Optional destination path to copy the generated .vcd waveform (single-seed mode)")
    p_run.add_argument("--io-trace", action="store_true", help="Enable cycle-by-cycle I/O .trace file generation")
    p_run.add_argument("--keep-all-traces", action="store_true", help="Keep per-seed .trace files for passing seeds under build/regress/ (failing seeds are always kept)")
    p_run.add_argument("--no-build", action="store_true", help="Skip Verilator build if binary already exists")
    p_run.add_argument("--timeout", type=int, default=30, help="Per-seed simulation runtime timeout in seconds (default: 30)")

    p_reg = sub.add_parser("regress", help="Run parallel multi-seed regressions across one, several, or all verified modules")
    p_reg.add_argument("modules", nargs="*", help="Module name(s) to regress (omit or pass --all to sweep all modules with testbenches)")
    p_reg.add_argument("--all", action="store_true", help="Sweep all documented modules that have an existing testbench in verif/")
    p_reg.add_argument("--stage", default=None, help="Filter auto-discovered modules by pipeline stage (e.g., Execute, Memory, Fetch)")
    p_reg.add_argument("-n", "--num-seeds", type=int, default=10, help="Number of randomized seeds per module (default: 10)")
    p_reg.add_argument("--seed", default=None, help="Optional 32-bit master seed for reproducible multi-seed sweeps")
    add_batch_args(p_reg, default_jobs=DEFAULT_JOBS, include_verbose=True, jobs_help=f"Max concurrent module workers (default: {DEFAULT_JOBS}).")
    p_reg.add_argument("--trace", "--vcd", dest="trace", action="store_true", help="Enable VCD waveform generation for every seed")
    p_reg.add_argument("--vcd-on-fail", action="store_true", help="Automatically re-run any failing seed with --trace to capture a .vcd waveform")
    p_reg.add_argument("--io-trace", action="store_true", help="Enable cycle-by-cycle I/O .trace file generation")
    p_reg.add_argument("--keep-all-traces", action="store_true", help="Keep per-seed .trace files for passing seeds under build/regress/")
    p_reg.add_argument("--no-build", action="store_true", help="Skip Verilator build for modules whose binary already exists")
    p_reg.add_argument("--timeout", type=int, default=30, help="Per-seed simulation runtime timeout in seconds (default: 30)")

    p_wk = sub.add_parser("_worker", help=argparse.SUPPRESS)
    p_wk.add_argument("module")
    p_wk.add_argument("--tb", default=None)
    p_wk.add_argument("--seed", default=None)
    p_wk.add_argument("--num-seeds", type=int, default=1)
    p_wk.add_argument("--seed-jobs", type=int, default=1)
    p_wk.add_argument("--trace", action="store_true")
    p_wk.add_argument("--vcd-on-fail", action="store_true")
    p_wk.add_argument("--vcd-out", default=None)
    p_wk.add_argument("--io-trace", action="store_true")
    p_wk.add_argument("--keep-all-traces", action="store_true")
    p_wk.add_argument("--fail-fast", dest="fail_fast", action="store_true", default=True)
    p_wk.add_argument("--no-fail-fast", dest="fail_fast", action="store_false")
    p_wk.add_argument("--no-build", action="store_true")
    p_wk.add_argument("--timeout", type=int, default=30)
    p_wk.add_argument("--result-json", default=None)
    p_wk.add_argument("--verbose-single", action="store_true")

    p_cov = sub.add_parser("coverage", help="Display persistent live functional coverage & event counters")
    p_cov.add_argument("-m", "--module", default=None, help="Show per-bin event counters for a single module")
    p_cov.add_argument("--holes", action="store_true", help="Show only bins/modules with coverage holes")
    p_cov.add_argument("--include-retired", action="store_true", help="Include retired C++ suites migrated to Formal/cocotb")
    p_cov.add_argument("--render-readme", action="store_true", help="Refresh the live coverage table in verif/README.md")

    args = parser.parse_args()
    if args.subcommand == "list":
        cmd_list(args)
    elif args.subcommand == "spec":
        cmd_spec(args)
    elif args.subcommand == "scaffold":
        cmd_scaffold(args)
    elif args.subcommand == "run":
        cmd_run(args)
    elif args.subcommand == "regress":
        cmd_regress(args)
    elif args.subcommand == "_worker":
        cmd_worker(args)
    elif args.subcommand == "coverage":
        cmd_coverage(args)


if __name__ == "__main__":
    main()
