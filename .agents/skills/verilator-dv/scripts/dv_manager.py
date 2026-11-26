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
import glob
import json
import re
import secrets
import shutil
import subprocess
import sys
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
DOCS_DB_DIR = PROJECT_ROOT / "docs" / "rtl_docs_db"
PDF_DOC_PATH = PROJECT_ROOT / "docs" / "RTL_Documentation.pdf"
VERIF_ROOT = PROJECT_ROOT / "verif"
VERIF_COMMON_DIR = VERIF_ROOT / "common"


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

    lines = [
        f"// Auto-generated by dv_manager.py for Verilator black-box DV of {mod_name}",
        "`timescale 1ns / 1ps",
        f"module {wrap_mod_name} (",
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
// Architecture:
//   1. {mod_name}_Generator  : Generates directed & constrained-random input sequences
//   2. {mod_name}_Driver     : Assigns Sequence ID (seq_id) & drives DUT inputs
//   3. {mod_name}_InMonitor  : Samples driven inputs cycle-by-cycle -> .trace & Checker
//   4. {mod_name}_OutMonitor : Samples DUT outputs cycle-by-cycle  -> .trace & Checker
//   5. {mod_name}_Checker    : Golden reference model verifying DUT outputs per seq_id
// ============================================================================
// Documented C++ Port Map:
{chr(10).join(port_comments)}
// ============================================================================

#include <verilated.h>
#include <verilated_vcd_c.h>
#include "V{mod_name}_dv.h"

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <queue>
#include <random>
#include <sstream>
#include <string>
#include <vector>

struct {mod_name}_InTx {{
    uint64_t seq_id = 0;
    uint64_t start_cycle = 0;
    std::string desc;
{chr(10).join(tx_in_fields)}
}};

struct {mod_name}_OutTx {{
    uint64_t seq_id = 0;
    uint64_t complete_cycle = 0;
    uint64_t latency_cycles = 0;
{chr(10).join(tx_out_fields)}
}};

// 1. GENERATOR
class {mod_name}_Generator {{
public:
    std::queue<{mod_name}_InTx> tx_queue;

    void generate(uint32_t seed = 0x5EED1234) {{
        std::mt19937 rng(seed);
        (void)rng;
        // TODO: Push directed + constrained-random {mod_name}_InTx items into tx_queue
    }}

    bool has_next() const {{ return !tx_queue.empty(); }}
    {mod_name}_InTx next() {{
        auto tx = tx_queue.front();
        tx_queue.pop();
        return tx;
    }}
}};

// 3. PASSIVE INPUT & OUTPUT MONITORS (Observe ONLY const V{mod_name}_dv* dut pins)
class {mod_name}_InMonitor {{
public:
    const V{mod_name}_dv* dut;
    uint64_t mon_seq_id = 0;
    explicit {mod_name}_InMonitor(const V{mod_name}_dv* d) : dut(d) {{}}
}};

class {mod_name}_OutMonitor {{
public:
    const V{mod_name}_dv* dut;
    explicit {mod_name}_OutMonitor(const V{mod_name}_dv* d) : dut(d) {{}}
}};

// 4. CHECKER / SCOREBOARD (Golden Reference Model)
class {mod_name}_Checker {{
public:
    std::map<uint64_t, {mod_name}_InTx> pending_in;
    int pass_count = 0;
    int fail_count = 0;

    void write_input(const {mod_name}_InTx& in_tx) {{
        pending_in[in_tx.seq_id] = in_tx;
    }}

    bool write_output(const {mod_name}_OutTx& out_tx) {{
        auto it = pending_in.find(out_tx.seq_id);
        if (it == pending_in.end()) {{
            fail_count++;
            std::cerr << "[CHECKER-ERROR] Unexpected output for unrecorded seq_id=" << out_tx.seq_id << "\\n";
            return false;
        }}
        const auto& in_tx = it->second;
        (void)in_tx;
        // TODO: Compute golden reference from in_tx and compare with out_tx
        bool ok = true;
        if (ok) pass_count++;
        else fail_count++;
        pending_in.erase(it);
        return ok;
    }}
}};

int main(int argc, char** argv) {{
    Verilated::commandArgs(argc, argv);
    uint32_t seed = 0;
    bool seed_provided = false;
    bool vcd_trace = false;
    std::string trace_file_path = "../{mod_name}.trace";
    for (int i = 1; i < argc; ++i) {{
        std::string arg = argv[i];
        if (arg == "--trace" || arg == "--vcd") {{
            vcd_trace = true;
        }} else if (arg == "--trace-file" && i + 1 < argc) {{
            trace_file_path = argv[++i];
        }} else if (arg == "--seed" && i + 1 < argc) {{
            seed = static_cast<uint32_t>(std::stoul(argv[++i], nullptr, 0));
            seed_provided = true;
        }}
    }}
    if (!seed_provided) {{
        std::random_device rd;
        seed = rd();
        if (seed == 0) seed = 1;
    }}

    V{mod_name}_dv* dut = new V{mod_name}_dv;
    VerilatedVcdC* tfp = nullptr;
    if (vcd_trace) {{
        Verilated::traceEverOn(true);
        tfp = new VerilatedVcdC;
        dut->trace(tfp, 99);
        tfp->open("{mod_name}_waveform.vcd");
    }}

    (void)trace_file_path;
    // TODO: Drive DUT cycles, call dut->eval() and (if (tfp) tfp->dump(sim_time)), and log trace_file_path.
    if (tfp) {{
        dut->eval();
        tfp->dump(0);
        tfp->close();
        delete tfp;
    }}
    delete dut;

    std::cout << "========================================================\\n";
    std::cout << " {mod_name} Layered Black-Box DV Summary\\n";
    std::cout << "--------------------------------------------------------\\n";
    std::cout << " Test Seed               : 0x" << std::hex << std::uppercase << std::setw(8) << std::setfill('0') << seed
              << std::dec << std::nouppercase << " (" << seed << ")\\n";
    std::cout << " Trace File              : verif/{doc.get('category')}/{mod_name}/{mod_name}.trace\\n";
    std::cout << "========================================================\\n";
    return 0;
}}
"""
    out_path.write_text(template, encoding="utf-8")
    rel_out = out_path.relative_to(PROJECT_ROOT) if out_path.is_relative_to(PROJECT_ROOT) else out_path
    print(f"[OK] Scaffolded layered C++ testbench at: {rel_out}")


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

    mod_dir = get_module_verif_dir(doc)
    tb_path = Path(args.tb).resolve() if args.tb else (mod_dir / f"{mod_name}_tb.cpp")
    if not tb_path.exists():
        print(f"[ERROR] Testbench file not found: {tb_path}", file=sys.stderr)
        sys.exit(1)

    build_dir = mod_dir / "build"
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
        print(f"[ERROR] Could not resolve RTL sources for '{mod_name}' from documentation DB.", file=sys.stderr)
        sys.exit(1)

    _, needs_wrapper = expand_effective_ports(doc)
    top_module = mod_name
    extra_sv = []
    if needs_wrapper:
        wrap_file = build_dir / f"{mod_name}_dv_top.sv"
        top_module = generate_sv_wrapper(doc, wrap_file)
        extra_sv.append(str(wrap_file))

    prefix = f"V{mod_name}_dv"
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

    print(f"[DV-BUILD] Compiling Verilator model for '{mod_name}' ({tb_path.relative_to(PROJECT_ROOT)})...")
    proc = subprocess.run(
        verilator_cmd,
        cwd=str(PROJECT_ROOT),
        capture_output=True,
        text=True,
    )

    if proc.returncode != 0:
        print("[DV-BUILD] Compilation FAILED (RTL source snippets redacted per guardrail):", file=sys.stderr)
        if proc.stdout:
            print(redact_rtl_snippets(proc.stdout), file=sys.stderr)
        if proc.stderr:
            print(redact_rtl_snippets(proc.stderr), file=sys.stderr)
        sys.exit(proc.returncode)

    exe_path = build_dir / prefix
    if not exe_path.exists():
        print(f"[ERROR] Expected simulation binary not found at {exe_path}", file=sys.stderr)
        sys.exit(1)

    if args.seed is not None:
        try:
            seed_val = int(str(args.seed), 0) & 0xFFFFFFFF
        except ValueError:
            print(f"[ERROR] Invalid --seed value '{args.seed}'. Use decimal or 0x hex.", file=sys.stderr)
            sys.exit(1)
        seed_hex = f"0x{seed_val:08X}"
        print(f"[DV-SEED] Using user-specified seed: {seed_hex} ({seed_val})")
    else:
        seed_val = secrets.randbits(32) or 1
        seed_hex = f"0x{seed_val:08X}"
        print(f"[DV-SEED] Generated random seed: {seed_hex} ({seed_val}) -> Re-run with `--seed {seed_hex}` to reproduce")

    trace_file_path = mod_dir / f"{mod_name}.trace"
    sim_cmd = [str(exe_path), "--seed", seed_hex, "--trace-file", str(trace_file_path)]
    if args.trace:
        sim_cmd.append("--trace")

    print(f"[DV-SIM] Running simulation for '{mod_name}' (timeout={args.timeout}s)...")
    try:
        sim_proc = subprocess.run(
            sim_cmd,
            cwd=str(build_dir),
            capture_output=True,
            text=True,
            timeout=args.timeout,
        )
    except subprocess.TimeoutExpired:
        print(f"[DV-SIM] TIMEOUT: Simulation exceeded {args.timeout} seconds (possible infinite FSM/stall loop).", file=sys.stderr)
        sys.exit(124)

    clean_stdout = redact_rtl_snippets(sim_proc.stdout) if sim_proc.stdout else ""
    clean_stderr = redact_rtl_snippets(sim_proc.stderr) if sim_proc.stderr else ""

    sim_log_path = build_dir / "sim.log"
    sim_log_path.write_text(clean_stdout + ("\n" + clean_stderr if clean_stderr else ""), encoding="utf-8")

    if clean_stdout:
        print(clean_stdout, end="" if clean_stdout.endswith("\n") else "\n")
    if clean_stderr:
        print(clean_stderr, file=sys.stderr, end="" if clean_stderr.endswith("\n") else "\n")

    if trace_file_path.exists():
        print(f"[DV-TRACE-LOG] Cycle-by-cycle I/O trace saved to: {trace_file_path.relative_to(PROJECT_ROOT)}")
    print(f"[DV-LOG] Simulation log saved to: {sim_log_path.relative_to(PROJECT_ROOT)}")
    if args.trace:
        vcds = sorted(build_dir.glob("*.vcd"))
        if vcds:
            vcd_src = vcds[0]
            rel_vcd = vcd_src.relative_to(PROJECT_ROOT) if vcd_src.is_relative_to(PROJECT_ROOT) else vcd_src
            print(f"[DV-VCD] Waveform saved to: {rel_vcd}")
            if getattr(args, "vcd_out", None):
                dest = Path(args.vcd_out).expanduser().resolve()
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(vcd_src, dest)
                rel_dest = dest.relative_to(PROJECT_ROOT) if dest.is_relative_to(PROJECT_ROOT) else dest
                print(f"[DV-VCD] Waveform copied to: {rel_dest}")
        else:
            print(f"[DV-VCD] Warning: --trace was enabled, but no .vcd file was generated in {build_dir.relative_to(PROJECT_ROOT)}.", file=sys.stderr)

    sys.exit(sim_proc.returncode)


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

    p_run = sub.add_parser("run", help="Compile and run C++ Verilator testbench for a documented module")
    p_run.add_argument("module", help="Target module name")
    p_run.add_argument("--tb", help="Path to C++ testbench file (default: verif/<Stage>/<Module>/<Module>_tb.cpp)")
    p_run.add_argument("--seed", help="32-bit random seed (decimal or 0x hex) for reproducible instruction sequences")
    p_run.add_argument("--trace", "--vcd", dest="trace", action="store_true", help="Enable VCD waveform generation (--trace / --vcd)")
    p_run.add_argument("--vcd-out", default=None, help="Optional destination path to copy the generated .vcd waveform")
    p_run.add_argument("--timeout", type=int, default=30, help="Simulation runtime timeout in seconds (default: 30)")

    args = parser.parse_args()
    if args.subcommand == "list":
        cmd_list(args)
    elif args.subcommand == "spec":
        cmd_spec(args)
    elif args.subcommand == "scaffold":
        cmd_scaffold(args)
    elif args.subcommand == "run":
        cmd_run(args)


if __name__ == "__main__":
    main()
