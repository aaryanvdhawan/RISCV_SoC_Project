#!/usr/bin/env python3
"""
sv_doc_manager.py - Incremental SystemVerilog Documentation & Single-PDF Compiler

Subcommands:
  status                                  Show documentation status for all SV modules/interfaces.
  sync [targets...] [--all|--modified]    Extract/refresh SV structure (ports, params, FSMs, hierarchy)
                                          for target module names or .sv files while preserving
                                          existing semantic descriptions and printing structural deltas.
  check [targets...] [--all] [--stamp]    Verify DV-readiness (SHA freshness + 100% semantic coverage)
                                          and optionally stamp `documented_sha256` after doc edits.
  show <module_or_file>                   Print the JSON documentation path and current contents for a module.
  render [--output <pdf_path>]            Compile all documented modules in docs/rtl_docs_db/ into a single
                                          bookmarked, hyperlinked PDF grouped by RTL directory.
"""

import argparse
import datetime
import hashlib
import json
import os
import re
import sys
import zlib
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


# ============================================================================
# Project Path Resolution
# ============================================================================

def find_project_root() -> Path:
    """Dynamically locate repository root containing `rtl/`."""
    script_path = Path(__file__).resolve()
    cwd = Path.cwd().resolve()
    candidates = [cwd, *script_path.parents, *cwd.parents]
    for base in [cwd, *script_path.parents]:
        for sub in (base, *([p for p in base.iterdir() if p.is_dir() and not p.name.startswith(".")] if base.exists() else [])):
            if sub not in candidates:
                candidates.append(sub)
    for candidate in candidates:
        if (candidate / "rtl").is_dir():
            return candidate
    return cwd


PROJECT_ROOT = find_project_root()
RTL_ROOT = PROJECT_ROOT / "rtl"
DB_ROOT = PROJECT_ROOT / "docs" / "rtl_docs_db"
DEFAULT_PDF_PATH = PROJECT_ROOT / "docs" / "RTL_Documentation.pdf"

CATEGORY_ORDER = [
    "Top_Level",
    "Fetch",
    "Decode",
    "Rename",
    "Issue",
    "Execute",
    "Memory",
    "Commit",
    "Other",
]

CATEGORY_DESCRIPTIONS = {
    "Top_Level": "SoC integration, top-level CPU pipeline, hazard control, interconnect, and bus interfaces.",
    "Fetch": "Instruction fetch stage, branch prediction, fetch buffer, and L1 instruction cache subsystem.",
    "Decode": "Instruction decode, control unit, immediate sign extension, and legacy register files.",
    "Rename": "Out-of-order register renaming, speculative/architected RAT, branch checkpoints, and free lists.",
    "Issue": "Out-of-order distributed issue queues, wakeup, and age-ordered select logic.",
    "Execute": "Physical register files, ALU/RV32M clusters, and decomposed floating-point execution cluster.",
    "Memory": "Load-store queue, L1/L2 caches, Sv32 TLBs, and hardware page table walker.",
    "Commit": "Reorder buffer (ROB), in-order retirement, and precise exception/CSR serialization.",
    "Other": "Auxiliary memory models, peripherals, and support modules.",
}


# ============================================================================
# SystemVerilog Source Parser
# ============================================================================

SV_KEYWORDS = {
    "module", "endmodule", "interface", "endinterface", "package", "endpackage",
    "always", "always_comb", "always_ff", "always_latch", "assign", "begin", "end",
    "case", "casex", "casez", "endcase", "default", "if", "else", "for", "while",
    "repeat", "forever", "function", "endfunction", "task", "endtask", "generate",
    "endgenerate", "genvar", "initial", "localparam", "parameter", "typedef",
    "struct", "enum", "union", "packed", "logic", "wire", "reg", "bit", "int",
    "integer", "real", "time", "input", "output", "inout", "ref", "modport",
    "posedge", "negedge", "or", "and", "not", "xor", "nand", "nor", "xnor",
    "return", "break", "continue", "signed", "unsigned", "void", "string",
}


def strip_comments_keep_lines(text: str) -> str:
    """Remove /* ... */ and // ... comments while preserving line count."""
    def repl_block(match: re.Match) -> str:
        s = match.group(0)
        return "\n" * s.count("\n")

    no_block = re.sub(r"/\*.*?\*/", repl_block, text, flags=re.DOTALL)
    lines = []
    for line in no_block.splitlines():
        idx = line.find("//")
        if idx != -1:
            lines.append(line[:idx])
        else:
            lines.append(line)
    return "\n".join(lines)


def sha256_text(text: str) -> str:
    norm = "\n".join(line.rstrip() for line in text.strip().splitlines())
    return hashlib.sha256(norm.encode("utf-8")).hexdigest()


def split_top_level_commas(text: str) -> List[str]:
    """Split string by commas that are not nested inside (), [], or {}."""
    items = []
    buf = []
    depth = 0
    for ch in text:
        if ch in "([{":
            depth += 1
            buf.append(ch)
        elif ch in ")]}":
            depth = max(0, depth - 1)
            buf.append(ch)
        elif ch == "," and depth == 0:
            items.append("".join(buf))
            buf = []
        else:
            buf.append(ch)
    if buf:
        items.append("".join(buf))
    return items


def extract_balanced_parens(text: str, start_idx: int, open_ch: str = "(", close_ch: str = ")") -> Tuple[str, int]:
    """Given index at or before open_ch, return (inner_text, index_after_close_ch)."""
    pos = text.find(open_ch, start_idx)
    if pos == -1:
        return "", start_idx
    depth = 0
    for i in range(pos, len(text)):
        if text[i] == open_ch:
            depth += 1
        elif text[i] == close_ch:
            depth -= 1
            if depth == 0:
                return text[pos + 1 : i], i + 1
    return text[pos + 1 :], len(text)


def parse_typedefs(raw_text: str) -> List[Dict[str, Any]]:
    """Extract typedef struct and typedef enum declarations, preserving inline // comments."""
    results = []
    masked = strip_comments_same_len(raw_text)
    pattern = re.compile(
        r"typedef\s+(enum|struct)\s+([^\{;]*)\{(.*?)\}\s*([A-Za-z_][A-Za-z0-9_]*)\s*;",
        re.DOTALL,
    )
    for m in pattern.finditer(masked):
        kind = m.group(1).strip()
        qualifiers = " ".join(m.group(2).split())
        raw_body = raw_text[m.start(3) : m.end(3)]
        clean_body = m.group(3).strip()
        name = m.group(4).strip()

        # Capture inline // comments keyed by line text before //
        member_comments: Dict[str, str] = {}
        for line in raw_body.splitlines():
            if "//" in line:
                code_part, comment_part = line.split("//", 1)
                comment_str = comment_part.strip().strip("-").strip()
                if comment_str and code_part.strip():
                    for tok in re.findall(r"\b[A-Za-z_][A-Za-z0-9_]*\b", code_part):
                        member_comments.setdefault(tok, comment_str)

        # Also check trailing inline comment on the closing `} name; // ...` line
        tail_end = raw_text.find("\n", m.end())
        tail_line = raw_text[m.end() : tail_end if tail_end != -1 else len(raw_text)]
        td_comment = ""
        if "//" in tail_line:
            td_comment = tail_line.split("//", 1)[1].strip().strip("-").strip()

        if kind == "enum":
            members = [x.strip() for x in split_top_level_commas(clean_body) if x.strip()]
            definition = f"enum {qualifiers} {{ {', '.join(members)} }}".replace("  ", " ")
        else:
            fields = [
                " ".join(f.strip().split()) + ";"
                for f in clean_body.split(";")
                if f.strip()
            ]
            definition = f"struct {qualifiers} {{ {' '.join(fields)} }}".replace("  ", " ")
        results.append(
            {
                "name": name,
                "kind": kind,
                "definition": definition,
                "members": members if kind == "enum" else fields,
                "member_comments": member_comments,
                "description": td_comment,
            }
        )
    return results


def _extract_inline_comments_by_ident(raw_text: str) -> Dict[str, str]:
    """Map identifiers on lines with trailing // comments to their comment text."""
    comments: Dict[str, str] = {}
    for line in raw_text.splitlines():
        if "//" in line:
            code_part, comment_part = line.split("//", 1)
            comment_str = comment_part.strip().strip("-").strip()
            if comment_str and code_part.strip():
                for tok in re.findall(r"\b[A-Za-z_][A-Za-z0-9_]*\b", code_part):
                    comments.setdefault(tok, comment_str)
    return comments


def parse_header_parameters(param_block: str) -> List[Dict[str, str]]:
    """Parse #(parameter ...) header block, preserving inline // comments."""
    if not param_block.strip():
        return []
    inline_comments = _extract_inline_comments_by_ident(param_block)
    clean = strip_comments_keep_lines(param_block)
    items = split_top_level_commas(clean)
    params = []
    for item in items:
        s = " ".join(item.strip().split())
        if not s:
            continue
        s = re.sub(r"^(parameter|localparam)\s+", "", s)
        if "=" in s:
            lhs, default_val = s.split("=", 1)
            lhs = lhs.strip()
            default_val = default_val.strip()
        else:
            lhs = s
            default_val = ""
        tokens = lhs.split()
        name = tokens[-1]
        ptype = " ".join(tokens[:-1]) if len(tokens) > 1 else "int/untyped"
        params.append(
            {
                "name": name,
                "kind": "parameter",
                "type": ptype,
                "default": default_val,
                "description": inline_comments.get(name, ""),
            }
        )
    return params


def parse_body_localparams(body_raw: str) -> List[Dict[str, str]]:
    """Parse localparam and body-level parameter statements, preserving inline // comments."""
    inline_comments = _extract_inline_comments_by_ident(body_raw)
    body_clean = strip_comments_keep_lines(body_raw)
    params = []
    pattern = re.compile(r"\b(localparam|parameter)\s+([^;]+);")
    for m in pattern.finditer(body_clean):
        kind = m.group(1)
        expr = " ".join(m.group(2).strip().split())
        for part in split_top_level_commas(expr):
            p = part.strip()
            if "=" not in p:
                continue
            lhs, val = p.split("=", 1)
            tokens = lhs.strip().split()
            name = tokens[-1]
            ptype = " ".join(tokens[:-1]) if len(tokens) > 1 else "implicit"
            params.append(
                {
                    "name": name,
                    "kind": kind,
                    "type": ptype,
                    "default": val.strip(),
                    "description": inline_comments.get(name, ""),
                }
            )
    return params


def parse_ports(port_block: str) -> List[Dict[str, str]]:
    """Parse SystemVerilog ANSI port header into structured port records."""
    if not port_block.strip():
        return []

    # Preserve inline comments by attaching them before stripping
    inline_comments: Dict[int, str] = {}
    raw_lines = port_block.splitlines()
    cleaned_lines = []
    for idx, line in enumerate(raw_lines):
        if "//" in line:
            code_part, comment_part = line.split("//", 1)
            comment_str = comment_part.strip().strip("-").strip()
            if comment_str and code_part.strip():
                inline_comments[idx] = comment_str
            cleaned_lines.append(code_part)
        else:
            cleaned_lines.append(line)

    # Strip simulation-only port blocks (`ifdef SIMULATION ... `endif) so
    # synthesizable hardware documentation reflects the exact ASIC port list.
    joined = "\n".join(cleaned_lines)
    joined = re.sub(r"`ifdef\s+SIMULATION\b.*?`endif", "", joined, flags=re.DOTALL)
    items = split_top_level_commas(joined)

    ports: List[Dict[str, str]] = []
    last_dir = "input"
    last_type = "logic"
    last_width = "1"

    for raw_item in items:
        s = " ".join(raw_item.strip().split())
        if not s:
            continue

        # Check if this is an interface modport like `axi4_if.master ext_mainmem_bus`
        if_match = re.match(r"^([A-Za-z_][A-Za-z0-9_]*\.[A-Za-z_][A-Za-z0-9_]*)\s+([A-Za-z_][A-Za-z0-9_]*)$", s)
        if if_match:
            if_type, pname = if_match.groups()
            ports.append(
                {
                    "name": pname,
                    "direction": "interface",
                    "type": if_type,
                    "width": "bus",
                    "description": "",
                }
            )
            continue

        dir_match = re.match(r"^(input|output|inout)\b\s*(.*)$", s)
        if dir_match:
            direction = dir_match.group(1)
            rest = dir_match.group(2).strip()
            last_dir = direction

            # Extract packed dimensions e.g. [31:0]
            # Wait: could have wire/logic/reg/signed or custom struct type (e.g. fp_data_t)
            type_tokens = []
            dims = []
            tokens = re.findall(r"\[[^\]]+\]|[A-Za-z_][A-Za-z0-9_]*", rest)
            if not tokens:
                continue

            port_name = tokens[-1]
            prefix_tokens = tokens[:-1]
            # Check if there is an unpacked array dimension after the port name
            unpacked_dim = ""
            if len(tokens) >= 2 and tokens[-1].startswith("["):
                unpacked_dim = tokens[-1]
                port_name = tokens[-2]
                prefix_tokens = tokens[:-2]

            for tok in prefix_tokens:
                if tok.startswith("["):
                    dims.append(tok)
                else:
                    type_tokens.append(tok)

            base_type = " ".join(type_tokens) if type_tokens else "logic"
            width_str = "".join(dims) + (f" {unpacked_dim}" if unpacked_dim else "")
            if not width_str:
                width_str = "1" if base_type in ("logic", "wire", "reg", "bit") else base_type

            last_type = base_type
            last_width = width_str

            ports.append(
                {
                    "name": port_name,
                    "direction": direction,
                    "type": base_type,
                    "width": width_str,
                    "description": "",
                }
            )
        else:
            # Continuation port on same declaration e.g. `input logic clk, reset, start`
            tokens = re.findall(r"\[[^\]]+\]|[A-Za-z_][A-Za-z0-9_]*", s)
            if len(tokens) == 1:
                ports.append(
                    {
                        "name": tokens[0],
                        "direction": last_dir,
                        "type": last_type,
                        "width": last_width,
                        "description": "",
                    }
                )
            elif len(tokens) >= 2:
                # Could be custom type without input/output keyword or array
                ports.append(
                    {
                        "name": tokens[-1],
                        "direction": last_dir,
                        "type": " ".join(tokens[:-1]),
                        "width": last_width,
                        "description": "",
                    }
                )

    # Match inline comments to port names found on those lines
    for idx, comment in inline_comments.items():
        line_code = cleaned_lines[idx]
        for port in ports:
            if re.search(rf"\b{re.escape(port['name'])}\b", line_code) and not port["description"]:
                port["description"] = comment

    return ports


def parse_interface_signals_as_ports(body_clean: str) -> List[Dict[str, str]]:
    """For an SV interface (e.g. axi4_if), extract internal channel signals and modports."""
    ports: List[Dict[str, str]] = []
    for m in re.finditer(r"\blogic\s*(\[[^\]]+\])?\s*([A-Za-z_][A-Za-z0-9_,\s]*);", body_clean):
        width = m.group(1) if m.group(1) else "1"
        names = [n.strip() for n in m.group(2).split(",") if n.strip()]
        for name in names:
            ports.append(
                {
                    "name": name,
                    "direction": "channel",
                    "type": "logic",
                    "width": width,
                    "description": "",
                }
            )
    return ports


def extract_fsms(typedefs: List[Dict[str, Any]], body_clean: str) -> List[Dict[str, Any]]:
    """Detect FSM enum typedefs and extract state transition skeletons."""
    fsms = []
    for td in typedefs:
        if td["kind"] == "enum":
            m_comments = td.get("member_comments", {})
            states = []
            for idx, member in enumerate(td.get("members", [])):
                if "=" in member:
                    sname, sval = [x.strip() for x in member.split("=", 1)]
                else:
                    sname, sval = member.strip(), str(idx)
                states.append(
                    {
                        "name": sname,
                        "encoding": sval,
                        "behavior": m_comments.get(sname, ""),
                        "transitions": "",
                    }
                )
            fsms.append(
                {
                    "name": td["name"],
                    "state_enum": td["definition"],
                    "summary": td.get("description", ""),
                    "states": states,
                }
            )
    return fsms


def find_submodules(body_clean: str, known_modules: set, self_name: str) -> List[Dict[str, str]]:
    """Find instantiations of other modules/interfaces inside body_clean."""
    submodules = []
    seen = set()
    canon_map = {m.lower(): m for m in known_modules}
    # Match `<ModuleType> #(...) <inst_name> (` or `<ModuleType> <inst_name> (`
    pattern = re.compile(
        r"\b([A-Za-z_][A-Za-z0-9_]*)\s*(?:#\s*\((?:[^()]*|\([^()]*\))*\)\s*)?([A-Za-z_][A-Za-z0-9_]*)\s*\(",
        re.DOTALL,
    )
    for m in pattern.finditer(body_clean):
        raw_mod_type = m.group(1)
        inst_name = m.group(2)
        if raw_mod_type in SV_KEYWORDS or inst_name in SV_KEYWORDS or raw_mod_type.lower() == self_name.lower():
            continue
        if known_modules:
            if raw_mod_type.lower() not in canon_map:
                continue
            mod_type = canon_map[raw_mod_type.lower()]
        else:
            mod_type = raw_mod_type
        key = (mod_type, inst_name)
        if key not in seen:
            seen.add(key)
            submodules.append(
                {
                    "module_type": mod_type,
                    "instance_name": inst_name,
                    "description": "",
                }
            )
    return submodules


def strip_comments_same_len(text: str) -> str:
    """Replace /* ... */ and // ... comments with spaces (preserving newlines and offsets)."""
    def repl_block(match: re.Match) -> str:
        return "".join("\n" if ch == "\n" else " " for ch in match.group(0))

    no_block = re.sub(r"/\*.*?\*/", repl_block, text, flags=re.DOTALL)
    return re.sub(r"//[^\n]*", lambda m: " " * len(m.group(0)), no_block)


def parse_sv_file(
    sv_path: Path,
    known_modules: Optional[set] = None,
    package_typedefs: Optional[Dict[str, List[Dict[str, str]]]] = None,
) -> List[Dict[str, Any]]:
    """Parse all modules and interfaces inside a single .sv file."""
    raw_text = sv_path.read_text(encoding="utf-8", errors="replace")
    clean_text = strip_comments_keep_lines(raw_text)
    masked_text = strip_comments_same_len(raw_text)
    file_sha = sha256_text(raw_text)
    rel_path = str(sv_path.resolve().relative_to(PROJECT_ROOT))
    parts = Path(rel_path).parts
    category = parts[1] if len(parts) >= 3 and parts[0] == "rtl" else "Other"

    # File-level typedefs outside modules (e.g. fp_data_t)
    first_mod_match = re.search(r"\b(module|interface)\s+[A-Za-z_]", masked_text)
    preamble_raw = raw_text[: first_mod_match.start()] if first_mod_match else ""
    file_typedefs = parse_typedefs(preamble_raw)

    units: List[Dict[str, Any]] = []
    block_pattern = re.compile(
        r"\b(module|interface)\s+([A-Za-z_][A-Za-z0-9_]*)(.*?)\b(endmodule|endinterface)\b",
        re.DOTALL,
    )

    for m in block_pattern.finditer(masked_text):
        unit_kind = m.group(1)
        unit_name = m.group(2)
        raw_block = raw_text[m.start() : m.end()]
        unit_sha = sha256_text(raw_block)

        clean_block = strip_comments_keep_lines(raw_block)
        masked_block = masked_text[m.start() : m.end()]
        # Locate header inside raw_block and masked_block
        header_Search_start = len(unit_kind) + 1 + len(unit_name)
        pos_in_raw = header_Search_start

        # Skip any SystemVerilog package import clauses in the module header (e.g. `import fp_pkg::*;`)
        imported_pkgs: List[str] = []
        while True:
            imp_match = re.match(r"^\s*import\s+([A-Za-z_][A-Za-z0-9_]*)::[^;]+;", masked_block[pos_in_raw:])
            if not imp_match:
                break
            imported_pkgs.append(imp_match.group(1))
            pos_in_raw += imp_match.end()

        # Check for #(...) parameter list
        param_block = ""
        port_block = ""
        hash_match = re.match(r"^\s*#\s*\(", masked_block[pos_in_raw:])
        if hash_match:
            param_block, pos_in_raw = extract_balanced_parens(raw_block, pos_in_raw, "(", ")")

        # Now find port list (...) before semicolon
        semi_pos = masked_block.find(";", pos_in_raw)
        paren_pos = masked_block.find("(", pos_in_raw)
        if paren_pos != -1 and (semi_pos == -1 or paren_pos < semi_pos):
            port_block, after_ports = extract_balanced_parens(raw_block, paren_pos, "(", ")")
            body_start = masked_block.find(";", after_ports) + 1
        else:
            body_start = semi_pos + 1 if semi_pos != -1 else pos_in_raw

        body_raw = raw_block[body_start:]
        body_clean = strip_comments_keep_lines(body_raw)

        # Also check for body-level `import pkg::*;` statements
        for bm in re.finditer(r"\bimport\s+([A-Za-z_][A-Za-z0-9_]*)::", body_clean):
            if bm.group(1) not in imported_pkgs:
                imported_pkgs.append(bm.group(1))

        header_params = parse_header_parameters(param_block)
        body_params = parse_body_localparams(body_raw)
        all_params = header_params + body_params

        imported_typedefs: List[Dict[str, str]] = []
        if package_typedefs:
            seen_td_names = {td["name"] for td in file_typedefs}
            for pkg in imported_pkgs:
                for td in package_typedefs.get(pkg, []):
                    if td["name"] not in seen_td_names and re.search(rf"\b{re.escape(td['name'])}\b", clean_block):
                        imported_typedefs.append(dict(td))
                        seen_td_names.add(td["name"])

        unit_typedefs = file_typedefs + imported_typedefs + parse_typedefs(body_raw)
        ports = parse_ports(port_block)
        if unit_kind == "interface" and not ports:
            ports = parse_interface_signals_as_ports(body_clean)

        fsms = extract_fsms(unit_typedefs, body_clean)
        submodules = find_submodules(body_clean, known_modules or set(), unit_name)

        units.append(
            {
                "module_name": unit_name,
                "unit_kind": unit_kind,
                "category": category,
                "source_file": rel_path,
                "file_sha256": file_sha,
                "module_sha256": unit_sha,
                "last_updated": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%d %H:%M UTC"),
                "overview": "",
                "hierarchy": {
                    "instantiated_by": [],
                    "submodules": submodules,
                },
                "parameters": all_params,
                "custom_types": [
                    {
                        "name": td["name"],
                        "kind": td["kind"],
                        "definition": td["definition"],
                        "description": td["description"],
                    }
                    for td in unit_typedefs
                ],
                "ports": ports,
                "state_machines": fsms,
                "datapath_and_logic": [],
            }
        )

    return units


def discover_all_sv_units() -> Tuple[List[Dict[str, Any]], Dict[str, List[Dict[str, str]]]]:
    """Scan all .sv files in RTL_ROOT, resolve cross-module hierarchy, and return all parsed units."""
    sv_files = sorted(RTL_ROOT.rglob("*.sv"))
    # Pass 1: collect all module/interface names and package typedefs
    known_names = set()
    package_typedefs: Dict[str, List[Dict[str, str]]] = {}
    pkg_pattern = re.compile(r"\bpackage\s+([A-Za-z_][A-Za-z0-9_]*)\s*;(.*?)\bendpackage\b", re.DOTALL)
    for f in sv_files:
        raw = f.read_text(encoding="utf-8", errors="replace")
        masked = strip_comments_same_len(raw)
        for m in re.finditer(r"\b(?:module|interface)\s+([A-Za-z_][A-Za-z0-9_]*)", masked):
            known_names.add(m.group(1))
        for pm in pkg_pattern.finditer(masked):
            pkg_name = pm.group(1)
            package_typedefs[pkg_name] = parse_typedefs(raw[pm.start(2) : pm.end(2)])

    # Pass 2: parse each unit with known_names and package_typedefs
    all_units: List[Dict[str, Any]] = []
    for f in sv_files:
        all_units.extend(parse_sv_file(f, known_names, package_typedefs))

    # Build reverse hierarchy (`instantiated_by`)
    instantiated_by: Dict[str, List[Dict[str, str]]] = {u["module_name"]: [] for u in all_units}
    for u in all_units:
        parent = u["module_name"]
        for sub in u["hierarchy"]["submodules"]:
            child = sub["module_type"]
            if child in instantiated_by:
                instantiated_by[child].append(
                    {
                        "parent_module": parent,
                        "instance_name": sub["instance_name"],
                    }
                )

    for u in all_units:
        u["hierarchy"]["instantiated_by"] = instantiated_by.get(u["module_name"], [])

    return all_units, instantiated_by


# ============================================================================
# Database Merge & Persistence
# ============================================================================

def get_db_path(category: str, module_name: str) -> Path:
    return DB_ROOT / category / f"{module_name}.json"


def get_documented_sha(doc: Dict[str, Any]) -> str:
    """Return the semantic documentation SHA stamp (backward-compatible with legacy JSONs)."""
    if "documented_sha256" in doc:
        return doc.get("documented_sha256") or ""
    # Legacy JSONs without documented_sha256 treat module_sha256 as documented if populated
    return doc.get("module_sha256", "") if is_unit_fully_documented(doc) else ""


def merge_unit_with_existing(parsed: Dict[str, Any], existing: Dict[str, Any]) -> Dict[str, Any]:
    """Merge newly extracted SV structural info with existing semantic documentation.

    Preserves `documented_sha256` from the existing record when the SV module SHA changed,
    so `status` and `check` continue to flag stale semantic docs until explicitly stamped.
    """
    merged = dict(parsed)
    old_doc_sha = get_documented_sha(existing)
    if old_doc_sha:
        merged["documented_sha256"] = old_doc_sha
    else:
        merged["documented_sha256"] = ""

    if existing.get("overview"):
        merged["overview"] = existing["overview"]

    # Merge submodule descriptions
    old_subs = {
        (s.get("module_type", ""), s.get("instance_name", "")): s.get("description", "")
        for s in existing.get("hierarchy", {}).get("submodules", [])
    }
    for sub in merged["hierarchy"]["submodules"]:
        key = (sub["module_type"], sub["instance_name"])
        if old_subs.get(key):
            sub["description"] = old_subs[key]

    # Merge parameter descriptions
    old_params = {p["name"]: p.get("description", "") for p in existing.get("parameters", [])}
    for p in merged["parameters"]:
        if old_params.get(p["name"]):
            p["description"] = old_params[p["name"]]

    # Merge custom type descriptions
    old_types = {t["name"]: t.get("description", "") for t in existing.get("custom_types", [])}
    for t in merged["custom_types"]:
        if old_types.get(t["name"]):
            t["description"] = old_types[t["name"]]

    # Merge port descriptions
    old_ports = {p["name"]: p.get("description", "") for p in existing.get("ports", [])}
    for p in merged["ports"]:
        if old_ports.get(p["name"]):
            p["description"] = old_ports[p["name"]]

    # Merge state machines
    old_fsms = {f["name"]: f for f in existing.get("state_machines", [])}
    for fsm in merged["state_machines"]:
        old_fsm = old_fsms.get(fsm["name"])
        if old_fsm:
            if old_fsm.get("summary"):
                fsm["summary"] = old_fsm["summary"]
            old_states = {s["name"]: s for s in old_fsm.get("states", [])}
            for st in fsm["states"]:
                ost = old_states.get(st["name"])
                if ost:
                    st["behavior"] = ost.get("behavior", st["behavior"])
                    st["transitions"] = ost.get("transitions", st["transitions"])

    # If module had manually added FSMs not from typedef enum (e.g. localparam states), preserve them
    parsed_fsm_names = {f["name"] for f in merged["state_machines"]}
    for old_fsm in existing.get("state_machines", []):
        if old_fsm["name"] not in parsed_fsm_names:
            merged["state_machines"].append(old_fsm)

    # Preserve datapath_and_logic sections and detailed_operation
    if existing.get("detailed_operation"):
        merged["detailed_operation"] = existing["detailed_operation"]
    if existing.get("datapath_and_logic"):
        merged["datapath_and_logic"] = existing["datapath_and_logic"]

    return merged


def compute_structural_delta(old_doc: Optional[Dict[str, Any]], new_doc: Dict[str, Any]) -> List[str]:
    """Return a compact list of structural changes (+/-/changed ports, params, types, FSM states)."""
    if old_doc is None:
        return [
            f"new({len(new_doc.get('ports', []))} ports, "
            f"{len(new_doc.get('parameters', []))} params, "
            f"{len(new_doc.get('state_machines', []))} fsms)"
        ]
    changes: List[str] = []

    def _diff_named(label: str, old_list: List[Dict[str, Any]], new_list: List[Dict[str, Any]], sig_keys: Tuple[str, ...]) -> None:
        old_map = {x["name"]: x for x in old_list}
        new_map = {x["name"]: x for x in new_list}
        for name in new_map:
            if name not in old_map:
                changes.append(f"+{label}:{name}")
            else:
                for k in sig_keys:
                    if old_map[name].get(k) != new_map[name].get(k):
                        changes.append(f"~{label}:{name}({k}:{old_map[name].get(k)}->{new_map[name].get(k)})")
        for name in old_map:
            if name not in new_map:
                changes.append(f"-{label}:{name}")

    _diff_named("port", old_doc.get("ports", []), new_doc.get("ports", []), ("direction", "type", "width"))
    _diff_named("param", old_doc.get("parameters", []), new_doc.get("parameters", []), ("default", "type"))
    _diff_named("type", old_doc.get("custom_types", []), new_doc.get("custom_types", []), ("definition",))

    old_states = {
        f"{f['name']}.{s['name']}"
        for f in old_doc.get("state_machines", [])
        for s in f.get("states", [])
    }
    new_states = {
        f"{f['name']}.{s['name']}"
        for f in new_doc.get("state_machines", [])
        for s in f.get("states", [])
    }
    for st in sorted(new_states - old_states):
        changes.append(f"+state:{st}")
    for st in sorted(old_states - new_states):
        changes.append(f"-state:{st}")

    return changes


def collect_missing_semantic_fields(doc: Dict[str, Any]) -> List[str]:
    """Return all missing or placeholder semantic documentation fields for DV-readiness checking."""
    missing: List[str] = []

    def _is_empty(val: Any) -> bool:
        s = str(val or "").strip()
        return not s or "TODO" in s.upper()

    if _is_empty(doc.get("overview")):
        missing.append("overview")
    for p in doc.get("ports", []):
        if _is_empty(p.get("description")):
            missing.append(f"port:{p['name']}")
    for p in doc.get("parameters", []):
        if _is_empty(p.get("description")):
            missing.append(f"param:{p['name']}")
    for t in doc.get("custom_types", []):
        if _is_empty(t.get("description")):
            missing.append(f"type:{t['name']}")
    for sub in doc.get("hierarchy", {}).get("submodules", []):
        if _is_empty(sub.get("description")):
            missing.append(f"submodule:{sub.get('instance_name', sub.get('module_type', '?'))}")
    for fsm in doc.get("state_machines", []):
        if _is_empty(fsm.get("summary")):
            missing.append(f"fsm:{fsm['name']}.summary")
        for st in fsm.get("states", []):
            if _is_empty(st.get("behavior")):
                missing.append(f"fsm:{fsm['name']}.{st['name']}.behavior")
            if _is_empty(st.get("transitions")):
                missing.append(f"fsm:{fsm['name']}.{st['name']}.transitions")
    if doc.get("unit_kind") != "interface" and not doc.get("datapath_and_logic"):
        missing.append("datapath_and_logic")
    return missing


def is_unit_fully_documented(doc: Dict[str, Any]) -> bool:
    """Check whether core semantic documentation fields have been populated."""
    if not doc.get("overview") or "TODO" in doc.get("overview", ""):
        return False
    ports = doc.get("ports", [])
    if ports and sum(1 for p in ports if p.get("description")) < max(1, len(ports) // 2):
        return False
    return True


def is_pdf_stale(pdf_path: Path = DEFAULT_PDF_PATH) -> Tuple[bool, str]:
    """Check whether the compiled PDF is missing or older than any JSON in DB_ROOT."""
    if not pdf_path.exists():
        return True, "not built yet"
    pdf_mtime = pdf_path.stat().st_mtime
    newest_json_mtime = 0.0
    if DB_ROOT.exists():
        for jpath in DB_ROOT.rglob("*.json"):
            newest_json_mtime = max(newest_json_mtime, jpath.stat().st_mtime)
    if newest_json_mtime > pdf_mtime:
        return True, "stale (JSON DB newer -- run 'render' when ready)"
    return False, "up-to-date"


# ============================================================================
# Pure-Python PDF 1.4 Layout & Rendering Engine (Zero External Dependencies)
# ============================================================================

# Standard Helvetica character widths (per 1000 units) for accurate line wrapping
HELVETICA_CHAR_WIDTHS = {
    " ": 278, "!": 278, '"': 355, "#": 556, "$": 556, "%": 889, "&": 667, "'": 191,
    "(": 333, ")": 333, "*": 389, "+": 584, ",": 278, "-": 333, ".": 278, "/": 278,
    "0": 556, "1": 556, "2": 556, "3": 556, "4": 556, "5": 556, "6": 556, "7": 556,
    "8": 556, "9": 556, ":": 278, ";": 278, "<": 584, "=": 584, ">": 584, "?": 556,
    "@": 1015, "A": 667, "B": 667, "C": 722, "D": 722, "E": 667, "F": 611, "G": 778,
    "H": 722, "I": 278, "J": 500, "K": 667, "L": 556, "M": 833, "N": 722, "O": 778,
    "P": 667, "Q": 778, "R": 722, "S": 667, "T": 611, "U": 722, "V": 667, "W": 944,
    "X": 667, "Y": 667, "Z": 611, "[": 278, "\\": 278, "]": 278, "^": 469, "_": 556,
    "`": 333, "a": 556, "b": 556, "c": 500, "d": 556, "e": 556, "f": 278, "g": 556,
    "h": 556, "i": 222, "j": 222, "k": 500, "l": 222, "m": 833, "n": 556, "o": 556,
    "p": 556, "q": 556, "r": 333, "s": 500, "t": 278, "u": 556, "v": 500, "w": 722,
    "x": 500, "y": 500, "z": 500, "{": 334, "|": 260, "}": 334, "~": 584,
}


def sanitize_pdf_text(text: str) -> str:
    """Convert Unicode punctuation to WinAnsi / standard ASCII equivalents and escape PDF specials."""
    replacements = {
        "\u2014": "--",
        "\u2013": "-",
        "\u2018": "'",
        "\u2019": "'",
        "\u201c": '"',
        "\u201d": '"',
        "\u2022": "*",
        "\u2192": "->",
        "\u2190": "<-",
        "\u2194": "<->",
        "\u2264": "<=",
        "\u2265": ">=",
        "\u2260": "!=",
        "\u00d7": "x",
    }
    for k, v in replacements.items():
        text = text.replace(k, v)
    return text.encode("latin-1", errors="replace").decode("latin-1")


def pdf_escape(text: str) -> str:
    s = sanitize_pdf_text(text)
    return s.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")


def measure_text_width(text: str, font_size: float, font: str = "F1") -> float:
    """Return accurate width in points for given font ('F1'=Helvetica, 'F2'=Bold, 'F3'=Oblique, 'F4'=Courier)."""
    s = sanitize_pdf_text(text)
    if font in ("F4", "F5"):
        return len(s) * 0.600 * font_size
    scale = 1.04 if font == "F2" else 1.0
    total = sum(HELVETICA_CHAR_WIDTHS.get(ch, 556) for ch in s)
    return (total / 1000.0) * font_size * scale


def wrap_text(text: str, max_width: float, font_size: float, font: str = "F1") -> List[str]:
    """Wrap text into lines that fit within max_width points."""
    if not text:
        return [""]
    paragraphs = str(text).splitlines() or [""]
    lines: List[str] = []
    for para in paragraphs:
        words = para.split(" ")
        current = ""
        for word in words:
            if not word and not current:
                continue
            candidate = f"{current} {word}".strip() if current else word
            if measure_text_width(candidate, font_size, font) <= max_width:
                current = candidate
            else:
                if current:
                    lines.append(current)
                # If single word is wider than max_width, break by characters
                if measure_text_width(word, font_size, font) > max_width:
                    chunk = ""
                    for ch in word:
                        if measure_text_width(chunk + ch, font_size, font) <= max_width:
                            chunk += ch
                        else:
                            if chunk:
                                lines.append(chunk)
                            chunk = ch
                    current = chunk
                else:
                    current = word
        lines.append(current)
    return lines if lines else [""]


class PDFDocumentBuilder:
    """Self-contained multi-page PDF 1.4 generator with bookmarks, clickable TOC links, and vector tables."""

    PAGE_W = 612.0  # US Letter width (8.5 in)
    PAGE_H = 792.0  # US Letter height (11 in)
    MARGIN_L = 46.0
    MARGIN_R = 46.0
    MARGIN_T = 52.0
    MARGIN_B = 50.0
    CONTENT_W = PAGE_W - MARGIN_L - MARGIN_R  # 520 pt

    def __init__(self, title: str, subtitle: str):
        self.title = title
        self.subtitle = subtitle
        self.pages_cmds: List[List[str]] = []
        self.page_links: List[List[Dict[str, Any]]] = []
        self.page_headers: List[str] = []
        self.anchors: Dict[str, Tuple[int, float]] = {}  # name -> (page_idx, y)
        self.outlines: List[Dict[str, Any]] = []  # Hierarchical bookmarks
        self.y = self.PAGE_H - self.MARGIN_T
        self.current_section_header = "RISC-V SoC RTL Documentation"
        self.new_page()

    @property
    def page_idx(self) -> int:
        return len(self.pages_cmds) - 1

    def new_page(self, section_header: Optional[str] = None) -> int:
        if section_header is not None:
            self.current_section_header = section_header
        self.pages_cmds.append([])
        self.page_links.append([])
        self.page_headers.append(self.current_section_header)
        self.y = self.PAGE_H - self.MARGIN_T
        return self.page_idx

    def ensure_space(self, height_needed: float) -> bool:
        """If less than height_needed remains on current page, start a new page and return True."""
        if self.y - height_needed < self.MARGIN_B:
            self.new_page()
            return True
        return False

    def emit(self, cmd: str) -> None:
        self.pages_cmds[-1].append(cmd)

    def add_anchor(self, name: str) -> None:
        self.anchors[name] = (self.page_idx, min(self.PAGE_H - 36.0, self.y + 14.0))

    def add_bookmark(self, title: str, anchor: str, level: int = 0) -> None:
        self.outlines.append({"title": title, "anchor": anchor, "level": level})

    def add_link_rect(self, x1: float, y1: float, x2: float, y2: float, target_anchor: str) -> None:
        self.page_links[-1].append(
            {"rect": (x1, y1, x2, y2), "anchor": target_anchor}
        )

    def draw_rect(
        self,
        x: float,
        y: float,
        w: float,
        h: float,
        fill_rgb: Optional[Tuple[float, float, float]] = None,
        stroke_rgb: Optional[Tuple[float, float, float]] = None,
        line_width: float = 0.5,
    ) -> None:
        cmds = ["q"]
        if fill_rgb is not None:
            cmds.append(f"{fill_rgb[0]:.3f} {fill_rgb[1]:.3f} {fill_rgb[2]:.3f} rg")
        if stroke_rgb is not None:
            cmds.append(f"{stroke_rgb[0]:.3f} {stroke_rgb[1]:.3f} {stroke_rgb[2]:.3f} RG")
            cmds.append(f"{line_width:.2f} w")
        op = "B" if (fill_rgb and stroke_rgb) else ("f" if fill_rgb else "S")
        cmds.append(f"{x:.2f} {y:.2f} {w:.2f} {h:.2f} re {op}")
        cmds.append("Q")
        self.emit(" ".join(cmds))

    def draw_line(
        self,
        x1: float,
        y1: float,
        x2: float,
        y2: float,
        rgb: Tuple[float, float, float] = (0.75, 0.78, 0.82),
        line_width: float = 0.6,
    ) -> None:
        self.emit(
            f"q {rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f} RG {line_width:.2f} w "
            f"{x1:.2f} {y1:.2f} m {x2:.2f} {y2:.2f} l S Q"
        )

    def draw_text(
        self,
        x: float,
        y: float,
        text: str,
        font: str = "F1",
        size: float = 9.5,
        rgb: Tuple[float, float, float] = (0.12, 0.14, 0.18),
    ) -> None:
        if not text:
            return
        esc = pdf_escape(text)
        self.emit(
            f"BT /{font} {size:.2f} Tf {rgb[0]:.3f} {rgb[1]:.3f} {rgb[2]:.3f} rg "
            f"{x:.2f} {y:.2f} Td ({esc}) Tj ET"
        )

    def add_paragraph(
        self,
        text: str,
        font: str = "F1",
        size: float = 9.5,
        leading: float = 13.5,
        rgb: Tuple[float, float, float] = (0.15, 0.18, 0.22),
        indent: float = 0.0,
        space_after: float = 6.0,
    ) -> None:
        lines = wrap_text(text, self.CONTENT_W - indent, size, font)
        for line in lines:
            self.ensure_space(leading)
            self.draw_text(self.MARGIN_L + indent, self.y - size, line, font=font, size=size, rgb=rgb)
            self.y -= leading
        self.y -= space_after

    def add_section_heading(self, number_str: str, title: str) -> None:
        self.ensure_space(34.0)
        self.y -= 6.0
        full = f"{number_str}  {title}"
        self.draw_text(self.MARGIN_L, self.y - 11.0, full, font="F2", size=11.0, rgb=(0.08, 0.24, 0.48))
        self.y -= 15.0
        self.draw_line(self.MARGIN_L, self.y, self.MARGIN_L + self.CONTENT_W, self.y, rgb=(0.75, 0.82, 0.90), line_width=0.8)
        self.y -= 5.0

    def add_table(
        self,
        headers: List[str],
        col_widths: List[float],
        rows: List[List[str]],
        col_fonts: Optional[List[str]] = None,
        font_size: float = 8.5,
    ) -> None:
        """Draw a bordered, alternating-row table with automatic multi-line wrapping and page-break header repeat."""
        if not rows:
            return
        num_cols = len(headers)
        if col_fonts is None:
            col_fonts = ["F1"] * num_cols
        pad_x = 5.0
        pad_y = 4.5
        line_h = font_size + 3.2
        header_h = font_size + 10.0

        def draw_header_row() -> None:
            x = self.MARGIN_L
            y_top = self.y
            y_bot = y_top - header_h
            self.draw_rect(
                x, y_bot, sum(col_widths), header_h,
                fill_rgb=(0.12, 0.26, 0.47),
                stroke_rgb=(0.12, 0.26, 0.47),
                line_width=0.6,
            )
            cx = x
            for c_idx, h_text in enumerate(headers):
                self.draw_text(
                    cx + pad_x,
                    y_bot + 4.0,
                    h_text,
                    font="F2",
                    size=font_size,
                    rgb=(1.0, 1.0, 1.0),
                )
                cx += col_widths[c_idx]
            self.y = y_bot

        self.ensure_space(header_h + line_h + 12.0)
        draw_header_row()

        for r_idx, row in enumerate(rows):
            wrapped_cells: List[List[str]] = []
            max_lines = 1
            for c_idx in range(num_cols):
                cell_text = str(row[c_idx]) if c_idx < len(row) else ""
                w_avail = col_widths[c_idx] - 2 * pad_x
                c_font = col_fonts[c_idx]
                w_lines = wrap_text(cell_text, w_avail, font_size, c_font)
                wrapped_cells.append(w_lines)
                max_lines = max(max_lines, len(w_lines))

            row_h = max_lines * line_h + 2 * pad_y
            if self.y - row_h < self.MARGIN_B:
                self.new_page()
                draw_header_row()

            y_top = self.y
            y_bot = y_top - row_h
            fill = (0.965, 0.975, 0.99) if (r_idx % 2 == 1) else (1.0, 1.0, 1.0)
            self.draw_rect(
                self.MARGIN_L,
                y_bot,
                sum(col_widths),
                row_h,
                fill_rgb=fill,
                stroke_rgb=(0.82, 0.85, 0.89),
                line_width=0.45,
            )

            cx = self.MARGIN_L
            for c_idx in range(num_cols):
                if c_idx > 0:
                    self.draw_line(cx, y_bot, cx, y_top, rgb=(0.86, 0.88, 0.91), line_width=0.4)
                c_font = col_fonts[c_idx]
                c_rgb = (0.10, 0.14, 0.22) if c_font != "F4" else (0.12, 0.22, 0.36)
                for l_idx, line in enumerate(wrapped_cells[c_idx]):
                    ty = y_top - pad_y - font_size - (l_idx * line_h) + 1.0
                    self.draw_text(cx + pad_x, ty, line, font=c_font, size=font_size, rgb=c_rgb)
                cx += col_widths[c_idx]

            self.y = y_bot

        self.y -= 8.0

    def finalize_and_write(self, output_path: Path) -> None:
        """Decorate headers/footers, resolve internal links/bookmarks, and write valid PDF 1.4 file."""
        total_pages = len(self.pages_cmds)

        # Add running headers and footers on pages after page 1
        for p_idx in range(total_pages):
            cmds = self.pages_cmds[p_idx]
            if p_idx > 0:
                hdr = pdf_escape(self.page_headers[p_idx])
                cmds.append(
                    f"q 0.80 0.83 0.87 RG 0.5 w {self.MARGIN_L:.1f} {self.PAGE_H - 38:.1f} m "
                    f"{self.PAGE_W - self.MARGIN_R:.1f} {self.PAGE_H - 38:.1f} l S Q"
                )
                cmds.append(
                    f"BT /F1 8.0 Tf 0.42 0.46 0.52 rg {self.MARGIN_L:.1f} {self.PAGE_H - 33:.1f} Td "
                    f"({hdr}) Tj ET"
                )
            # Footer on every page
            page_str = f"Page {p_idx + 1} of {total_pages}"
            pw = measure_text_width(page_str, 8.0, "F1")
            cmds.append(
                f"q 0.82 0.85 0.88 RG 0.5 w {self.MARGIN_L:.1f} {self.MARGIN_B - 14:.1f} m "
                f"{self.PAGE_W - self.MARGIN_R:.1f} {self.MARGIN_B - 14:.1f} l S Q"
            )
            cmds.append(
                f"BT /F1 8.0 Tf 0.42 0.46 0.52 rg {self.MARGIN_L:.1f} {self.MARGIN_B - 26:.1f} Td "
                f"(RISC-V SoC Project - SystemVerilog Hardware Reference) Tj ET"
            )
            cmds.append(
                f"BT /F2 8.0 Tf 0.30 0.35 0.42 rg {self.PAGE_W - self.MARGIN_R - pw:.1f} {self.MARGIN_B - 26:.1f} Td "
                f"({pdf_escape(page_str)}) Tj ET"
            )

        # Build PDF object table
        objects: List[bytes] = []

        def add_obj(data: bytes) -> int:
            objects.append(data)
            return len(objects)  # 1-based object ID

        # 1..5: Standard 14 Fonts
        f1_id = add_obj(b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>")
        f2_id = add_obj(b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Bold /Encoding /WinAnsiEncoding >>")
        f3_id = add_obj(b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Oblique /Encoding /WinAnsiEncoding >>")
        f4_id = add_obj(b"<< /Type /Font /Subtype /Type1 /BaseFont /Courier /Encoding /WinAnsiEncoding >>")
        f5_id = add_obj(b"<< /Type /Font /Subtype /Type1 /BaseFont /Courier-Bold /Encoding /WinAnsiEncoding >>")

        resources_id = add_obj(
            f"<< /Font << /F1 {f1_id} 0 R /F2 {f2_id} 0 R /F3 {f3_id} 0 R /F4 {f4_id} 0 R /F5 {f5_id} 0 R >> >>".encode("ascii")
        )

        pages_root_id = add_obj(b"")  # placeholder for /Pages

        # Reserve page object IDs so links and bookmarks can reference them
        page_obj_ids: List[int] = []
        content_obj_ids: List[int] = []
        for p_idx in range(total_pages):
            stream_bytes = "\n".join(self.pages_cmds[p_idx]).encode("latin-1")
            compressed = zlib.compress(stream_bytes)
            c_id = add_obj(
                f"<< /Length {len(compressed)} /Filter /FlateDecode >>\nstream\n".encode("ascii")
                + compressed
                + b"\nendstream"
            )
            content_obj_ids.append(c_id)
            p_id = add_obj(b"")  # placeholder for /Page
            page_obj_ids.append(p_id)

        # Create annotation objects for clickable TOC links and populate /Page objects
        for p_idx in range(total_pages):
            annot_ids: List[int] = []
            for link in self.page_links[p_idx]:
                target = self.anchors.get(link["anchor"])
                if not target:
                    continue
                target_page_idx, target_y = target
                target_page_obj = page_obj_ids[target_page_idx]
                x1, y1, x2, y2 = link["rect"]
                annot_id = add_obj(
                    f"<< /Type /Annot /Subtype /Link /Rect [{x1:.2f} {y1:.2f} {x2:.2f} {y2:.2f}] "
                    f"/Border [0 0 0] /Dest [{target_page_obj} 0 R /XYZ 0 {target_y:.2f} null] >>".encode("ascii")
                )
                annot_ids.append(annot_id)

            annots_entry = (
                f" /Annots [{' '.join(f'{aid} 0 R' for aid in annot_ids)}]"
                if annot_ids
                else ""
            )
            page_dict = (
                f"<< /Type /Page /Parent {pages_root_id} 0 R "
                f"/MediaBox [0 0 {self.PAGE_W:.0f} {self.PAGE_H:.0f}] "
                f"/Resources {resources_id} 0 R "
                f"/Contents {content_obj_ids[p_idx]} 0 R{annots_entry} >>"
            ).encode("ascii")
            objects[page_obj_ids[p_idx] - 1] = page_dict

        # Populate /Pages root object
        kids_str = " ".join(f"{pid} 0 R" for pid in page_obj_ids)
        objects[pages_root_id - 1] = (
            f"<< /Type /Pages /Kids [{kids_str}] /Count {total_pages} >>".encode("ascii")
        )

        # Build /Outlines (PDF Bookmarks)
        outlines_root_id = add_obj(b"")
        outline_item_ids: List[int] = []
        for item in self.outlines:
            outline_item_ids.append(add_obj(b""))

        if outline_item_ids:
            for idx, item in enumerate(self.outlines):
                oid = outline_item_ids[idx]
                target_page_idx, target_y = self.anchors.get(item["anchor"], (0, self.PAGE_H))
                target_page_obj = page_obj_ids[target_page_idx]
                prev_str = f" /Prev {outline_item_ids[idx - 1]} 0 R" if idx > 0 else ""
                next_str = f" /Next {outline_item_ids[idx + 1]} 0 R" if idx + 1 < len(outline_item_ids) else ""
                title_esc = pdf_escape(item["title"])
                objects[oid - 1] = (
                    f"<< /Title ({title_esc}) /Parent {outlines_root_id} 0 R"
                    f"{prev_str}{next_str} "
                    f"/Dest [{target_page_obj} 0 R /XYZ 0 {target_y:.2f} null] >>"
                ).encode("latin-1")

            objects[outlines_root_id - 1] = (
                f"<< /Type /Outlines /First {outline_item_ids[0]} 0 R "
                f"/Last {outline_item_ids[-1]} 0 R /Count {len(outline_item_ids)} >>"
            ).encode("ascii")
        else:
            objects[outlines_root_id - 1] = b"<< /Type /Outlines /Count 0 >>"

        # Info & Catalog objects
        now_pdf = datetime.datetime.now(datetime.timezone.utc).strftime("D:%Y%m%d%H%M%SZ")
        info_id = add_obj(
            f"<< /Title ({pdf_escape(self.title)}) "
            f"/Subject ({pdf_escape(self.subtitle)}) "
            f"/Creator (sv-doc-gen skill / sv_doc_manager.py) "
            f"/CreationDate ({now_pdf}) >>".encode("latin-1")
        )
        catalog_id = add_obj(
            f"<< /Type /Catalog /Pages {pages_root_id} 0 R "
            f"/Outlines {outlines_root_id} 0 R /PageMode /UseOutlines >>".encode("ascii")
        )

        # Serialize PDF file with cross-reference table
        out = bytearray(b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n")
        offsets: List[int] = []
        for idx, obj_bytes in enumerate(objects, start=1):
            offsets.append(len(out))
            out.extend(f"{idx} 0 obj\n".encode("ascii"))
            out.extend(obj_bytes)
            out.extend(b"\nendobj\n")

        xref_offset = len(out)
        out.extend(f"xref\n0 {len(objects) + 1}\n".encode("ascii"))
        out.extend(b"0000000000 65535 f \n")
        for off in offsets:
            out.extend(f"{off:010d} 00000 n \n".encode("ascii"))

        out.extend(
            f"trailer\n<< /Size {len(objects) + 1} /Root {catalog_id} 0 R /Info {info_id} 0 R >>\n"
            f"startxref\n{xref_offset}\n%%EOF\n".encode("ascii")
        )

        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_bytes(bytes(out))


# ============================================================================
# Document Assembly & Rendering
# ============================================================================

def load_all_documented_units() -> List[Dict[str, Any]]:
    """Load all JSON module documents from DB_ROOT."""
    if not DB_ROOT.exists():
        return []
    docs = []
    for jpath in sorted(DB_ROOT.rglob("*.json")):
        try:
            docs.append(json.loads(jpath.read_text(encoding="utf-8")))
        except Exception as e:
            print(f"Warning: could not load {jpath}: {e}", file=sys.stderr)
    return docs


def group_docs_by_category(docs: List[Dict[str, Any]]) -> List[Tuple[str, List[Dict[str, Any]]]]:
    grouped: Dict[str, List[Dict[str, Any]]] = {}
    for d in docs:
        cat = d.get("category", "Other")
        grouped.setdefault(cat, []).append(d)

    ordered_cats = [c for c in CATEGORY_ORDER if c in grouped] + sorted(
        c for c in grouped if c not in CATEGORY_ORDER
    )
    result = []
    for c in ordered_cats:
        mods = sorted(grouped[c], key=lambda x: x.get("module_name", ""))
        result.append((c, mods))
    return result


def render_module_section(pdf: PDFDocumentBuilder, ch_num: int, mod_num: int, doc: Dict[str, Any]) -> None:
    """Render a single module's documentation onto the PDF builder."""
    mod_name = doc["module_name"]
    unit_kind = doc.get("unit_kind", "module").upper()
    cat = doc.get("category", "Other")
    src_file = doc.get("source_file", "")
    updated = doc.get("last_updated", "")
    anchor = f"mod_{mod_name}"

    pdf.ensure_space(130.0)
    pdf.add_anchor(anchor)
    pdf.add_bookmark(f"{ch_num}.{mod_num} {mod_name}", anchor, level=1)

    # Module Banner Box
    banner_h = 44.0
    y_top = pdf.y
    y_bot = y_top - banner_h
    pdf.draw_rect(
        pdf.MARGIN_L,
        y_bot,
        pdf.CONTENT_W,
        banner_h,
        fill_rgb=(0.93, 0.955, 0.985),
        stroke_rgb=(0.15, 0.34, 0.60),
        line_width=0.9,
    )
    # Left accent bar
    pdf.draw_rect(
        pdf.MARGIN_L,
        y_bot,
        5.0,
        banner_h,
        fill_rgb=(0.12, 0.28, 0.54),
    )

    title_str = f"{ch_num}.{mod_num}  {mod_name}  [{unit_kind}]"
    pdf.draw_text(pdf.MARGIN_L + 13.0, y_top - 18.0, title_str, font="F2", size=13.0, rgb=(0.08, 0.20, 0.42))
    meta_str = f"Source: {src_file}  |  Subsystem: {cat}  |    Updated: {updated}"
    pdf.draw_text(pdf.MARGIN_L + 13.0, y_bot + 9.0, meta_str, font="F4", size=8.0, rgb=(0.28, 0.34, 0.44))
    pdf.y = y_bot - 10.0

    # 1. Overview
    pdf.add_section_heading(f"{ch_num}.{mod_num}.1", "Module Overview")
    overview = doc.get("overview") or f"SystemVerilog {unit_kind.lower()} `{mod_name}` defined in `{src_file}`."
    pdf.add_paragraph(overview, size=9.5, leading=13.5, space_after=6.0)

    # 2. Hierarchy & Connectivity
    pdf.add_section_heading(f"{ch_num}.{mod_num}.2", "Hierarchy & Instantiations")
    hier = doc.get("hierarchy", {})
    parents = hier.get("instantiated_by", [])
    children = hier.get("submodules", [])

    if parents:
        parent_strs = [f"{p['parent_module']} (as {p['instance_name']})" for p in parents]
        pdf.add_paragraph(f"Instantiated By:  {', '.join(parent_strs)}", font="F2", size=9.0, space_after=4.0)
    else:
        pdf.add_paragraph("Instantiated By:  Top-level / standalone unit (no parent instantiations in rtl/).", font="F3", size=9.0, space_after=4.0)

    if children:
        sub_rows = [
            [c.get("instance_name", ""), c.get("module_type", ""), c.get("description", "") or "Submodule instance"]
            for c in children
        ]
        pdf.add_table(
            headers=["Instance Name", "Module / Interface Type", "Role / Connectivity"],
            col_widths=[110.0, 130.0, 280.0],
            rows=sub_rows,
            col_fonts=["F4", "F4", "F1"],
        )
    else:
        pdf.add_paragraph("Submodules:  Leaf module (no child module instantiations).", font="F3", size=9.0, space_after=6.0)

    # 3. Parameters & Custom Types
    params = doc.get("parameters", [])
    ctypes = doc.get("custom_types", [])
    if params or ctypes:
        pdf.add_section_heading(f"{ch_num}.{mod_num}.3", "Parameters & Data Types")
        if params:
            p_rows = [
                [
                    p.get("name", ""),
                    p.get("kind", "parameter"),
                    p.get("type", ""),
                    str(p.get("default", "")),
                    p.get("description", "") or "Configuration constant",
                ]
                for p in params
            ]
            pdf.add_table(
                headers=["Name", "Kind", "Type", "Value / Default", "Description"],
                col_widths=[105.0, 65.0, 65.0, 85.0, 200.0],
                rows=p_rows,
                col_fonts=["F4", "F1", "F4", "F4", "F1"],
            )
        if ctypes:
            t_rows = [
                [
                    t.get("name", ""),
                    t.get("kind", ""),
                    t.get("definition", ""),
                    t.get("description", "") or "Custom SystemVerilog typedef",
                ]
                for t in ctypes
            ]
            pdf.add_table(
                headers=["Type Name", "Kind", "Definition", "Description"],
                col_widths=[95.0, 50.0, 215.0, 160.0],
                rows=t_rows,
                col_fonts=["F4", "F1", "F4", "F1"],
            )

    # 4. Ports Interface
    sec_idx = 4
    pdf.add_section_heading(f"{ch_num}.{mod_num}.{sec_idx}", "Port Interface")
    ports = doc.get("ports", [])
    if ports:
        port_rows = [
            [
                p.get("name", ""),
                p.get("direction", ""),
                p.get("type", "logic"),
                p.get("width", "1"),
                p.get("description", "") or "-",
            ]
            for p in ports
        ]
        pdf.add_table(
            headers=["Port / Signal", "Direction", "Base Type", "Width / Dim", "Functional Description"],
            col_widths=[110.0, 58.0, 68.0, 68.0, 216.0],
            rows=port_rows,
            col_fonts=["F4", "F2", "F4", "F4", "F1"],
        )
    else:
        pdf.add_paragraph("No external ports declared.", font="F3", size=9.0)

    # 5 (Optional). Detailed Operation
    detailed_op = doc.get("detailed_operation", "")
    if detailed_op:
        sec_idx += 1
        pdf.add_section_heading(f"{ch_num}.{mod_num}.{sec_idx}", "Detailed Operation")
        pdf.add_paragraph(detailed_op, size=9.3, leading=13.5, space_after=6.0)

    # State Machines
    sec_idx += 1
    fsms = doc.get("state_machines", [])
    pdf.add_section_heading(f"{ch_num}.{mod_num}.{sec_idx}", "State Machines (FSM)")
    if fsms:
        for fsm in fsms:
            if fsm.get("summary"):
                pdf.add_paragraph(fsm["summary"], size=9.2, space_after=4.0)
            s_rows = [
                [
                    st.get("name", ""),
                    str(st.get("encoding", "")),
                    st.get("behavior", "") or "-",
                    st.get("transitions", "") or "-",
                ]
                for st in fsm.get("states", [])
            ]
            if s_rows:
                pdf.add_table(
                    headers=["FSM State", "Encoding", "State Operations & Outputs", "Next-State Transitions"],
                    col_widths=[85.0, 55.0, 200.0, 180.0],
                    rows=s_rows,
                    col_fonts=["F4", "F4", "F1", "F1"],
                )
    else:
        pdf.add_paragraph(
            "No explicit finite state machine (combinational or single-cycle/pipelined datapath module).",
            font="F3",
            size=9.0,
            space_after=6.0,
        )

    # 6. Internal Datapath & Key Logic
    logic_sections = doc.get("datapath_and_logic", [])
    if logic_sections:
        sec_idx += 1
        pdf.add_section_heading(f"{ch_num}.{mod_num}.{sec_idx}", "Internal Architecture & Datapath")
        l_rows = [
            [sec.get("section", ""), sec.get("description", "")]
            for sec in logic_sections
        ]
        pdf.add_table(
            headers=["Datapath / Control Block", "Implementation & Behavior"],
            col_widths=[145.0, 375.0],
            rows=l_rows,
            col_fonts=["F2", "F1"],
        )

    pdf.y -= 12.0


def build_single_pdf(output_path: Path) -> Path:
    """Compile all JSON module docs into a single bookmarked PDF grouped by RTL directory."""
    docs = load_all_documented_units()
    if not docs:
        raise RuntimeError(
            f"No documented modules found in {DB_ROOT}. Run 'sv_doc_manager.py sync --all' or sync a module first."
        )

    grouped = group_docs_by_category(docs)
    pdf = PDFDocumentBuilder(
        title="RISC-V SoC RTL Hardware Reference Manual",
        subtitle="SystemVerilog Module Architecture, Interfaces, State Machines, and Hierarchy",
    )

    # ---- Cover Banner & Executive Summary on Page 1 ----
    pdf.add_anchor("cover_top")
    pdf.add_bookmark("Cover & Table of Contents", "cover_top", level=0)

    banner_h = 88.0
    y_top = pdf.y
    y_bot = y_top - banner_h
    pdf.draw_rect(
        pdf.MARGIN_L,
        y_bot,
        pdf.CONTENT_W,
        banner_h,
        fill_rgb=(0.09, 0.21, 0.42),
    )
    pdf.draw_text(
        pdf.MARGIN_L + 18.0,
        y_top - 30.0,
        "RISC-V SoC RTL Hardware Reference",
        font="F2",
        size=20.0,
        rgb=(1.0, 1.0, 1.0),
    )
    pdf.draw_text(
        pdf.MARGIN_L + 18.0,
        y_top - 50.0,
        "SystemVerilog Module Specifications, Port Interfaces, State Machines & Hierarchy",
        font="F1",
        size=10.5,
        rgb=(0.82, 0.89, 0.98),
    )
    gen_ts = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")
    pdf.draw_text(
        pdf.MARGIN_L + 18.0,
        y_bot + 14.0,
        f"Generated: {gen_ts}   |   Documented Modules: {len(docs)}   |   Subsystem Chapters: {len(grouped)}",
        font="F4",
        size=8.5,
        rgb=(0.72, 0.84, 0.96),
    )
    pdf.y = y_bot - 18.0

    # ---- System Overview & SoC Block Diagram (Page 1) ----
    pdf.add_anchor("sys_overview")
    pdf.add_bookmark("System Overview & Architecture", "sys_overview", level=0)
    pdf.draw_text(pdf.MARGIN_L, pdf.y - 12.0, "System Overview & Core Architecture", font="F2", size=13.5, rgb=(0.09, 0.21, 0.42))
    pdf.y -= 17.0
    pdf.draw_line(pdf.MARGIN_L, pdf.y, pdf.MARGIN_L + pdf.CONTENT_W, pdf.y, rgb=(0.15, 0.32, 0.58), line_width=1.0)
    pdf.y -= 10.0

    pdf.add_paragraph(
        "Processor Core (RISCV_Core): A 32-bit, 5-stage in-order pipelined RISC-V processor (IF, ID, EX, MEM, WB) "
        "with full integer and floating-point data forwarding, hardware hazard stalls and branch flushes, and "
        "single-commit-point precise traps supporting Machine (M), Supervisor (S), and User (U) privilege modes.",
        size=9.2,
        leading=13.0,
        space_after=5.0,
    )
    pdf.add_paragraph(
        "Supported Instructions (RV32IMFD + Zicsr + Zifencei): Base 32-bit integer (RV32I), hardware multiply and "
        "radix-4 SRT divide (RV32M), IEEE-754 single- and double-precision floating-point (RV32F / RV32D), CSR and "
        "privileged SYSTEM instructions (ECALL, EBREAK, MRET, SRET), and FENCE.I instruction cache invalidation.",
        size=9.2,
        leading=13.0,
        space_after=5.0,
    )
    pdf.add_paragraph(
        "SoC Interconnect & Connections (RISCV_SoC_Top): Separate L1 Instruction (1 KB 2-way) and L1 Data (4 KB 4-way "
        "write-back with uncacheable MMIO bypass) caches connect through a 2-master x 8-slave AXI4 crossbar "
        "(AXI_Interconnect) to on-chip BootROM, external main memory, interrupt controllers (CLINT_AXI, PLIC_AXI), "
        "and memory-mapped I/O peripherals (UART_AXI, GPIO_AXI, Timer_AXI, SPI_AXI).",
        size=9.2,
        leading=13.0,
        space_after=5.0,
    )
    pdf.add_paragraph(
        "Each peripheral handles a distinct hardware protocol and timing domain "
        "that cannot be served efficiently by a single generic interface: UART_AXI provides asynchronous serial TX/RX "
        "with baud-rate framing for console/debug text; GPIO_AXI exposes 32 parallel pins with direction control and "
        "edge interrupts for buttons/LEDs; Timer_AXI provides hardware compare/PWM timing independent of CPU cycles; "
        "and SPI_AXI drives high-speed synchronous clocked transfers (SCLK/MOSI/MISO/CS) for external flash and sensors.",
        size=9.2,
        leading=13.0,
        space_after=10.0,
    )

    # Small Vector TQFP Package Diagram: Core <-> AXI4 Interconnect <-> Memory, Control & I/O
    diag_h = 238.0
    pdf.ensure_space(diag_h + 10.0)
    dx = pdf.MARGIN_L
    dy_top = pdf.y
    dy_bot = dy_top - diag_h

    # Outer diagram frame
    pdf.draw_rect(dx, dy_bot, pdf.CONTENT_W, diag_h, fill_rgb=(0.98, 0.985, 0.995), stroke_rgb=(0.78, 0.83, 0.90), line_width=0.7)
    pdf.draw_text(dx + 10.0, dy_top - 14.0, "SoC Top-Level (RISCV_SoC_Top)", font="F2", size=9.0, rgb=(0.12, 0.25, 0.45))

    # TQFP Package Body (dark epoxy mold)
    pkg_w, pkg_h = 304.0, 150.0
    pkg_x = dx + (pdf.CONTENT_W - pkg_w) / 2.0
    pkg_y = dy_bot + 34.0
    pdf.draw_rect(pkg_x, pkg_y, pkg_w, pkg_h, fill_rgb=(0.18, 0.21, 0.26), stroke_rgb=(0.08, 0.10, 0.13), line_width=1.2)

    # Pin-1 orientation dot & package silkscreen
    pdf.draw_rect(pkg_x + 7.0, pkg_y + pkg_h - 13.0, 6.0, 6.0, fill_rgb=(0.85, 0.88, 0.92))
    pdf.draw_text(pkg_x + 18.0, pkg_y + pkg_h - 12.0, "RISCV_SoC_Top  (TQFP-SoC)", font="F2", size=7.8, rgb=(0.88, 0.92, 0.98))

    # Silicon Die Cavity inside TQFP package
    die_x, die_y, die_w, die_h = pkg_x + 10.0, pkg_y + 10.0, pkg_w - 20.0, pkg_h - 26.0
    pdf.draw_rect(die_x, die_y, die_w, die_h, fill_rgb=(0.94, 0.96, 0.99), stroke_rgb=(0.42, 0.52, 0.66), line_width=0.8)

    # Inside Die: RISCV_Core (left)
    cx, cy, cw, ch = die_x + 6.0, die_y + 6.0, 98.0, die_h - 12.0
    pdf.draw_rect(cx, cy, cw, ch, fill_rgb=(0.86, 0.92, 0.99), stroke_rgb=(0.15, 0.34, 0.60), line_width=0.8)
    pdf.draw_text(cx + 6.0, cy + ch - 12.0, "RISCV_Core", font="F2", size=8.0, rgb=(0.08, 0.20, 0.42))
    pdf.draw_text(cx + 6.0, cy + ch - 22.0, "IF->ID->EX->MEM->WB", font="F1", size=6.6, rgb=(0.25, 0.32, 0.42))
    pdf.draw_rect(cx + 5.0, cy + 54.0, cw - 10.0, 22.0, fill_rgb=(1.0, 1.0, 1.0), stroke_rgb=(0.45, 0.58, 0.76), line_width=0.5)
    pdf.draw_text(cx + 8.0, cy + 62.0, "L1I_Cache (32b RO)", font="F4", size=6.6, rgb=(0.15, 0.25, 0.40))
    pdf.draw_rect(cx + 5.0, cy + 28.0, cw - 10.0, 22.0, fill_rgb=(1.0, 1.0, 1.0), stroke_rgb=(0.45, 0.58, 0.76), line_width=0.5)
    pdf.draw_text(cx + 8.0, cy + 36.0, "L1D_Cache_64 (64b)", font="F4", size=6.6, rgb=(0.15, 0.25, 0.40))
    pdf.draw_rect(cx + 5.0, cy + 5.0, cw - 10.0, 19.0, fill_rgb=(0.96, 0.98, 1.0), stroke_rgb=(0.45, 0.58, 0.76), line_width=0.5)
    pdf.draw_text(cx + 8.0, cy + 12.0, "CSR_File (M/S/U)", font="F4", size=6.6, rgb=(0.15, 0.25, 0.40))

    # Inside Die: AXI_Interconnect (center)
    bx, by, bw, bh = cx + cw + 12.0, die_y + 6.0, 62.0, die_h - 12.0
    pdf.draw_rect(bx, by, bw, bh, fill_rgb=(0.90, 0.92, 0.96), stroke_rgb=(0.28, 0.38, 0.52), line_width=0.8)
    pdf.draw_text(bx + 5.0, by + bh / 2.0 + 6.0, "AXI4", font="F2", size=7.8, rgb=(0.10, 0.20, 0.36))
    pdf.draw_text(bx + 5.0, by + bh / 2.0 - 4.0, "Crossbar", font="F2", size=7.5, rgb=(0.10, 0.20, 0.36))
    pdf.draw_text(bx + 5.0, by + bh / 2.0 - 15.0, "2M x 8S", font="F1", size=6.6, rgb=(0.30, 0.35, 0.44))
    pdf.draw_line(cx + cw, cy + 65.0, bx, cy + 65.0, rgb=(0.15, 0.34, 0.60), line_width=1.0)
    pdf.draw_line(cx + cw, cy + 39.0, bx, cy + 39.0, rgb=(0.15, 0.34, 0.60), line_width=1.0)

    # Inside Die: On-Chip Slaves (right)
    sx, sw = bx + bw + 12.0, die_x + die_w - (bx + bw + 18.0)
    die_slaves = [
        ("BootROM_AXI", (0.91, 0.97, 0.92), (0.22, 0.50, 0.30)),
        ("CLINT / PLIC", (0.99, 0.94, 0.89), (0.72, 0.42, 0.12)),
        ("UART / GPIO", (0.93, 0.93, 0.99), (0.30, 0.34, 0.66)),
        ("Timer / SPI", (0.93, 0.93, 0.99), (0.30, 0.34, 0.66)),
    ]
    sh = 23.0
    sgap = 4.0
    s_top = die_y + die_h - 6.0 - sh
    for idx_s, (slbl, sfill, sstr) in enumerate(die_slaves):
        sy = s_top - idx_s * (sh + sgap)
        pdf.draw_rect(sx, sy, sw, sh, fill_rgb=sfill, stroke_rgb=sstr, line_width=0.7)
        pdf.draw_text(sx + 6.0, sy + 8.5, slbl, font="F2", size=7.2, rgb=sstr)
        pdf.draw_line(bx + bw, sy + sh / 2.0, sx, sy + sh / 2.0, rgb=(0.30, 0.36, 0.46), line_width=0.8)

    # TQFP Gull-Wing Leads (4 sides)
    pin_fill = (0.78, 0.81, 0.86)
    pin_str = (0.42, 0.46, 0.52)

    # Left pins (System & Ext Memory)
    left_pins = ["clk / reset", "ext_mem (AXI)", "Boot / JTAG", "Status"]
    for i, plbl in enumerate(left_pins):
        py = pkg_y + pkg_h - 32.0 - i * 31.0
        pdf.draw_rect(pkg_x - 10.0, py, 10.0, 7.0, fill_rgb=pin_fill, stroke_rgb=pin_str, line_width=0.5)
        lw = measure_text_width(plbl, 7.2, "F4")
        pdf.draw_text(pkg_x - 14.0 - lw, py + 1.0, plbl, font="F4", size=7.2, rgb=(0.18, 0.22, 0.28))

    # Right pins (I/O Peripherals)
    right_pins = ["UART (TX/RX)", "GPIO [31:0]", "Timer (PWM)", "SPI (4-wire)"]
    for i, plbl in enumerate(right_pins):
        py = pkg_y + pkg_h - 32.0 - i * 31.0
        pdf.draw_rect(pkg_x + pkg_w, py, 10.0, 7.0, fill_rgb=pin_fill, stroke_rgb=pin_str, line_width=0.5)
        pdf.draw_text(pkg_x + pkg_w + 14.0, py + 1.0, plbl, font="F4", size=7.2, rgb=(0.18, 0.22, 0.28))

    # Top pins (Interrupts / Privilege)
    top_pins = ["CLINT IRQ", "PLIC IRQ", "M/S/U Trap", "FENCE.I"]
    for i, plbl in enumerate(top_pins):
        px = pkg_x + 36.0 + i * 68.0
        pdf.draw_rect(px, pkg_y + pkg_h, 7.0, 9.0, fill_rgb=pin_fill, stroke_rgb=pin_str, line_width=0.5)
        lw = measure_text_width(plbl, 6.8, "F4")
        pdf.draw_text(px + 3.5 - lw / 2.0, pkg_y + pkg_h + 12.0, plbl, font="F4", size=6.8, rgb=(0.18, 0.22, 0.28))

    # Bottom pins (Power / SRAM / Bus)
    bot_pins = ["VDD / VSS", "L1I SRAM", "L1D SRAM", "DECERR"]
    for i, plbl in enumerate(bot_pins):
        px = pkg_x + 36.0 + i * 68.0
        pdf.draw_rect(px, pkg_y - 9.0, 7.0, 9.0, fill_rgb=pin_fill, stroke_rgb=pin_str, line_width=0.5)
        lw = measure_text_width(plbl, 6.8, "F4")
        pdf.draw_text(px + 3.5 - lw / 2.0, pkg_y - 19.0, plbl, font="F4", size=6.8, rgb=(0.18, 0.22, 0.28))

    pdf.y = dy_bot - 12.0

    # ---- Interactive Table of Contents (Page 2) ----
    pdf.new_page(section_header="Table of Contents")
    pdf.add_anchor("toc_top")
    pdf.add_bookmark("Table of Contents", "toc_top", level=0)
    pdf.draw_text(pdf.MARGIN_L, pdf.y - 13.0, "Table of Contents", font="F2", size=14.0, rgb=(0.09, 0.21, 0.42))
    pdf.y -= 18.0
    pdf.draw_line(pdf.MARGIN_L, pdf.y, pdf.MARGIN_L + pdf.CONTENT_W, pdf.y, rgb=(0.15, 0.32, 0.58), line_width=1.0)
    pdf.y -= 12.0

    for ch_idx, (cat, cat_docs) in enumerate(grouped, start=1):
        pdf.ensure_space(28.0)
        ch_anchor = f"ch_{cat}"
        ch_title = f"Chapter {ch_idx}:  {cat.replace('_', ' ')} Subsystem ({len(cat_docs)} module{'s' if len(cat_docs) != 1 else ''})"
        y_line = pdf.y - 10.0
        pdf.draw_text(pdf.MARGIN_L, y_line, ch_title, font="F2", size=10.5, rgb=(0.10, 0.24, 0.48))
        pdf.add_link_rect(pdf.MARGIN_L, y_line - 3.0, pdf.MARGIN_L + pdf.CONTENT_W, y_line + 11.0, ch_anchor)
        pdf.y -= 16.0

        for m_idx, doc in enumerate(cat_docs, start=1):
            pdf.ensure_space(16.0)
            m_name = doc["module_name"]
            m_anchor = f"mod_{m_name}"
            src = doc.get("source_file", "")
            entry_left = f"{ch_idx}.{m_idx}   {m_name}"
            entry_right = f"[{src}]"
            y_m = pdf.y - 9.0
            pdf.draw_text(pdf.MARGIN_L + 16.0, y_m, entry_left, font="F2", size=9.0, rgb=(0.15, 0.30, 0.55))
            rw = measure_text_width(entry_right, 8.0, "F4")
            pdf.draw_text(pdf.MARGIN_L + pdf.CONTENT_W - rw, y_m, entry_right, font="F4", size=8.0, rgb=(0.40, 0.45, 0.52))
            pdf.add_link_rect(pdf.MARGIN_L + 14.0, y_m - 2.0, pdf.MARGIN_L + pdf.CONTENT_W, y_m + 10.0, m_anchor)
            pdf.y -= 14.0

        pdf.y -= 6.0

    # ---- Subsystem Chapters & Modules ----
    for ch_idx, (cat, cat_docs) in enumerate(grouped, start=1):
        cat_label = cat.replace("_", " ")
        pdf.new_page(section_header=f"Chapter {ch_idx}: {cat_label} Subsystem")
        ch_anchor = f"ch_{cat}"
        pdf.add_anchor(ch_anchor)
        pdf.add_bookmark(f"Chapter {ch_idx}: {cat_label}", ch_anchor, level=0)

        # Chapter Header Banner
        ch_h = 36.0
        y_top = pdf.y
        y_bot = y_top - ch_h
        pdf.draw_rect(
            pdf.MARGIN_L,
            y_bot,
            pdf.CONTENT_W,
            ch_h,
            fill_rgb=(0.12, 0.26, 0.47),
        )
        pdf.draw_text(
            pdf.MARGIN_L + 12.0,
            y_bot + 12.0,
            f"Chapter {ch_idx}:  {cat_label} Subsystem",
            font="F2",
            size=14.0,
            rgb=(1.0, 1.0, 1.0),
        )
        pdf.y = y_bot - 10.0

        cat_desc = CATEGORY_DESCRIPTIONS.get(cat, f"RTL modules located under rtl/{cat}/.")
        pdf.add_paragraph(cat_desc, font="F3", size=9.5, space_after=10.0)

        for m_idx, doc in enumerate(cat_docs, start=1):
            if m_idx > 1:
                pdf.y -= 6.0
            render_module_section(pdf, ch_idx, m_idx, doc)

    pdf.finalize_and_write(output_path)
    return output_path


# ============================================================================
# CLI Subcommand Handlers
# ============================================================================

def resolve_targets(all_units: List[Dict[str, Any]], targets: List[str], sync_all: bool) -> List[Dict[str, Any]]:
    if sync_all or not targets:
        return all_units if sync_all else []
    selected: List[Dict[str, Any]] = []
    seen = set()
    for t in targets:
        t_clean = t.strip()
        for u in all_units:
            mod_match = u["module_name"].lower() == t_clean.lower()
            file_match = (
                u["source_file"].lower().endswith(t_clean.lower())
                or Path(u["source_file"]).stem.lower() == Path(t_clean).stem.lower()
            )
            if (mod_match or file_match) and u["module_name"] not in seen:
                seen.add(u["module_name"])
                selected.append(u)
    return selected


def classify_unit_status(u: Dict[str, Any]) -> Tuple[str, str, Optional[Dict[str, Any]]]:
    """Return (short_code, display_label, existing_doc_or_None) for a parsed SV unit."""
    jpath = get_db_path(u["category"], u["module_name"])
    if not jpath.exists():
        return "UNDOCUMENTED", "UNDOCUMENTED", None
    existing = json.loads(jpath.read_text(encoding="utf-8"))
    doc_sha = get_documented_sha(existing)
    if existing.get("module_sha256") != u["module_sha256"]:
        return "MODIFIED", "MODIFIED (SV changed since last sync)", existing
    if doc_sha != u["module_sha256"]:
        return "STALE_DOCS", "STALE_DOCS (synced structure; update semantic docs & check --stamp)", existing
    if not is_unit_fully_documented(existing):
        return "SKELETON", "SKELETON (needs semantic descriptions)", existing
    return "UP_TO_DATE", "UP_TO_DATE", existing


def cmd_status(args: argparse.Namespace) -> int:
    all_units, _ = discover_all_sv_units()
    _, pdf_status = is_pdf_stale(DEFAULT_PDF_PATH)
    print(f"Project Root : {PROJECT_ROOT}")
    print(f"Docs DB Root : {DB_ROOT}")
    print(f"PDF Output   : {DEFAULT_PDF_PATH} ({pdf_status})")
    print("-" * 96)
    print(f"{'Category':<12} {'Module / Interface':<24} {'Source File':<32} {'Status'}")
    print("-" * 96)

    counts = {"UP_TO_DATE": 0, "MODIFIED": 0, "STALE_DOCS": 0, "SKELETON": 0, "UNDOCUMENTED": 0}
    for u in sorted(all_units, key=lambda x: (CATEGORY_ORDER.index(x["category"]) if x["category"] in CATEGORY_ORDER else 99, x["module_name"])):
        code, label, _ = classify_unit_status(u)
        counts[code] += 1
        print(f"{u['category']:<12} {u['module_name']:<24} {u['source_file']:<32} {label}")

    print("-" * 96)
    print(
        f"Total Units: {len(all_units)}  |  Up-to-date: {counts['UP_TO_DATE']}  |  "
        f"Modified: {counts['MODIFIED']}  |  Stale Docs: {counts['STALE_DOCS']}  |  "
        f"Skeleton: {counts['SKELETON']}  |  Undocumented: {counts['UNDOCUMENTED']}"
    )
    return 0


def cmd_sync(args: argparse.Namespace) -> int:
    all_units, _ = discover_all_sv_units()
    if args.modified:
        targets = [u for u in all_units if classify_unit_status(u)[0] != "UP_TO_DATE"]
        if not targets:
            print("All SV modules are already UP_TO_DATE.")
            return 0
    else:
        targets = resolve_targets(all_units, args.targets, args.all)
    if not targets:
        print("Error: Specify one or more module names / .sv file paths, or pass --all / --modified.", file=sys.stderr)
        return 1

    for u in targets:
        jpath = get_db_path(u["category"], u["module_name"])
        jpath.parent.mkdir(parents=True, exist_ok=True)
        if jpath.exists():
            existing = json.loads(jpath.read_text(encoding="utf-8"))
            merged = merge_unit_with_existing(u, existing)
            delta = compute_structural_delta(existing, merged)
            action = "Updated"
        else:
            existing = None
            merged = dict(u)
            merged["documented_sha256"] = ""
            delta = compute_structural_delta(None, merged)
            action = "Created"
        jpath.write_text(json.dumps(merged, indent=2) + "\n", encoding="utf-8")
        missing = collect_missing_semantic_fields(merged)
        delta_str = ", ".join(delta) if delta else "no structural changes"
        print(f"[{action}] {u['module_name']} -> {jpath.relative_to(PROJECT_ROOT)} | delta: {delta_str}")
        if missing:
            preview = ", ".join(missing[:8]) + (f" (+{len(missing) - 8} more)" if len(missing) > 8 else "")
            print(f"          missing semantic fields ({len(missing)}): {preview}")
        elif get_documented_sha(merged) != merged["module_sha256"]:
            print("          semantic fields present; review RTL diff & run `check <Module> --stamp` to mark UP_TO_DATE.")

    # Also refresh reverse hierarchy (`instantiated_by`) on any already-existing DB entries
    for u in all_units:
        jpath = get_db_path(u["category"], u["module_name"])
        if jpath.exists():
            data = json.loads(jpath.read_text(encoding="utf-8"))
            if data.get("hierarchy", {}).get("instantiated_by") != u["hierarchy"]["instantiated_by"]:
                data.setdefault("hierarchy", {})["instantiated_by"] = u["hierarchy"]["instantiated_by"]
                jpath.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")

    return 0


def cmd_check(args: argparse.Namespace) -> int:
    """Verify DV-readiness (SHA freshness + 100% semantic coverage) and optionally stamp documented_sha256."""
    all_units, _ = discover_all_sv_units()
    targets = resolve_targets(all_units, args.targets, args.all)
    if not targets:
        print("Error: Specify one or more module names / .sv file paths, or pass --all.", file=sys.stderr)
        return 1

    results: List[Dict[str, Any]] = []
    any_failed = False

    for u in targets:
        jpath = get_db_path(u["category"], u["module_name"])
        issues: List[str] = []
        if not jpath.exists():
            issues.append("UNDOCUMENTED: JSON spec does not exist (run `sync`)")
            results.append({"module": u["module_name"], "ready": False, "issues": issues})
            any_failed = True
            continue

        doc = json.loads(jpath.read_text(encoding="utf-8"))
        if doc.get("module_sha256") != u["module_sha256"]:
            issues.append("MODIFIED: SV source changed since last `sync` (run `sync` first)")

        missing = collect_missing_semantic_fields(doc)
        if missing:
            issues.append(f"INCOMPLETE: missing semantic fields: {', '.join(missing)}")

        doc_sha = get_documented_sha(doc)
        if not issues and args.stamp:
            doc["documented_sha256"] = u["module_sha256"]
            doc["last_updated"] = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%d %H:%M UTC")
            jpath.write_text(json.dumps(doc, indent=2) + "\n", encoding="utf-8")
            doc_sha = u["module_sha256"]

        if doc_sha != u["module_sha256"] and not any(i.startswith("MODIFIED:") for i in issues):
            issues.append("STALE_DOCS: semantic docs not stamped for current SV SHA (review & run `check --stamp`)")

        ready = len(issues) == 0
        if not ready:
            any_failed = True
        results.append({
            "module": u["module_name"],
            "json_path": str(jpath.relative_to(PROJECT_ROOT)),
            "ready": ready,
            "stamped": bool(ready and args.stamp),
            "issues": issues,
        })

    if args.json:
        print(json.dumps({"ok": not any_failed, "results": results}, indent=2))
    else:
        for r in results:
            tag = "READY (stamped)" if r.get("stamped") else ("READY" if r["ready"] else "NOT_READY")
            print(f"[{tag}] {r['module']}" + (f" ({r['json_path']})" if r.get("json_path") else ""))
            for iss in r["issues"]:
                print(f"    - {iss}")

    return 0 if not any_failed else 1


def cmd_show(args: argparse.Namespace) -> int:
    all_units, _ = discover_all_sv_units()
    targets = resolve_targets(all_units, [args.target], False)
    if not targets:
        print(f"Error: No module or file matching '{args.target}'", file=sys.stderr)
        return 1
    for u in targets:
        jpath = get_db_path(u["category"], u["module_name"])
        print(f"# Path: {jpath}")
        if jpath.exists():
            print(jpath.read_text(encoding="utf-8"))
        else:
            print("(Not synced yet. Run 'sync' first.)")
    return 0


def cmd_render(args: argparse.Namespace) -> int:
    out_path = Path(args.output).resolve() if args.output else DEFAULT_PDF_PATH
    built = build_single_pdf(out_path)
    docs = load_all_documented_units()
    print(f"Successfully compiled {len(docs)} module(s) into single PDF: {built}")
    return 0


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Incremental SystemVerilog Documentation & Single-PDF Compiler"
    )
    sub = p.add_subparsers(dest="subcommand", required=True)

    sub.add_parser("status", help="Show documentation status across all SV modules")

    p_sync = sub.add_parser(
        "sync",
        help="Extract/update SV structure for specific module(s)/file(s), --modified, or --all while preserving descriptions",
    )
    p_sync.add_argument("targets", nargs="*", help="Module name(s) or .sv file path(s)")
    p_sync.add_argument("--all", action="store_true", help="Sync all SV modules in rtl/")
    p_sync.add_argument("--modified", action="store_true", help="Sync all modules that are not UP_TO_DATE")

    p_check = sub.add_parser(
        "check",
        help="Verify DV-readiness (SHA freshness + 100% semantic completeness) and optionally --stamp",
    )
    p_check.add_argument("targets", nargs="*", help="Module name(s) or .sv file path(s)")
    p_check.add_argument("--all", action="store_true", help="Check all SV modules in rtl/")
    p_check.add_argument("--stamp", action="store_true", help="Stamp documented_sha256 if complete and synced")
    p_check.add_argument("--json", action="store_true", help="Output machine-readable JSON")

    p_show = sub.add_parser("show", help="Display the JSON documentation record for a module")
    p_show.add_argument("target", help="Module name or .sv file path")

    p_render = sub.add_parser("render", help="Render all documented modules into the single PDF")
    p_render.add_argument(
        "-o", "--output",
        default=str(DEFAULT_PDF_PATH),
        help=f"Output PDF path (default: {DEFAULT_PDF_PATH})",
    )
    return p


def main() -> int:
    parser = build_arg_parser()
    args = parser.parse_args()
    if args.subcommand == "status":
        return cmd_status(args)
    if args.subcommand == "sync":
        return cmd_sync(args)
    if args.subcommand == "check":
        return cmd_check(args)
    if args.subcommand == "show":
        return cmd_show(args)
    if args.subcommand == "render":
        return cmd_render(args)
    return 1


if __name__ == "__main__":
    sys.exit(main())
