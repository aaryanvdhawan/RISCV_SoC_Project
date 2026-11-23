#!/usr/bin/env python3
"""
setup_sv_pathfinder.py - Automated VS Code IDE & sv-pathfinder Setup for RISC-V SoC RTL

Scans `rtl/` for SystemVerilog sources, computes a clean dependency-ordered
`.vscode/rtl.f` filelist (leaving `--top` unset so every independent RTL root is
visible in the hierarchy), configures `.slang/server.json`, `.vscode/settings.json`,
and `.vscode/extensions.json`, and detects or installs OSS CAD Suite for schematics.
"""

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import tarfile
import tempfile
import urllib.request
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

from flow_utils import (  # noqa: E402
    find_project_root,
    print_banner,
    print_error,
    print_info,
    print_success,
    print_warning,
    setup_environment,
)

RECOMMENDED_EXTENSIONS = [
    "heyfey.sv-pathfinder",
    "Hudson-River-Trading.vscode-slang",
    "lramseyer.vaporview",
]

SV_KEYWORDS = {
    "module", "endmodule", "interface", "endinterface", "package", "endpackage",
    "program", "endprogram", "class", "endclass", "function", "endfunction",
    "task", "endtask", "begin", "end", "if", "else", "for", "while", "do",
    "case", "casex", "casez", "endcase", "default", "generate", "endgenerate",
    "genvar", "localparam", "parameter", "typedef", "struct", "enum", "union",
    "logic", "reg", "wire", "bit", "byte", "shortint", "int", "longint",
    "integer", "real", "shortreal", "string", "void", "input", "output",
    "inout", "ref", "signed", "unsigned", "always", "always_ff", "always_comb",
    "always_latch", "initial", "final", "assign", "return", "posedge",
    "negedge", "edge", "or", "and", "not", "import", "export", "modport",
    "clocking", "endclocking", "assert", "assume", "cover", "property",
    "sequence", "for", "foreach", "repeat", "forever", "disable", "fork",
    "join", "join_any", "join_none", "typedef", "packed", "automatic", "static",
}

COMMENT_RE = re.compile(r"//.*?$|/\*.*?\*/", re.MULTILINE | re.DOTALL)
UNIT_DECL_RE = re.compile(
    r"\b(package|interface|module)\s+(?:automatic\s+|static\s+)?([A-Za-z_][A-Za-z0-9_$]*)\b"
)
IMPORT_RE = re.compile(r"\bimport\s+([A-Za-z_][A-Za-z0-9_$]*)\s*::")
INST_RE = re.compile(
    r"(?:^|[;\s\{\}()])([A-Za-z_][A-Za-z0-9_$]*)\s*(?:#\s*\([^;]*?\)\s*)?([A-Za-z_][A-Za-z0-9_$]*)\s*\(",
    re.MULTILINE | re.DOTALL,
)
IFACE_PORT_RE = re.compile(r"\b([A-Za-z_][A-Za-z0-9_$]*)\.(?:master|slave|[A-Za-z_][A-Za-z0-9_$]*)\b")


def strip_sv_comments(text: str) -> str:
    """Remove SystemVerilog single-line and block comments."""
    return COMMENT_RE.sub(" ", text)


def analyze_sv_file(path: Path) -> Tuple[List[Tuple[str, str]], Set[str]]:
    """Return declared `(kind, name)` units and all referenced unit type names."""
    cleaned = strip_sv_comments(path.read_text(encoding="utf-8", errors="ignore"))
    declared = UNIT_DECL_RE.findall(cleaned)

    refs: Set[str] = set(IMPORT_RE.findall(cleaned))
    refs.update(IFACE_PORT_RE.findall(cleaned))
    for unit_type, inst_name in INST_RE.findall(cleaned):
        if unit_type not in SV_KEYWORDS and inst_name not in SV_KEYWORDS:
            refs.add(unit_type)

    return declared, refs


def collect_sv_files(project_root: Path, include_tb: bool = False) -> List[Path]:
    """Collect sorted `.sv` files from `rtl/` (and optionally `Testbenches/`)."""
    files = sorted((project_root / "rtl").rglob("*.sv"))
    if include_tb and (project_root / "Testbenches").is_dir():
        files.extend(sorted((project_root / "Testbenches").glob("*.sv")))
    return files


def order_sv_files(
    project_root: Path, files: List[Path]
) -> Tuple[List[Path], List[str]]:
    """Topologically order SV files (packages/interfaces and leaves first) and find top roots."""
    rel_paths = [p.relative_to(project_root) for p in files]
    unit_to_file: Dict[str, Path] = {}
    file_decls: Dict[Path, List[Tuple[str, str]]] = {}
    file_refs: Dict[Path, Set[str]] = {}

    for rel in rel_paths:
        decls, refs = analyze_sv_file(project_root / rel)
        file_decls[rel] = decls
        file_refs[rel] = refs
        for _, name in decls:
            unit_to_file[name] = rel

    # Build file-level dependency graph: dep_file -> set of files that depend on it
    deps_of: Dict[Path, Set[Path]] = {rel: set() for rel in rel_paths}
    dependents_of: Dict[Path, Set[Path]] = defaultdict(set)
    referenced_units: Set[str] = set()

    for rel in rel_paths:
        for ref in file_refs[rel]:
            if ref in unit_to_file:
                referenced_units.add(ref)
                dep_file = unit_to_file[ref]
                if dep_file != rel:
                    deps_of[rel].add(dep_file)
                    dependents_of[dep_file].add(rel)

    def sort_key(rel: Path) -> Tuple[int, str]:
        kinds = {k for k, _ in file_decls[rel]}
        if "package" in kinds:
            rank = 0
        elif "interface" in kinds:
            rank = 1
        else:
            rank = 2
        return (rank, rel.as_posix())

    ready = sorted([r for r in rel_paths if not deps_of[r]], key=sort_key)
    ordered: List[Path] = []
    remaining = set(rel_paths)

    while ready:
        curr = ready.pop(0)
        ordered.append(curr)
        remaining.discard(curr)
        for nxt in sorted(dependents_of[curr], key=sort_key):
            deps_of[nxt].discard(curr)
            if nxt in remaining and not deps_of[nxt] and nxt not in ready:
                ready.append(nxt)
                ready.sort(key=sort_key)

    if remaining:
        ordered.extend(sorted(remaining, key=sort_key))

    top_roots = sorted(
        name
        for rel in rel_paths
        for kind, name in file_decls[rel]
        if kind == "module" and name not in referenced_units
    )
    return ordered, top_roots


def load_json_object(path: Path) -> Dict:
    """Load a JSON file as a dict, returning `{}` if missing or invalid."""
    if not path.is_file():
        return {}
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except (OSError, json.JSONDecodeError) as exc:
        print_warning(f"Existing {path} could not be parsed as JSON ({exc}); rebuilding cleanly.")
        return {}


def write_json_object(path: Path, data: Dict) -> None:
    """Write formatted JSON object with trailing newline."""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")


def check_yosys_slang(yosys_bin: Path) -> bool:
    """Return True if the given yosys binary supports `read_slang`."""
    try:
        res = subprocess.run(
            [str(yosys_bin), "-Q", "-T", "-p", "help read_slang"],
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        )
        return res.returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def detect_oss_cad_suite(explicit_dir: Optional[str] = None) -> Tuple[Optional[Path], str]:
    """
    Locate an OSS CAD Suite root (parent of `bin/yosys`), or a compatible Yosys prefix.
    Returns `(root_path, description)`.
    """
    candidates: List[Tuple[Path, str]] = []
    if explicit_dir:
        candidates.append((Path(explicit_dir).expanduser(), "explicit --schematic-runtime"))

    for env_var in ("SV_PATHFINDER_SCHEMATIC_RUNTIME", "OSS_CAD_SUITE_DIR"):
        env_dir = os.environ.get(env_var)
        if env_dir:
            candidates.append((Path(env_dir).expanduser(), env_var))

    yosys_on_path = shutil.which("yosys")
    if yosys_on_path:
        candidates.append((Path(yosys_on_path).resolve().parent.parent, "yosys on PATH"))

    home = Path.home()
    candidates.extend([
        (home / ".nix-profile", "~/.nix-profile"),
        (home / "oss-cad-suite", "~/oss-cad-suite"),
        (home / ".local/share/oss-cad-suite", "~/.local/share/oss-cad-suite"),
        (Path("/opt/oss-cad-suite"), "/opt/oss-cad-suite"),
    ])

    seen: Set[Path] = set()
    for root, label in candidates:
        resolved = root.resolve() if root.exists() else root
        if resolved in seen:
            continue
        seen.add(resolved)
        yosys_bin = root / "bin" / "yosys"
        if not yosys_bin.is_file():
            continue
        has_slang = check_yosys_slang(yosys_bin)
        is_oss_cad = (root / "environment").is_file() or "oss-cad-suite" in str(root).lower()
        if is_oss_cad or has_slang:
            note = f"{label} (read_slang={'yes' if has_slang else 'plugin/bundled'})"
            return root, note
        # Keep Nix/standalone yosys only as last-resort fallback warning
        return root, f"{label} (warning: read_slang not detected; full OSS CAD Suite recommended)"

    return None, "not found"


def install_oss_cad_suite(target_dir: Path) -> Path:
    """Download and extract the latest Linux x64 OSS CAD Suite release into `target_dir`."""
    api_url = "https://api.github.com/repos/YosysHQ/oss-cad-suite-build/releases/latest"
    print_info("Fetching release", api_url)
    req = urllib.request.Request(api_url, headers={"User-Agent": "riscv-soc-setup"})
    with urllib.request.urlopen(req, timeout=30) as resp:
        release = json.loads(resp.read().decode("utf-8"))

    asset_url = None
    asset_name = None
    for asset in release.get("assets", []):
        name = asset.get("name", "")
        if "linux-x64" in name and name.endswith(".tgz"):
            asset_url = asset["browser_download_url"]
            asset_name = name
            break

    if not asset_url:
        raise RuntimeError("Could not find a linux-x64 .tgz asset in latest oss-cad-suite-build release.")

    target_dir = target_dir.expanduser().resolve()
    parent_dir = target_dir.parent
    parent_dir.mkdir(parents=True, exist_ok=True)

    with tempfile.TemporaryDirectory(prefix="oss-cad-suite-") as tmp:
        archive_path = Path(tmp) / asset_name
        print_info("Downloading", asset_url)
        urllib.request.urlretrieve(asset_url, archive_path)

        print_info("Extracting", f"{archive_path.name} -> {parent_dir}")
        with tarfile.open(archive_path, "r:gz") as tar:
            tar.extractall(path=parent_dir)

        extracted_dir = parent_dir / "oss-cad-suite"
        if extracted_dir != target_dir and extracted_dir.is_dir():
            if target_dir.exists():
                shutil.rmtree(target_dir)
            extracted_dir.rename(target_dir)

    if not (target_dir / "bin" / "yosys").is_file():
        raise RuntimeError(f"Extraction finished, but {target_dir / 'bin' / 'yosys'} was not found.")

    return target_dir


def write_filelist(
    project_root: Path,
    filelist_path: Path,
    ordered_files: List[Path],
    top_roots: List[str],
    explicit_top: Optional[str] = None,
    relative_to_root: bool = False,
) -> None:
    """Write a `.f` filelist with paths relative to either the workspace root (`-f`) or the `.f` directory (`-F`)."""
    filelist_path.parent.mkdir(parents=True, exist_ok=True)
    base_dir = project_root if relative_to_root else filelist_path.parent
    rel_label = "workspace root" if relative_to_root else f"this file's directory ({filelist_path.parent.name}/)"
    lines = [
        "// Auto-generated by scripts/setup_sv_pathfinder.py (`./flow.py pathfinder`).",
        f"// Paths are relative to {rel_label}.",
        f"// Discovered independent RTL roots: {', '.join(top_roots) if top_roots else '(none)'}",
    ]
    if explicit_top:
        lines.append(f"--top {explicit_top}")
    else:
        lines.append("// No --top set so all independent RTL roots elaborate together.")
    lines.append("")
    for rel_to_root in ordered_files:
        rel_path = Path(os.path.relpath(project_root / rel_to_root, base_dir))
        lines.append(rel_path.as_posix())
    lines.append("")
    filelist_path.write_text("\n".join(lines), encoding="utf-8")


def configure_vscode_workspace(
    project_root: Path,
    filelist_rel: str,
    schematic_runtime: Optional[Path],
    compiler: str,
    waveform_format: str,
    elaboration_mode: str,
) -> None:
    """Create or merge `.slang/server.json`, `.vscode/extensions.json`, and `.vscode/settings.json`."""
    # 1. .slang/server.json (for Hudson-River-Trading.vscode-slang)
    slang_cfg_path = project_root / ".slang" / "server.json"
    slang_cfg = load_json_object(slang_cfg_path)
    slang_cfg["build"] = filelist_rel
    write_json_object(slang_cfg_path, slang_cfg)

    # 2. .vscode/extensions.json
    ext_path = project_root / ".vscode" / "extensions.json"
    ext_cfg = load_json_object(ext_path)
    recs = ext_cfg.get("recommendations", [])
    if not isinstance(recs, list):
        recs = []
    for ext_id in RECOMMENDED_EXTENSIONS:
        if ext_id not in recs:
            recs.append(ext_id)
    ext_cfg["recommendations"] = recs
    write_json_object(ext_path, ext_cfg)

    # 3. .vscode/settings.json
    fmt_map = {
        "hex": "hexadecimal",
        "hexadecimal": "hexadecimal",
        "dec": "decimal",
        "decimal": "decimal",
        "bin": "binary",
        "binary": "binary",
    }
    settings_path = project_root / ".vscode" / "settings.json"
    settings = load_json_object(settings_path)
    settings.pop("sv-pathfinder.inlineWaveformValueFormat", None)
    settings.pop("sv-pathfinder.ossCadSuitePath", None)
    settings["sv-pathfinder.compiler"] = compiler
    settings["sv-pathfinder.showModulesView"] = True
    settings["sv-pathfinder.valueAnnotationFormat"] = fmt_map[waveform_format]
    settings["sv-pathfinder.schematicElaborationMode"] = elaboration_mode
    if schematic_runtime is not None:
        settings["sv-pathfinder.schematicRuntimePath"] = str(schematic_runtime)
    write_json_object(settings_path, settings)


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Automate VS Code sv-pathfinder, slang-server, and schematic configuration."
    )
    parser.add_argument(
        "--top",
        default=None,
        help="Optional explicit --top module for .vscode/rtl.f (default: omit to show all roots).",
    )
    parser.add_argument(
        "--include-tb",
        action="store_true",
        help="Also include Testbenches/*.sv in .vscode/rtl.f.",
    )
    parser.add_argument(
        "--compiler",
        choices=("slang-server", "Surelog"),
        default="slang-server",
        help="Compiler backend for sv-pathfinder (default: slang-server).",
    )
    parser.add_argument(
        "--waveform-format",
        choices=("hexadecimal", "decimal", "binary", "hex", "dec", "bin"),
        default="hexadecimal",
        help="Inline waveform value display format (default: hexadecimal).",
    )
    parser.add_argument(
        "--elaboration-mode",
        choices=("full", "shallow"),
        default="full",
        help="Schematic elaboration mode (default: full).",
    )
    parser.add_argument(
        "--schematic-runtime",
        "--oss-cad-dir",
        dest="schematic_runtime",
        default=None,
        help="Explicit directory containing bin/yosys (e.g. ~/.nix-profile or ~/oss-cad-suite).",
    )
    parser.add_argument(
        "--install-oss-cad",
        action="store_true",
        help="Download and install the latest Linux x64 OSS CAD Suite into ~/oss-cad-suite.",
    )
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    project_root = find_project_root()
    setup_environment(project_root)

    print_banner("sv-pathfinder IDE Setup", f"Workspace: {project_root.name}")

    sv_files = collect_sv_files(project_root, include_tb=args.include_tb)
    if not sv_files:
        print_error("No .sv files found under rtl/.")
        return 1

    ordered_files, top_roots = order_sv_files(project_root, sv_files)
    filelist_rel = ".vscode/rtl.f"
    slang_build_rel = ".slang/build.f"
    write_filelist(
        project_root,
        project_root / filelist_rel,
        ordered_files,
        top_roots,
        explicit_top=args.top,
        relative_to_root=False,
    )
    write_filelist(
        project_root,
        project_root / slang_build_rel,
        ordered_files,
        top_roots,
        explicit_top=args.top,
        relative_to_root=True,
    )

    oss_cad_root: Optional[Path] = None
    oss_cad_note = "not found"
    if args.install_oss_cad:
        target = (
            Path(args.schematic_runtime).expanduser()
            if args.schematic_runtime
            else (Path.home() / "oss-cad-suite")
        )
        try:
            oss_cad_root = install_oss_cad_suite(target)
            oss_cad_note = f"installed to {oss_cad_root}"
        except Exception as exc:
            print_error(f"Failed to install OSS CAD Suite: {exc}")
            return 1
    else:
        oss_cad_root, oss_cad_note = detect_oss_cad_suite(args.schematic_runtime)

    configure_vscode_workspace(
        project_root=project_root,
        filelist_rel=slang_build_rel,
        schematic_runtime=oss_cad_root,
        compiler=args.compiler,
        waveform_format=args.waveform_format,
        elaboration_mode=args.elaboration_mode,
    )

    print_info("RTL Files Indexed", len(ordered_files))
    print_info("Top-Level Roots", ", ".join(top_roots) if top_roots else "(none)")
    print_info("Generated Filelist", f"{filelist_rel} (Verilator/sv-pathfinder), {slang_build_rel} (slang-server)")
    print_info("slang-server Config", ".slang/server.json")
    print_info("VS Code Settings", ".vscode/settings.json")
    print_info("Extensions Config", ".vscode/extensions.json")
    print_info("Schematic Backend", f"{oss_cad_root} ({oss_cad_note})" if oss_cad_root else "Not installed yet")

    if oss_cad_root is None:
        print_warning(
            "No Yosys (`read_slang`) runtime was detected inside the current environment.\n"
            "  Note: sv-pathfinder can also download its own schematic runtime on first 'Show Schematic',\n"
            "  or run `./flow.py pathfinder` directly in your WSL2 shell to auto-detect ~/.nix-profile."
        )

    print_success("IDE configuration complete. In VS Code, run `sv-pathfinder: Open Design` -> `.vscode/rtl.f`.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
