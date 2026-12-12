#!/usr/bin/env bash
# ==============================================================================
# setup.sh - Clean WSL/Linux Toolchain Installer for RISC-V SoC Project
# ==============================================================================
# Performs a clean uninstall and fresh installation of:
#   1. Verilator   (built from latest upstream release tag into /usr/local)
#   2. LibreLane   (installed via Nix + FOSSi binary cache, full EDA toolchain)
#   3. OpenRAM     (cloned into $HOME/.openram + Sky130 SRAM cell collateral)
#   4. cocotb      (isolated Python venv in $REPO_ROOT/.venv-cocotb with cocotbext-axi & pytest)
#   5. env.sh      (regenerated in the repository root)
#
# USAGE:
#   ./setup.sh [OPTIONS]
#
# OPTIONS:
#   -y, --yes                 Skip confirmation prompt before clean uninstall
#   --skip-uninstall          Keep existing tool installations (upgrade/repair only)
#   --keep-nix                Keep Nix itself installed (only wipe Nix EDA profile)
#   --skip-verilator          Skip building/reinstalling Verilator (keeps current)
#   --skip-smoke              Skip end-of-install smoke tests
#   --verilator-tag <TAG>     Build a specific Verilator git tag (default: latest)
#   --librelane-ref <REF>     LibreLane git ref/tag (default: latest GitHub release)
#   --jobs <N>                Parallel build jobs for Verilator (default: RAM-safe)
#   --pdk-root <PATH>         Target PDK directory (default: $HOME/pdk)
#   --openram-dir <PATH>      Target OpenRAM directory (default: $HOME/.openram)
#   -h, --help                Show this help message
# ==============================================================================
#
# PRE-SETUP WSL BOOTSTRAP & AUTOMATICALLY INSTALLED PACKAGES:
# ------------------------------------------------------------------------------
#   0. Pre-Clone WSL Bootstrap (install manually in WSL before cloning this repo):
#      - To clone and authenticate with GitHub before running ./setup.sh:
#          sudo apt-get update && sudo apt-get install -y git gh
#          gh auth login
#
#   1. System / Build Prerequisites (auto-installed by Step 2 via Debian/Ubuntu apt):
#      - Core toolchain : git, curl, xz-utils, ca-certificates, build-essential,
#                         autoconf, flex, bison, ccache, help2man, pkg-config
#      - Perl / Python  : perl, perl-doc, python3, python3-pip, python3-dev,
#                         python3-venv
#      - Perf / libs    : libgoogle-perftools-dev, numactl, zlib1g, zlib1g-dev,
#                         liblz4-dev, plus optional libfl2, libfl-dev,
#                         libjemalloc-dev (depending on distro release)
#   2. Verilator (compiled from source -> /usr/local/bin/verilator*):
#      - Source         : https://github.com/verilator/verilator.git
#                         (checks out latest release tag 'v*', or --verilator-tag)
#   3. Nix, LibreLane & Standalone EDA Tools (~/.nix-profile, /nix):
#      - Nix Installer  : https://artifacts.nixos.org/nix-installer
#      - Binary Cache   : https://nix-cache.fossi-foundation.org (FOSSi)
#      - LibreLane      : github:librelane/librelane (latest GitHub release tag,
#                         or --librelane-ref; fallback overlay disables iverilog
#                         check suite if local sandbox/WSL tests fail)
#      - Extra EDA tools: github:fossi-foundation/nix-eda#{yosys,yosys-sby,magic,netgen}
#      - Formal Solvers : nixpkgs#{z3,bitwuzla} (for SymbiYosys / sby)
#   4. OpenRAM & Sky130 PDK Collateral ($OPENRAM_DIR, $PDK_ROOT):
#      - OpenRAM Source : https://github.com/VLSIDA/OpenRAM.git (depth=1)
#                         (populates its Nix devShell venv at
#                          $OPENRAM_DIR/compiler/.venv with requirements.txt)
#      - Repo Python    : pyyaml (pip --user; PyPI 'argparse' is stripped out so
#                         Python 3 stdlib argparse is never shadowed)
#      - Sky130 PDK     : OpenRAM `make sky130-pdk sky130-install` (clones
#                         skywater-pdk + sky130_fd_bd_sram and fetches Ciel Sky130)
#                         + LibreLane Ciel Sky130 download during first run.
# ==============================================================================

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$SCRIPT_DIR"

ASSUME_YES=0
SKIP_UNINSTALL=0
KEEP_NIX=0
SKIP_VERILATOR=0
SKIP_SMOKE=0
VERILATOR_TAG=""
LIBRELANE_REF=""
USER_JOBS=""
PDK_ROOT="${PDK_ROOT:-$HOME/pdk}"
OPENRAM_DIR="${OPENRAM_DIR:-$HOME/.openram}"
BUILD_TMP=""
LOG_FILE="$REPO_ROOT/setup.log"

compute_safe_jobs() {
    local cpus mem_gb mem_jobs
    cpus="$(nproc 2>/dev/null || echo 4)"
    mem_gb="$(awk '/MemTotal/ {printf "%d", $2/1024/1024}' /proc/meminfo 2>/dev/null || echo 8)"
    # Cap parallel C++/Nix jobs at ~1 per 2.5 GB RAM (minimum 1) to avoid WSL2 OOM crashes
    mem_jobs=$(( (mem_gb * 10) / 25 ))
    if (( mem_jobs < 1 )); then
        mem_jobs=1
    fi
    if (( cpus < mem_jobs )); then
        echo "$cpus"
    else
        echo "$mem_jobs"
    fi
}

# ------------------------------------------------------------------------------
# Colors & Logging
# ------------------------------------------------------------------------------
BOLD='\033[1m'
CYAN='\033[36m'
GREEN='\033[32m'
YELLOW='\033[33m'
RED='\033[31m'
RESET='\033[0m'

info()    { echo -e "${BOLD}${CYAN}[INFO]${RESET} $*"; }
success() { echo -e "${BOLD}${GREEN}[OK]${RESET}   $*"; }
warn()    { echo -e "${BOLD}${YELLOW}[WARN]${RESET} $*"; }
err()     { echo -e "${BOLD}${RED}[ERR]${RESET}  $*" >&2; }

cleanup() {
    if [[ -n "${BUILD_TMP}" && -d "${BUILD_TMP}" ]]; then
        rm -rf "${BUILD_TMP}"
    fi
}
trap cleanup EXIT

usage() {
    sed -n '2,26p' "$0" | sed 's/^# \{0,1\}//'
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        -y|--yes)
            ASSUME_YES=1
            shift
            ;;
        --skip-uninstall)
            SKIP_UNINSTALL=1
            shift
            ;;
        --keep-nix)
            KEEP_NIX=1
            shift
            ;;
        --skip-verilator)
            SKIP_VERILATOR=1
            shift
            ;;
        --skip-smoke)
            SKIP_SMOKE=1
            shift
            ;;
        --verilator-tag)
            VERILATOR_TAG="${2:?Missing value for --verilator-tag}"
            shift 2
            ;;
        --librelane-ref)
            LIBRELANE_REF="${2:?Missing value for --librelane-ref}"
            shift 2
            ;;
        --jobs)
            USER_JOBS="${2:?Missing value for --jobs}"
            shift 2
            ;;
        --pdk-root)
            PDK_ROOT="${2:?Missing value for --pdk-root}"
            shift 2
            ;;
        --openram-dir)
            OPENRAM_DIR="${2:?Missing value for --openram-dir}"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            err "Unknown option: $1"
            usage
            exit 1
            ;;
    esac
done

# ------------------------------------------------------------------------------
# Helpers
# ------------------------------------------------------------------------------
is_wsl() {
    grep -qiE 'microsoft|wsl' /proc/version 2>/dev/null
}

pip_supports_break_system() {
    python3 -m pip install --help 2>/dev/null | grep -q -- '--break-system-packages'
}

pip_user_install() {
    if pip_supports_break_system; then
        python3 -m pip install --user --break-system-packages "$@"
    else
        python3 -m pip install --user "$@"
    fi
}

pip_uninstall() {
    if pip_supports_break_system; then
        python3 -m pip uninstall -y --break-system-packages "$@" >/dev/null 2>&1 || true
    else
        python3 -m pip uninstall -y "$@" >/dev/null 2>&1 || true
    fi
}

# Locate the Nix daemon/single-user profile script and prepend Nix profile binaries to PATH.
source_nix_env() {
    if [[ -f /nix/var/nix/profiles/default/etc/profile.d/nix-daemon.sh ]]; then
        # shellcheck disable=SC1091
        set +u
        source /nix/var/nix/profiles/default/etc/profile.d/nix-daemon.sh
        set -u
    elif [[ -f "$HOME/.nix-profile/etc/profile.d/nix.sh" ]]; then
        # shellcheck disable=SC1091
        set +u
        source "$HOME/.nix-profile/etc/profile.d/nix.sh"
        set -u
    fi
    export PATH="$HOME/.nix-profile/bin:/nix/var/nix/profiles/default/bin:$PATH"
}

# Restart Nix background daemon (systemd or non-systemd WSL) so nix.conf changes take effect.
ensure_nix_daemon() {
    # Single-user Nix has no daemon socket; multi-user / Determinate Nix uses nix-daemon or determinate-nixd
    if command -v systemctl >/dev/null 2>&1 && [[ -d /run/systemd/system ]]; then
        if systemctl list-unit-files determinate-nixd.service >/dev/null 2>&1 && \
           systemctl list-unit-files determinate-nixd.service | grep -q 'determinate-nixd'; then
            sudo systemctl restart determinate-nixd || true
        fi
        if systemctl list-unit-files nix-daemon.service >/dev/null 2>&1 && \
           systemctl list-unit-files nix-daemon.service | grep -q 'nix-daemon'; then
            sudo systemctl restart nix-daemon || true
        fi
    elif [[ -d /nix/var/nix/daemon-socket ]] || pgrep -x nix-daemon >/dev/null 2>&1 || \
         [[ -x /nix/var/nix/profiles/default/bin/nix-daemon ]]; then
        sudo pkill -x nix-daemon >/dev/null 2>&1 || true
        if [[ -x /nix/var/nix/profiles/default/bin/nix-daemon ]]; then
            sudo bash -c 'nohup /nix/var/nix/profiles/default/bin/nix-daemon >/tmp/nix-daemon.log 2>&1 &'
            sleep 2
        fi
    fi
}

# Idempotently append a configuration directive to a Nix config file (user or system-wide).
append_nix_conf_line() {
    local conf_file="$1"
    local line="$2"
    local use_sudo="$3"
    if [[ "$use_sudo" == "1" ]]; then
        sudo mkdir -p "$(dirname "$conf_file")"
        if ! sudo grep -qxF "$line" "$conf_file" 2>/dev/null; then
            echo "$line" | sudo tee -a "$conf_file" >/dev/null
        fi
    else
        mkdir -p "$(dirname "$conf_file")"
        if ! grep -qxF "$line" "$conf_file" 2>/dev/null; then
            echo "$line" >> "$conf_file"
        fi
    fi
}

# Register nix-command/flakes and the FOSSi Foundation binary cache so LibreLane
# and EDA tools download prebuilt binaries instead of compiling LLVM/OpenROAD locally.
# Adding the invoking user to extra-trusted-users lets the Nix daemon accept flake substituters.
configure_nix_cache() {
    local current_user
    current_user="$(id -un)"
    local user_lines=(
        "extra-experimental-features = nix-command flakes"
        "extra-substituters = https://nix-cache.fossi-foundation.org"
        "extra-trusted-public-keys = nix-cache.fossi-foundation.org:3+K59iFwXqKsL7BNu6Guy0v+uTlwsxYQxjspXzqLYQs="
    )
    local system_lines=(
        "${user_lines[@]}"
        "extra-trusted-users = root ${current_user}"
    )
    for line in "${user_lines[@]}"; do
        append_nix_conf_line "$HOME/.config/nix/nix.conf" "$line" 0
    done
    if [[ -d /etc/nix ]]; then
        for line in "${system_lines[@]}"; do
            append_nix_conf_line "/etc/nix/nix.conf" "$line" 1
            # Determinate Nix includes /etc/nix/nix.custom.conf and may manage nix.conf
            if [[ -f /etc/nix/nix.custom.conf ]] || grep -q 'nix\.custom\.conf' /etc/nix/nix.conf 2>/dev/null; then
                append_nix_conf_line "/etc/nix/nix.custom.conf" "$line" 1
            fi
        done
    fi
    ensure_nix_daemon
}

if [[ -n "$USER_JOBS" ]]; then
    JOBS="$USER_JOBS"
else
    JOBS="$(compute_safe_jobs)"
fi

# Persist full output to setup.log so logs survive if an editor terminal disconnects
: > "$LOG_FILE"
exec > >(tee -a "$LOG_FILE") 2>&1

# ------------------------------------------------------------------------------
# Pre-flight Checks
# ------------------------------------------------------------------------------
info "Logging full output to: $LOG_FILE"
info "Using RAM-safe parallel job limit: JOBS=$JOBS"
if ! command -v apt-get >/dev/null 2>&1; then
    err "This script expects a Debian/Ubuntu Linux or WSL environment with apt-get."
    exit 1
fi

format_tenths_gib() {
    local tenths="$1"
    printf "%d.%d GiB" "$((tenths / 10))" "$((tenths % 10))"
}

df_avail_human() {
    df -Ph "$1" 2>/dev/null | awk 'NR==2 {print $(NF-2)}' || echo "unknown"
}

df_avail_gib() {
    df -PBG "$1" 2>/dev/null | awk 'NR==2 {gsub(/G/, "", $(NF-2)); print $(NF-2)+0}' || echo "0"
}

print_disk_space_estimate() {
    # Calibrated against a clean Ubuntu/WSL install of this toolchain (1 unit = 0.1 GiB)
    local nix_tenths=110      # /nix (~11G: LibreLane, yosys/magic/netgen, OpenRAM Nix devShell)
    local pdk_tenths=55       # $PDK_ROOT (~5.5G: skywater-pdk + dual ciel sky130 versions)
    local openram_tenths=1    # $OPENRAM_DIR (~91M incl. .venv)
    local verilator_tenths=3  # /usr/local verilator binaries & headers (~275M)
    local smoke_tenths=2      # LibreLane/test_run/smoke_alu (160M) + OpenRAM/test_run/smoke_sram_1kb (11M)
    local tmp_tenths=20       # Peak /tmp scratch during Verilator clone & C++ compile (~2.0G, cleaned on exit)

    if [[ "$SKIP_VERILATOR" -eq 1 ]]; then
        verilator_tenths=0
        tmp_tenths=1
    fi
    if [[ "$SKIP_SMOKE" -eq 1 ]]; then
        smoke_tenths=0
    fi

    local persistent_tenths=$((nix_tenths + pdk_tenths + openram_tenths + verilator_tenths + smoke_tenths))
    local home_avail_h home_avail_g tmp_avail_h tmp_avail_g
    home_avail_h="$(df_avail_human "$HOME")"
    home_avail_g="$(df_avail_gib "$HOME")"
    tmp_avail_h="$(df_avail_human /tmp)"
    tmp_avail_g="$(df_avail_gib /tmp)"

    echo ""
    info "Estimated Disk Space Requirement (calibrated):"
    printf "  - %-48s : ~%s\n" "Nix store & LibreLane/EDA tools (/nix)" "$(format_tenths_gib "$nix_tenths")"
    printf "  - %-48s : ~%s\n" "Sky130 PDK ($PDK_ROOT)" "$(format_tenths_gib "$pdk_tenths")"
    printf "  - %-48s : ~%s%s\n" "Verilator (/usr/local)" "$(format_tenths_gib "$verilator_tenths")" "$([[ "$SKIP_VERILATOR" -eq 1 ]] && echo " [kept existing]")"
    printf "  - %-48s : ~%s\n" "OpenRAM ($OPENRAM_DIR)" "$(format_tenths_gib "$openram_tenths")"
    printf "  - %-48s : ~%s%s\n" "Smoke-test artifacts" "$(format_tenths_gib "$smoke_tenths")" "$([[ "$SKIP_SMOKE" -eq 1 ]] && echo " [skipped]")"
    echo "  ------------------------------------------------------------------"
    printf "  - %-48s : ~%s\n" "Total persistent footprint" "$(format_tenths_gib "$persistent_tenths")"
    printf "  - %-48s : ~%s\n" "Peak temporary /tmp scratch (cleaned on exit)" "$(format_tenths_gib "$tmp_tenths")"
    printf "  - %-48s : %s on \$HOME, %s on /tmp\n" "Available space right now" "$home_avail_h" "$tmp_avail_h"
    if [[ "$SKIP_UNINSTALL" -eq 0 ]] && [[ -d /nix || -d "$PDK_ROOT" ]]; then
        echo "    (Clean uninstall will first reclaim space currently used by existing tools.)"
    fi

    if (( home_avail_g > 0 && home_avail_g < 20 )); then
        warn "Low free space on \$HOME ($home_avail_h available; ~20 GiB recommended)."
    fi
    if [[ "$SKIP_VERILATOR" -eq 0 ]] && (( tmp_avail_g > 0 && tmp_avail_g < 3 )); then
        warn "Low free space on /tmp ($tmp_avail_h available; ~$(format_tenths_gib "$tmp_tenths") temporary scratch needed for Verilator build)."
    fi
}

if is_wsl; then
    info "Detected WSL environment."
else
    info "Detected native Linux environment."
fi

print_disk_space_estimate

if [[ "$SKIP_UNINSTALL" -eq 0 && "$ASSUME_YES" -eq 0 ]]; then
    echo ""
    warn "Clean install requested. This will REMOVE existing installations & test artifacts:"
    echo "  - Verilator (apt package, /usr/local/bin/verilator*, verif/**/build/, obj_dir/)"
    if [[ "$KEEP_NIX" -eq 0 ]]; then
        echo "  - LibreLane & Nix EDA tools (Nix, /nix, /etc/nix, ~/.nix-profile, ~/.config/nix, ~/.cache/nix)"
    else
        echo "  - LibreLane & Nix EDA profile packages (~/.nix-profile) [keeping Nix daemon/store]"
    fi
    echo "  - Pip EDA & OpenRAM packages (~/.local librelane/ciel/openram deps, pip cache)"
    echo "  - OpenRAM ($OPENRAM_DIR including .venv)"
    echo "  - cocotb Python venv ($REPO_ROOT/.venv-cocotb & verif/cocotb/sim_build)"
    echo "  - Sky130 PDK ($PDK_ROOT, ~/.ciel, ~/.volare)"
    echo "  - Generated env.sh and smoke-test outputs (LibreLane/test_run/smoke_alu, OpenRAM/test_run/smoke_sram_1kb)"
    echo ""
    read -r -p "Proceed with clean uninstall and reinstall? [y/N]: " reply
    if [[ ! "$reply" =~ ^[Yy]$ ]]; then
        info "Aborted by user."
        exit 0
    fi
fi

# Refresh sudo credentials early
sudo -v

# ------------------------------------------------------------------------------
# Step 1: Clean Uninstall
# ------------------------------------------------------------------------------
if [[ "$SKIP_UNINSTALL" -eq 0 ]]; then
    info "Step 1/6: Removing existing Verilator, Nix/LibreLane, OpenRAM, PDK, and test artifacts..."

    # Verilator (apt + previous source installs in /usr/local + compiled sim builds)
    if [[ "$SKIP_VERILATOR" -eq 0 ]]; then
        if dpkg -s verilator >/dev/null 2>&1; then
            sudo apt-get remove -y verilator || true
        fi
        sudo rm -rf /usr/local/bin/verilator* /usr/local/share/verilator \
            /usr/local/share/man/man1/verilator* /usr/local/share/pkgconfig/verilator.pc
        find "$REPO_ROOT/verif" -type d -name build -exec rm -rf {} + 2>/dev/null || true
        rm -rf "$REPO_ROOT/obj_dir"
    fi

    # Pip-installed EDA packages, OpenRAM requirements, pip cache & stdlib-shadowing argparse
    if [[ -f "$OPENRAM_DIR/requirements.txt" ]]; then
        mapfile -t openram_pip_pkgs < <(
            grep -viE '^\s*(#.*)?$' "$OPENRAM_DIR/requirements.txt" \
                | sed -E 's/[=<>!~;\[ ].*//' \
                | tr -d '[:space:]' \
                | grep -v '^$' || true
        )
        if [[ ${#openram_pip_pkgs[@]} -gt 0 ]]; then
            pip_uninstall "${openram_pip_pkgs[@]}"
        fi
    fi
    pip_uninstall librelane openlane ciel volare argparse pyyaml
    python3 -m pip cache purge >/dev/null 2>&1 || true
    rm -rf "$HOME/.cache/pip"
    rm -f "$HOME/.local/bin/librelane" "$HOME/.local/bin/openlane" \
        "$HOME/.local/bin/ciel" "$HOME/.local/bin/volare"
    rm -rf "$HOME"/.local/lib/python*/site-packages/argparse* \
        "$HOME"/.local/lib/python*/site-packages/librelane* \
        "$HOME"/.local/lib/python*/site-packages/ciel* \
        "$HOME"/.local/lib/python*/site-packages/volare*

    # Clean existing Nix profile packages & optionally uninstall Nix completely
    source_nix_env
    if command -v nix-env >/dev/null 2>&1; then
        mapfile -t legacy_pkgs < <(nix-env -q 2>/dev/null || true)
        if [[ ${#legacy_pkgs[@]} -gt 0 ]]; then
            info "Removing legacy nix-env packages: ${legacy_pkgs[*]}"
            nix-env -e "${legacy_pkgs[@]}" || true
        fi
    fi
    if command -v nix >/dev/null 2>&1; then
        while IFS= read -r idx; do
            [[ -n "$idx" ]] && nix profile remove "$idx" >/dev/null 2>&1 || true
        done < <(nix profile list --json 2>/dev/null | python3 -c '
import json, sys
try:
    data = json.load(sys.stdin)
    for name in data.get("elements", {}).keys():
        print(name)
except Exception:
    pass
' 2>/dev/null || true)
    fi

    if [[ "$KEEP_NIX" -eq 0 ]]; then
        if [[ -x /nix/nix-installer ]]; then
            info "Uninstalling Nix via /nix/nix-installer..."
            sudo /nix/nix-installer uninstall --no-confirm || true
        elif command -v nix >/dev/null 2>&1; then
            info "Purging Nix store and removing standard Nix installation..."
            nix-collect-garbage -d >/dev/null 2>&1 || true
            if command -v systemctl >/dev/null 2>&1 && [[ -d /run/systemd/system ]]; then
                sudo systemctl stop nix-daemon.socket nix-daemon.service determinate-nixd.service 2>/dev/null || true
                sudo systemctl disable nix-daemon.socket nix-daemon.service determinate-nixd.service 2>/dev/null || true
            fi
            sudo pkill -x nix-daemon >/dev/null 2>&1 || true
            sudo rm -rf /nix /etc/nix /etc/profile.d/nix.sh /etc/profile.d/nix-daemon.sh
        fi
        rm -rf "$HOME/.nix-profile" "$HOME/.nix-defexpr" "$HOME/.nix-channels" \
            "$HOME/.config/nix" "$HOME/.cache/nix" "$HOME/.local/state/nix"
        unset NIX_PROFILES NIX_SSL_CERT_FILE NIX_PATH || true
        hash -r
    fi

    # OpenRAM, cocotb venv, PDK directories, and generated env/smoke-test outputs
    rm -rf "$OPENRAM_DIR" "$PDK_ROOT" "$HOME/.ciel" "$HOME/.volare"
    rm -rf "$REPO_ROOT/.venv-cocotb" "$REPO_ROOT/verif/cocotb/sim_build"
    rm -f "$REPO_ROOT/env.sh"
    rm -rf "$REPO_ROOT/LibreLane/test_run/smoke_alu" "$REPO_ROOT/OpenRAM/test_run/smoke_sram_1kb"

    # Clear ccache if installed so Verilator compiles cleanly
    if command -v ccache >/dev/null 2>&1; then
        ccache -C >/dev/null 2>&1 || true
    fi

    success "Previous installations cleaned."
else
    info "Step 1/6: Skipping clean uninstall (--skip-uninstall)."
fi

# ------------------------------------------------------------------------------
# Step 2: System Prerequisites (apt)
# ------------------------------------------------------------------------------
info "Step 2/6: Installing system build & runtime prerequisites via apt..."
sudo apt-get update
sudo apt-get install -y \
    git curl xz-utils ca-certificates \
    build-essential autoconf flex bison ccache help2man perl perl-doc \
    python3 python3-pip python3-dev python3-venv pkg-config \
    libgoogle-perftools-dev numactl zlib1g zlib1g-dev liblz4-dev

# Optional flex/jemalloc packages (names vary across Ubuntu/Debian releases)
for opt_pkg in libfl2 libfl-dev libjemalloc-dev; do
    if apt-cache show "$opt_pkg" >/dev/null 2>&1; then
        sudo apt-get install -y "$opt_pkg" || true
    fi
done

success "System prerequisites installed."

# ------------------------------------------------------------------------------
# Step 3: Build & Install Verilator from Source
# ------------------------------------------------------------------------------
# Temporary working directory under /tmp for Verilator source build, Nix
# installer download, and optional flake wrapper (auto-deleted by EXIT trap).
BUILD_TMP="$(mktemp -d /tmp/riscv_soc_setup.XXXXXX)"

if [[ "$SKIP_VERILATOR" -eq 0 ]]; then
    info "Step 3/6: Building Verilator from upstream source..."
    VERILATOR_SRC="$BUILD_TMP/verilator"

    # Clone upstream Verilator and check out either the requested --verilator-tag
    # or the newest stable semantic release tag ('vX.Y' / 'vX.Y.Z').
    git clone https://github.com/verilator/verilator.git "$VERILATOR_SRC"
    pushd "$VERILATOR_SRC" >/dev/null

    if [[ -z "$VERILATOR_TAG" ]]; then
        VERILATOR_TAG="$(git tag -l 'v[0-9]*' | grep -E '^v[0-9]+\.[0-9]+(\.[0-9]+)?$' | sort -V | tail -n 1)"
    fi
    if [[ -n "$VERILATOR_TAG" ]]; then
        info "Checking out Verilator release tag: $VERILATOR_TAG"
        git checkout "$VERILATOR_TAG"
    else
        warn "No release tag found; building default branch."
    fi

    # Clear VERILATOR_ROOT so configure targets /usr/local instead of a stale install,
    # then compile with the RAM-safe $JOBS cap and wipe old DV build/ caches.
    unset VERILATOR_ROOT
    autoconf
    ./configure
    make -j"$JOBS"
    sudo make install

    popd >/dev/null
    export PATH="/usr/local/bin:$PATH"
    find "$REPO_ROOT/verif" -type d -name build -exec rm -rf {} + 2>/dev/null || true
    success "Verilator installed: $(/usr/local/bin/verilator --version)"
else
    info "Step 3/6: Skipping Verilator build (--skip-verilator)."
    export PATH="/usr/local/bin:$PATH"
fi

# ------------------------------------------------------------------------------
# Step 4: Install/Configure Nix + LibreLane + EDA Tools
# ------------------------------------------------------------------------------
info "Step 4/6: Configuring Nix + FOSSi binary cache and installing LibreLane..."
source_nix_env

# Bootstrap Nix via the Determinate/NixOS installer with flakes & FOSSi substituter enabled.
if ! command -v nix >/dev/null 2>&1; then
    info "Nix not found; installing Nix via Determinate/NixOS installer..."
    curl --proto '=https' --tlsv1.2 -fsSL https://artifacts.nixos.org/nix-installer -o "$BUILD_TMP/nix-installer"
    chmod +x "$BUILD_TMP/nix-installer"
    "$BUILD_TMP/nix-installer" install --no-confirm \
        --extra-conf "extra-substituters = https://nix-cache.fossi-foundation.org" \
        --extra-conf "extra-trusted-public-keys = nix-cache.fossi-foundation.org:3+K59iFwXqKsL7BNu6Guy0v+uTlwsxYQxjspXzqLYQs=" \
        --extra-conf "extra-experimental-features = nix-command flakes"
    source_nix_env
fi

configure_nix_cache

# Resolve the latest tagged LibreLane release from GitHub unless --librelane-ref was provided.
if [[ -z "$LIBRELANE_REF" ]]; then
    LIBRELANE_REF="$(curl -fsSL https://api.github.com/repos/librelane/librelane/releases/latest 2>/dev/null | python3 -c '
import json, sys
try:
    print(json.load(sys.stdin).get("tag_name", ""))
except Exception:
    pass
' 2>/dev/null || true)"
fi

LIBRELANE_FLAKE="github:librelane/librelane${LIBRELANE_REF:+/$LIBRELANE_REF}"
if [[ "$SKIP_UNINSTALL" -eq 1 ]] && command -v librelane >/dev/null 2>&1; then
    info "Existing LibreLane installation found ($(command -v librelane)); skipping Nix profile add (--skip-uninstall)."
else
    info "Installing LibreLane from ${LIBRELANE_FLAKE} into Nix profile (cores=${JOBS}, max-jobs=1)..."

    # Install LibreLane (max-jobs=1 keeps Nix memory bounded on WSL2). If upstream
    # iverilog's check phase fails inside the local Nix sandbox, retry with an inline
    # flake overlay that sets iverilog.doCheck = false.
    if ! nix profile add --accept-flake-config --cores "$JOBS" --max-jobs 1 "$LIBRELANE_FLAKE"; then
        warn "Direct install of ${LIBRELANE_FLAKE} failed (e.g. local iverilog check failure)."
        warn "Retrying via local flake wrapper with iverilog.doCheck = false..."
        OVERRIDE_FLAKE_DIR="$BUILD_TMP/librelane-override"
        mkdir -p "$OVERRIDE_FLAKE_DIR"
        cat > "$OVERRIDE_FLAKE_DIR/flake.nix" <<EOF
{
  description = "LibreLane wrapper with iverilog check disabled";
  inputs.librelane.url = "${LIBRELANE_FLAKE}";
  outputs = { self, librelane }:
    let
      nix-eda = librelane.inputs.nix-eda;
      devshell = librelane.inputs.devshell;
      nixpkgs = nix-eda.inputs.nixpkgs;
    in {
      packages = nix-eda.forAllSystems (system:
        let
          pkgs = import nixpkgs {
            inherit system;
            overlays = [
              nix-eda.overlays.default
              devshell.overlays.default
              librelane.overlays.default
              (final: prev: {
                iverilog = prev.iverilog.overrideAttrs (_: {
                  doCheck = false;
                  doInstallCheck = false;
                });
              })
            ];
          };
        in {
          default = pkgs.python3.pkgs.librelane.overridePythonAttrs (_: {
            doCheck = false;
          });
        }
      );
    };
}
EOF
        nix profile add --accept-flake-config --cores "$JOBS" --max-jobs 1 "path:${OVERRIDE_FLAKE_DIR}#default"
    fi
fi

# Expose standalone Yosys, SymbiYosys (sby), Magic, and Netgen directly on PATH
# via FOSSi's nix-eda flake (LibreLane bundles its own copies, while env.sh and
# manual/formal flows use these).
info "Installing standalone Yosys, SymbiYosys (sby), Magic, and Netgen into Nix profile..."
for eda_pkg in yosys yosys-sby magic netgen; do
    pkg_bin="$eda_pkg"
    [[ "$eda_pkg" == "yosys-sby" ]] && pkg_bin="sby"
    if [[ "$SKIP_UNINSTALL" -eq 1 ]] && command -v "$pkg_bin" >/dev/null 2>&1; then
        info "Existing '${pkg_bin}' found ($(command -v "$pkg_bin")); skipping Nix profile add (--skip-uninstall)."
        continue
    fi
    nix profile add --accept-flake-config --cores "$JOBS" --max-jobs 1 "github:fossi-foundation/nix-eda#${eda_pkg}" || \
        warn "Optional nix-eda package '${eda_pkg}' failed to install; LibreLane still bundles its own tools."
done

# Expose SMT solvers (Z3, Bitwuzla) for SymbiYosys formal verification (verif/formal/).
info "Installing formal SMT solvers (z3, bitwuzla) into Nix profile..."
for solver_pkg in z3 bitwuzla; do
    if [[ "$SKIP_UNINSTALL" -eq 1 ]] && command -v "$solver_pkg" >/dev/null 2>&1; then
        info "Existing '${solver_pkg}' found ($(command -v "$solver_pkg")); skipping Nix profile add (--skip-uninstall)."
        continue
    fi
    nix profile add --accept-flake-config --cores "$JOBS" --max-jobs 1 "nixpkgs#${solver_pkg}" || \
        warn "Optional formal solver '${solver_pkg}' failed to install."
done

source_nix_env
success "LibreLane installed: $(librelane --version 2>/dev/null || which librelane)"

# ------------------------------------------------------------------------------
# Step 5: Install OpenRAM (~/.openram) & Repo Python Dependencies
# ------------------------------------------------------------------------------
info "Step 5/6: Installing OpenRAM into $OPENRAM_DIR..."
# Shallow-clone upstream VLSIDA/OpenRAM into $OPENRAM_DIR (outside the repo).
if [[ -d "$OPENRAM_DIR/.git" ]]; then
    info "Existing OpenRAM repository found at $OPENRAM_DIR; keeping current checkout."
else
    rm -rf "$OPENRAM_DIR"
    git clone --depth 1 https://github.com/VLSIDA/OpenRAM.git "$OPENRAM_DIR"
fi

# Repo automation scripts require PyYAML; OpenRAM's own Python dependencies are
# installed below inside its isolated Nix devShell venv ($OPENRAM_DIR/compiler/.venv),
# so we avoid polluting ~/.local with OpenRAM's requirements (which transitively
# pull legacy PyPI 'argparse' via unittest2).
pip_user_install pyyaml

# Ensure no PyPI argparse backport shadows Python 3 stdlib in ~/.local
pip_uninstall argparse
rm -rf "$HOME"/.local/lib/python*/site-packages/argparse*

# Populate Sky130 PDK & OpenRAM SRAM bitcell collateral (sky130_fd_bd_sram) under $PDK_ROOT
# and link SPICE/GDS/MAGLEF libraries into $OPENRAM_DIR/technology/sky130/.
if [[ ! -d "$PDK_ROOT/sky130_fd_bd_sram" ]] || [[ ! -f "$OPENRAM_DIR/technology/sky130/sp_lib/sky130_fd_bd_sram__sram_sp_cell_opt1.sp" ]]; then
    if [[ -f "$OPENRAM_DIR/Makefile" ]]; then
        mkdir -p "$PDK_ROOT"
        info "Running OpenRAM sky130-pdk & sky130-install (fetches and links sky130_fd_bd_sram)..."
        OPENRAM_HOME="$OPENRAM_DIR/compiler" \
        OPENRAM_TECH="$OPENRAM_DIR/technology" \
        PDK_ROOT="$PDK_ROOT" \
            make -C "$OPENRAM_DIR" sky130-pdk sky130-install || warn "OpenRAM sky130 setup returned non-zero; check $OPENRAM_DIR/technology."
    fi
fi

# OpenRAM's Nix devShell creates an empty venv at $OPENRAM_DIR/compiler/.venv
# but does not install requirements.txt automatically. Install them inside the
# devShell so numpy/scipy/scikit-learn/coverage live in the isolated venv (with
# Nix LD_LIBRARY_PATH), and strip any legacy PyPI argparse backport pulled in
# transitively by unittest2 so Python stdlib argparse is never shadowed.
info "Installing OpenRAM Python dependencies into $OPENRAM_DIR/compiler/.venv (via Nix devShell)..."
OPENRAM_HOME="$OPENRAM_DIR/compiler" \
OPENRAM_TECH="$OPENRAM_DIR/technology" \
nix --extra-experimental-features 'nix-command flakes' develop "$OPENRAM_DIR" --command bash -c '
    set -euo pipefail
    # Ignore any user pip.conf (e.g. user = true) or PIP_USER so pip installs into .venv.
    export PIP_USER=0
    export PIP_CONFIG_FILE=/dev/null
    python3 -m pip install --upgrade pip
    python3 -m pip install -r "$1/requirements.txt"
    python3 -m pip uninstall -y argparse >/dev/null 2>&1 || true
' _ "$OPENRAM_DIR"

success "OpenRAM installed at $OPENRAM_DIR"

# Install cocotb + cocotbext-axi + pytest into an isolated repo-local virtual environment
# (.venv-cocotb, git-ignored) so ./flow.py cocotb runs without polluting ~/.local.
COCOTB_VENV="$REPO_ROOT/.venv-cocotb"
if [[ "$SKIP_UNINSTALL" -eq 1 ]] && [[ -x "$COCOTB_VENV/bin/python3" ]] && \
   "$COCOTB_VENV/bin/python3" -c "import cocotb, cocotbext.axi, pytest" >/dev/null 2>&1; then
    info "Existing cocotb venv found at $COCOTB_VENV; skipping reinstall (--skip-uninstall)."
else
    info "Installing cocotb, cocotbext-axi, and pytest into $COCOTB_VENV..."
    rm -rf "$COCOTB_VENV"
    python3 -m venv "$COCOTB_VENV"
    PIP_USER=0 PIP_CONFIG_FILE=/dev/null "$COCOTB_VENV/bin/python3" -m pip install --upgrade pip
    PIP_USER=0 PIP_CONFIG_FILE=/dev/null "$COCOTB_VENV/bin/python3" -m pip install cocotb cocotbext-axi pytest
fi
success "cocotb installed: $("$COCOTB_VENV/bin/python3" -c 'import cocotb; print(cocotb.__version__)')"

# ------------------------------------------------------------------------------
# Step 6: Generate env.sh in Repository Root
# ------------------------------------------------------------------------------
# Write env.sh so users and automation scripts share consistent PATH, PDK_ROOT,
# OPENRAM_HOME/OPENRAM_TECH, and PYTHONPATH ordering (Nix -> ~/.local/bin -> /usr/local/bin).
info "Step 6/6: Generating $REPO_ROOT/env.sh..."
cat > "$REPO_ROOT/env.sh" <<EOF
#!/bin/bash
# ==============================================================================
# env.sh - Environment Setup for LibreLane, Yosys, Verilator, and OpenRAM (Sky130)
# ==============================================================================
# Generated by ./setup.sh. Source this file in your shell:
#   source ./env.sh
# ==============================================================================

if [ -f /nix/var/nix/profiles/default/etc/profile.d/nix-daemon.sh ]; then
    . /nix/var/nix/profiles/default/etc/profile.d/nix-daemon.sh
elif [ -f "\$HOME/.nix-profile/etc/profile.d/nix.sh" ]; then
    . "\$HOME/.nix-profile/etc/profile.d/nix.sh"
fi

export PATH="\$HOME/.nix-profile/bin:/nix/var/nix/profiles/default/bin:\$HOME/.local/bin:/usr/local/bin:\$PATH"
export PDK_ROOT="\${PDK_ROOT:-$PDK_ROOT}"

# cocotb Virtual Environment
export COCOTB_VENV="\${COCOTB_VENV:-$REPO_ROOT/.venv-cocotb}"

# OpenRAM Configuration
export OPENRAM_HOME="\${OPENRAM_HOME:-$OPENRAM_DIR/compiler}"
export OPENRAM_TECH="\${OPENRAM_TECH:-$OPENRAM_DIR/technology}"
# Note: Python 3 automatically loads ~/.local site-packages after the stdlib;
# keeping it out of PYTHONPATH prevents user packages from shadowing stdlib modules.
export PYTHONPATH="\$OPENRAM_HOME\${PYTHONPATH:+:\$PYTHONPATH}"

# Run OpenRAM inside its Nix devShell so \$OPENRAM_HOME/.venv (numpy, scipy,
# scikit-learn, coverage), Nix LD_LIBRARY_PATH, and EDA tools are active.
openram() {
    nix --extra-experimental-features 'nix-command flakes' develop "\$(cd "\$OPENRAM_HOME/.." && pwd)" --command \\
        python3 "\$OPENRAM_HOME/../sram_compiler.py" "\$@"
}

echo "RISC-V SoC ASIC Environment Loaded:"
echo "  PDK_ROOT     = \$PDK_ROOT"
echo "  OPENRAM_HOME = \$OPENRAM_HOME"
echo "  Verilator    = \$(command -v verilator 2>/dev/null || echo 'not found')"
echo "  Yosys        = \$(command -v yosys 2>/dev/null || echo 'not found')"
echo "  SymbiYosys   = \$(command -v sby 2>/dev/null || echo 'not found')"
echo "  LibreLane    = \$(command -v librelane 2>/dev/null || echo 'not found')"
if [ -x "\$COCOTB_VENV/bin/python3" ]; then
    echo "  cocotb       = \$("\$COCOTB_VENV/bin/python3" -c 'import cocotb; print(cocotb.__version__)' 2>/dev/null || echo 'broken') (\$COCOTB_VENV)"
else
    echo "  cocotb       = not found"
fi
EOF
chmod +x "$REPO_ROOT/env.sh"
success "Generated $REPO_ROOT/env.sh"

# ------------------------------------------------------------------------------
# Verification / Smoke Tests
# ------------------------------------------------------------------------------
# Validate end-to-end health across Python stdlib, Verilator DV, LibreLane PnR/GDSII,
# and OpenRAM macro generation (smoke outputs go to git-ignored test_run directories).
if [[ "$SKIP_SMOKE" -eq 0 ]]; then
    info "Running post-install smoke checks..."
    # shellcheck disable=SC1091
    source "$REPO_ROOT/env.sh"

    # Confirm stdlib argparse is loaded rather than a ~/.local PyPI backport
    info "Checking Python stdlib argparse integrity..."
    python3 -c 'import argparse, yaml; p = argparse.__file__; assert ".local" not in p, f"Shadowed argparse: {p}"; print("  argparse:", p)'

    # Confirm cocotb + cocotbext-axi import cleanly from .venv-cocotb
    info "Checking cocotb environment..."
    "$COCOTB_VENV/bin/python3" -c 'import cocotb, cocotbext.axi, pytest; print("  cocotb:", cocotb.__version__)'

    # Compile and simulate the RV32M black-box Verilator C++ testbench
    info "Smoke-testing Verilator DV (RV32M)..."
    python3 "$REPO_ROOT/.agents/skills/verilator-dv/scripts/dv_manager.py" run RV32M --seed 0xCAFE1234

    # Run a full combinational RTL-to-GDSII LibreLane pass on ALU.sv
    info "Smoke-testing LibreLane full RTL-to-GDSII flow (ALU -> LibreLane/test_run/smoke_alu)..."
    "$REPO_ROOT/flow.py" rtl/Execute/ALU.sv --test --full --no-clock --run-dir "$REPO_ROOT/LibreLane/test_run/smoke_alu"

    # Compile a 1KB single-port Sky130 SRAM macro using OpenRAM inside its Nix devShell + sram_config.py
    info "Smoke-testing OpenRAM compiler (1KB Sky130 SRAM)..."
    mkdir -p "$REPO_ROOT/OpenRAM/test_run/smoke_sram_1kb"
    (cd "$REPO_ROOT" && openram -p OpenRAM/test_run/smoke_sram_1kb sram_config.py)

    success "All Verilator, LibreLane, and OpenRAM smoke tests passed!"
else
    info "Skipping smoke tests (--skip-smoke)."
fi

echo ""
success "Setup complete! Open a new shell or run 'source ./env.sh' before invoking tools manually."
