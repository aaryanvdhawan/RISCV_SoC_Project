# ============================================================================
# RISCV_Core_Tile_pdn.tcl — 3-Tier Sky130 Hierarchical PDN for RISCV_Core_Tile
# ============================================================================
# Connects:
#   - Outer met4/met5 tile power ring (4.0 um wide, clean 4-edge abutment)
#   - Top-level stdcell grid (met1 followpins + met4 V + met5 H straps)
#   - Tier-1A met4_only macros (ROB, PRF_INT, PRF_FP, INT_ExecCluster, Core_Ctrl_MMU):
#       overhead met5 straps stitch directly via via4 across the macro interior
#   - Tier-1B ring_met5 macros (L2_Cache, L1D_Cache_64, L1I_Cache, BranchPredictor,
#       FP_ExecCluster): top-level met5 straps stop at interior met5 OBS and tap
#       onto the macro's 3.1 um perimeter met4/met5 power ring via via4.
# ============================================================================

# 1. Global Power / Ground Connections
add_global_connection -net $::env(VDD_NET) -inst_pattern {.*} -pin_pattern $::env(VDD_PIN) -power
add_global_connection -net $::env(GND_NET) -inst_pattern {.*} -pin_pattern $::env(GND_PIN) -ground

if {[info exists ::env(PDN_MACRO_CONNECTIONS)]} {
    foreach conn $::env(PDN_MACRO_CONNECTIONS) {
        set tokens [split $conn]
        set inst_pat [lindex $tokens 0]
        set vdd_net  [lindex $tokens 1]
        set gnd_net  [lindex $tokens 2]
        set vdd_pin  [lindex $tokens 3]
        set gnd_pin  [lindex $tokens 4]
        add_global_connection -net $vdd_net -inst_pattern $inst_pat -pin_pattern $vdd_pin -power
        add_global_connection -net $gnd_net -inst_pattern $inst_pat -pin_pattern $gnd_pin -ground
    }
}

set_voltage_domain -name CORE -power $::env(VDD_NET) -ground $::env(GND_NET)

# 2. Top-Level Stdcell Grid + Outer Tile Power Ring (met4/met5)
define_pdn_grid -name stdcell_grid -voltage_domains CORE -pins {met4 met5}

add_pdn_ring \
    -grid stdcell_grid \
    -layers {met4 met5} \
    -widths {4.0 4.0} \
    -spacings {2.0 2.0} \
    -core_offsets {16.0 16.0}

add_pdn_stripe \
    -grid stdcell_grid \
    -layer met1 \
    -width 0.48 \
    -followpins

add_pdn_stripe \
    -grid stdcell_grid \
    -layer met4 \
    -width 1.6 \
    -spacing 1.7 \
    -pitch 120.0 \
    -offset 20.0 \
    -extend_to_core_ring

add_pdn_stripe \
    -grid stdcell_grid \
    -layer met5 \
    -width 2.0 \
    -spacing 2.0 \
    -pitch 120.0 \
    -offset 20.0 \
    -extend_to_core_ring

add_pdn_connect -grid stdcell_grid -layers {met1 met4}
add_pdn_connect -grid stdcell_grid -layers {met4 met5}

# 3. Tier-1A (met4_only) Macro Grid — Overhead met5 stitches onto macro met4 rails
define_pdn_grid \
    -macro \
    -name macro_met4 \
    -voltage_domains CORE \
    -cells {ROB PRF_INT PRF_FP INT_ExecCluster Core_Ctrl_MMU} \
    -halo {5.0 5.0}

add_pdn_connect -grid macro_met4 -layers {met4 met5}

# 4. Tier-1B (ring_met5) Macro Grid — Perimeter met4/met5 power ring taps
define_pdn_grid \
    -macro \
    -name macro_ring_met5 \
    -voltage_domains CORE \
    -cells {L2_Cache L1D_Cache_64 L1I_Cache BranchPredictor FP_ExecCluster} \
    -halo {5.0 5.0}

add_pdn_connect -grid macro_ring_met5 -layers {met4 met5}
