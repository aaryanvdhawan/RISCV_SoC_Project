# ============================================================================
# RISCV_SoC_Top_pdn.tcl — Top-Level Sky130 PDN for Single-Core Release 2 Chip
# ============================================================================
# Connects:
#   - Outer chip met4/met5 power ring (5.0 um wide)
#   - RISCV_Core_Tile (top_ring macro): perimeter met4/met5 ring taps via via4
#   - SoC_Peripherals (met4_only macro): overhead met5 straps stitch via via4
# ============================================================================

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

define_pdn_grid -name stdcell_grid -voltage_domains CORE -pins {met4 met5}

add_pdn_ring \
    -grid stdcell_grid \
    -layers {met4 met5} \
    -widths {5.0 5.0} \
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
    -width 2.0 \
    -spacing 2.0 \
    -pitch 160.0 \
    -offset 24.0 \
    -extend_to_core_ring

add_pdn_stripe \
    -grid stdcell_grid \
    -layer met5 \
    -width 2.4 \
    -spacing 2.0 \
    -pitch 160.0 \
    -offset 24.0 \
    -extend_to_core_ring

add_pdn_connect -grid stdcell_grid -layers {met1 met4}
add_pdn_connect -grid stdcell_grid -layers {met4 met5}

define_pdn_grid \
    -macro \
    -name macro_soc \
    -voltage_domains CORE \
    -cells {RISCV_Core_Tile SoC_Peripherals} \
    -halo {8.0 8.0}

add_pdn_connect -grid macro_soc -layers {met4 met5}
