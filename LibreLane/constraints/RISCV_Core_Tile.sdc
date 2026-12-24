# ============================================================================
# RISCV_Core_Tile.sdc — Inter-Tile & Core Timing Constraints (100 MHz Target)
# ============================================================================
current_design $::env(DESIGN_NAME)

set clk_port   [expr {[info exists ::env(CLOCK_PORT)] ? $::env(CLOCK_PORT) : "clk"}]
set clk_period [expr {[info exists ::env(CLOCK_PERIOD)] ? $::env(CLOCK_PERIOD) : 10.0}]

create_clock [get_ports $clk_port] -name $clk_port -period $clk_period

set all_inputs_wo_clk [all_inputs -no_clocks]
set_input_delay  1.5 -clock [get_clocks $clk_port] $all_inputs_wo_clk
set_output_delay 1.5 -clock [get_clocks $clk_port] [all_outputs]

if {[info exists ::env(SYNTH_DRIVING_CELL)]} {
    set driving_parts [split $::env(SYNTH_DRIVING_CELL) "/"]
    set_driving_cell -lib_cell [lindex $driving_parts 0] -pin [lindex $driving_parts 1] $all_inputs_wo_clk
}
if {[info exists ::env(OUTPUT_CAP_LOAD)]} {
    set_load [expr {$::env(OUTPUT_CAP_LOAD) / 1000.0}] [all_outputs]
}

set_clock_uncertainty 0.25 [get_clocks $clk_port]
set_clock_transition  0.15 [get_clocks $clk_port]
set_timing_derate -early 0.95
set_timing_derate -late  1.05

if {[info exists ::env(MAX_FANOUT_CONSTRAINT)]} {
    set_max_fanout $::env(MAX_FANOUT_CONSTRAINT) [current_design]
}
if {[info exists ::env(MAX_TRANSITION_CONSTRAINT)]} {
    set_max_transition $::env(MAX_TRANSITION_CONSTRAINT) [current_design]
}
if {[info exists ::env(MAX_CAPACITANCE_CONSTRAINT)]} {
    set_max_capacitance $::env(MAX_CAPACITANCE_CONSTRAINT) [current_design]
}

# Static tie-off pin (tied to constant 2'd0..2'd3 at RISCV_SoC_Top)
set static_ports [get_ports -quiet {core_id[*]}]
if {[llength $static_ports] > 0} {
    set_false_path -from $static_ports
}
