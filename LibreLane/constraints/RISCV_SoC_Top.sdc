# ============================================================================
# RISCV_SoC_Top.sdc — Custom Timing Constraints for LibreLane (PnR & Signoff)
# Based on LibreLane base.sdc with false-path exemptions on asynchronous
# peripheral/control I/O so Resizer focuses strictly on core + AXI4 timing.
# ============================================================================

current_design $::env(DESIGN_NAME)

set clk_port   [expr {[info exists ::env(CLOCK_PORT)] ? $::env(CLOCK_PORT) : "clk"}]
set clk_period [expr {[info exists ::env(CLOCK_PERIOD)] ? $::env(CLOCK_PERIOD) : 10.0}]

create_clock [get_ports $clk_port] -name $clk_port -period $clk_period

set io_pct [expr {[info exists ::env(IO_DELAY_CONSTRAINT)] ? $::env(IO_DELAY_CONSTRAINT) : 20.0}]
set io_delay [expr {$clk_period * $io_pct / 100.0}]

set clk_inputs [get_ports $clk_port]
set all_inputs_wo_clk [all_inputs -no_clocks]

set_input_delay  $io_delay -clock [get_clocks $clk_port] $all_inputs_wo_clk
set_output_delay $io_delay -clock [get_clocks $clk_port] [all_outputs]

# Driving cell & output load (matches LibreLane base.sdc)
if {[info exists ::env(SYNTH_DRIVING_CELL)]} {
    set driving_parts [split $::env(SYNTH_DRIVING_CELL) "/"]
    set driving_cell  [lindex $driving_parts 0]
    set driving_pin   [lindex $driving_parts 1]
    set_driving_cell -lib_cell $driving_cell -pin $driving_pin $all_inputs_wo_clk
}
if {[info exists ::env(OUTPUT_CAP_LOAD)]} {
    set cap_load [expr {$::env(OUTPUT_CAP_LOAD) / 1000.0}]
    set_load $cap_load [all_outputs]
}

# Clock uncertainty, transition, and OCV derating
set clk_uncert [expr {[info exists ::env(CLOCK_UNCERTAINTY_CONSTRAINT)] ? $::env(CLOCK_UNCERTAINTY_CONSTRAINT) : 0.25}]
set clk_tran   [expr {[info exists ::env(CLOCK_TRANSITION_CONSTRAINT)] ? $::env(CLOCK_TRANSITION_CONSTRAINT) : 0.15}]
set_clock_uncertainty $clk_uncert [get_clocks $clk_port]
set_clock_transition  $clk_tran   [get_clocks $clk_port]

set derate [expr {[info exists ::env(TIME_DERATING_CONSTRAINT)] ? $::env(TIME_DERATING_CONSTRAINT) : 5.0}]
set_timing_derate -early [expr {1.0 - $derate / 100.0}]
set_timing_derate -late  [expr {1.0 + $derate / 100.0}]

# Design rule constraints
if {[info exists ::env(MAX_FANOUT_CONSTRAINT)]} {
    set_max_fanout $::env(MAX_FANOUT_CONSTRAINT) [current_design]
}
if {[info exists ::env(MAX_TRANSITION_CONSTRAINT)]} {
    set_max_transition $::env(MAX_TRANSITION_CONSTRAINT) [current_design]
}
if {[info exists ::env(MAX_CAPACITANCE_CONSTRAINT)]} {
    set_max_capacitance $::env(MAX_CAPACITANCE_CONSTRAINT) [current_design]
}

# ============================================================================
# Asynchronous Peripheral & Control I/O Exemptions
# (External m_axi_* memory bus remains synchronously constrained above.)
# ============================================================================
set async_in_ports [get_ports -quiet {reset start uart_rx gpio_in[*] spi_miso}]
if {[llength $async_in_ports] > 0} {
    set_false_path -from $async_in_ports
}

set async_out_ports [get_ports -quiet {uart_tx gpio_out[*] gpio_oe[*] pwm_out spi_sclk spi_mosi spi_cs_n}]
if {[llength $async_out_ports] > 0} {
    set_false_path -to $async_out_ports
}
