# ==============================================================================
# OpenRAM Configuration: L2_Cache Tag Array Macro (256 sets x 4 ways x 22b = 88b x 256)
# ==============================================================================
# Geometry: 256 sets x 88 bits (4 ways x {coh_state[1:0], tag[19:0]}) = 2,816 Bytes.
# Replaces 22,528 FF tag/coherence bits + 256:1 muxes with a single OpenRAM macro.
# Write mask: write_size = 22 -> wmask0[3:0] selects Way 0..3 independently on ALLOCATE
# or coherence state update.
# Even-column constraint: 88 data + 1 replica + 1 spare = 90 (even).
# ==============================================================================
word_size = 88
num_words = 256
write_size = 22
num_rw_ports = 1
num_r_ports = 0
num_w_ports = 0

words_per_row = 1
num_spare_cols = 1
num_spare_rows = 0

tech_name = "sky130"
nominal_corner_only = False
process_corners = ["TT", "FF", "SS"]
supply_voltages = [1.8]
temperatures = [25]

check_lvsdrc = False      # Set True + analytical_delay=False for overnight Magic PEX + Xyce signoff
analytical_delay = True   # Fast analytical TT/FF/SS .lib (~2-3 min/macro)
route_supplies = True     # Adds vccd1/vssd1 power rings for LibreLane PDN
num_threads = 16

output_name = "sky130_sram_2816b_1rw_88x256"
output_path = "OpenRAM/sky130_sram_2816b_1rw_88x256/test_run"
