# ==============================================================================
# OpenRAM Configuration: L1D_Cache_64 Tag Array Macro (64 sets x 4 ways x 22b = 88b x 64)
# ==============================================================================
# Geometry: 64 sets x 88 bits (4 ways x 22-bit tags) = 704 Bytes (5,632 bits).
# Replaces 5,632 FF tag bits + ~16k 64:1 mux cells (~0.38 mm^2 -> ~0.06 mm^2 stdcells).
# Write mask: write_size = 22 -> wmask0[3:0] selects Way 0..3 independently on ALLOCATE!
# Even-column constraint: 88 data + 1 replica + 1 spare = 90 (even).
# ==============================================================================
word_size = 88
num_words = 64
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

output_name = "sky130_sram_704b_1rw_88x64"
output_path = "OpenRAM/sky130_sram_704b_1rw_88x64/test_run"
