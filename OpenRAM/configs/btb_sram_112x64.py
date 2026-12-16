# ==============================================================================
# OpenRAM Configuration: BranchPredictor BTB Array Macro (64 sets x 2 ways x 56b = 112b x 64)
# ==============================================================================
# Geometry: 64 sets x 112 bits (2 ways x {tag[21:0], target[29:0], offset[1:0], type[1:0]})
#           = 896 Bytes (7,168 bits).
# Replaces 7,168 BTB FF bits + ~35k 64:1 mux/decoder stdcells (~521k um^2 -> ~120k um^2 stdcells),
# eliminating the 9+ GB OpenSTA memory spike in BranchPredictor mid-PnR STA.
# Write mask: write_size = 56 -> wmask0[1:0] selects Way 0 or Way 1 independently on BTB update.
# Even-column constraint: 112 data + 1 replica + 1 spare = 114 (even).
# ==============================================================================
word_size = 112
num_words = 64
write_size = 56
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

output_name = "sky130_sram_896b_1rw_112x64"
output_path = "OpenRAM/sky130_sram_896b_1rw_112x64/test_run"
