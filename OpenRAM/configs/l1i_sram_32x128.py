# ==============================================================================
# OpenRAM Configuration: L1I_Cache Data Way Macro (512 Bytes, 32-bit x 128)
# ==============================================================================
# Geometry: 32 sets x 4 words/line = 128 words x 32 bits = 512 Bytes per way.
# L1I_Cache instantiates 2 instances (Way 0, Way 1) = 1 KB total instruction cache.
# Address mapping: addr0[6:0] = {index[4:0], word_offset[1:0]}
# Spare rows/cols disabled so ports are exact power-of-2: din0/dout0[31:0], addr0[6:0].
# ==============================================================================
word_size = 32
num_words = 128
num_rw_ports = 1
num_r_ports = 0
num_w_ports = 0

words_per_row = 2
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

output_name = "sky130_sram_512b_1rw_32x128"
output_path = "OpenRAM/sky130_sram_512b_1rw_32x128/test_run"
