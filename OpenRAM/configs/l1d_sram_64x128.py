# ==============================================================================
# OpenRAM Configuration: L1D_Cache_64 Data Way Macro (1 KB, 64-bit x 128)
# ==============================================================================
# Geometry: 64 sets x 2 64-bit words/line = 128 words x 64 bits = 1024 Bytes per way.
# L1D_Cache_64 instantiates 4 instances (Ways 0..3) = 4 KB total data cache.
# Address mapping: addr0[6:0] = {index[5:0], word_offset[0]}
# Byte write mask: write_size = 8 -> wmask0[7:0] maps directly to cpu_write_strb[7:0].
# Spare rows/cols disabled so ports are exact power-of-2: din0/dout0[63:0], addr0[6:0].
# ==============================================================================
word_size = 64
num_words = 128
write_size = 8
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

output_name = "sky130_sram_1kbyte_1rw_64x128"
output_path = "OpenRAM/sky130_sram_1kbyte_1rw_64x128/test_run"
