# ==============================================================================
# OpenRAM Configuration: L2_Cache Data Bank Macro (2 KB, 64-bit x 256)
# ==============================================================================
# Geometry: 256 sets x 1 64-bit word/bank = 256 words x 64 bits = 2048 Bytes/bank.
# L2_Cache instantiates 4 ways x 2 banks (Beat 0 [63:0] & Beat 1 [127:64]) =
# 8 instances = 16 KB total unified L2 data cache (256 sets x 4 ways x 16 B).
# Address mapping: addr0[7:0] = set_index[7:0] (both 64-bit words of a 128-bit
# line are read/written in parallel in a single cycle).
# Byte write mask: write_size = 8 -> wmask0[7:0] maps directly to AXI wstrb[7:0].
# Even-column constraint: 64 data + 1 replica + 1 spare = 66 (even).
# ==============================================================================
word_size = 64
num_words = 256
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

output_name = "sky130_sram_2kbyte_1rw_64x256"
output_path = "OpenRAM/sky130_sram_2kbyte_1rw_64x256/test_run"
