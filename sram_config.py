# ==============================================================================
# sram_config.py - OpenRAM Configuration File for 1KB Sky130 SRAM Macro
# ==============================================================================
# Defines the geometry, ports, and PDK settings for generating a 1KB (256x32)
# single-port SRAM macro using the OpenRAM compiler.
#
# EXAMPLE CLI USAGE:
#   # First ensure environment variables (OPENRAM_HOME, OPENRAM_TECH, PDK_ROOT) are loaded:
#   source ./env.sh
#
#   # Run OpenRAM compiler with this configuration file:
#   python3 $OPENRAM_HOME/../sram_compiler.py sram_config.py
#
#   # Override output directory or flags via OpenRAM CLI arguments:
#   python3 $OPENRAM_HOME/../sram_compiler.py -p OpenRAM/test_run/sram_1kb sram_config.py
#
# CONFIGURATION PARAMETERS:
#   word_size (int)            Width of each memory word in bits (32 bits)
#   num_words (int)            Depth of memory in words (256 words -> 1 KB total)
#   num_rw_ports (int)         Number of read/write ports (1)
#   num_r_ports (int)          Number of dedicated read-only ports (0)
#   num_w_ports (int)          Number of dedicated write-only ports (0)
#   words_per_row (int)        Column muxing factor (2 words per row)
#   num_spare_cols (int)       Redundant columns for fault tolerance (1)
#   num_spare_rows (int)       Redundant rows for fault tolerance (1)
#   tech_name (str)            Target process technology ("sky130")
#   nominal_corner_only (bool) Characterize only nominal PVT corner (True)
#   check_lvsdrc (bool)        Run Magic/Netgen DRC & LVS checks inline (False)
#   route_supplies (bool)      Route power grid inside macro (False -> handled by LibreLane PDN)
#   output_path (str)          Directory where generated LEF/GDS/LIB/V views are written
#   output_name (str)          Base filename/cell name of the generated SRAM macro
# ==============================================================================
word_size = 32          
num_words = 256         
num_rw_ports = 1        
num_r_ports = 0
num_w_ports = 0

words_per_row = 2       
num_spare_cols = 1      
num_spare_rows = 1      

tech_name = "sky130"
nominal_corner_only = True

check_lvsdrc = False
route_supplies = False  # Let LibreLane handle the top-level PDN

output_path = "OpenRAM/test_run/macro_sram_1kb"
output_name = "sky130_sram_1kbyte_1rw_32x256"