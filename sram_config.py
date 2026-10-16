# sram_config.py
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

output_path = "macro_sram_1kb"
output_name = "sky130_sram_1kbyte_1rw_32x256"