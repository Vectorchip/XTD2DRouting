read_lef ../tech_lefs/tech_rl9_rp4_rw2_rs2_rt2_cw25_cs2_vd11.lef
read_lef ../die_lefs/x_32_col_10_pitch_25.lef
read_lef ../die_lefs/x_32_col_16_pitch_40.lef
read_def ../connection_defs/x_32_col_10_pitch_25__x_32_col_16_pitch_40.def
read_chiplet_yaml -system ../../../specs/systems/x_32_col_10_pitch_25__x_32_col_16_pitch_40.yaml -chiplet_dir ../../../specs/chiplets
file mkdir ../results/x_32_col_10_pitch_25__x_32_col_16_pitch_40
cd ../results/x_32_col_10_pitch_25__x_32_col_16_pitch_40
chiplet_gr -min_layer_num 2 -threads 1 -rpt x_32_col_10_pitch_25__x_32_col_16_pitch_40__gr.rpt
write_def x_32_col_10_pitch_25__x_32_col_16_pitch_40__gr.def
chiplet_write_port_location -rpt x_32_col_10_pitch_25__x_32_col_16_pitch_40__gr.txt -only_data_port
