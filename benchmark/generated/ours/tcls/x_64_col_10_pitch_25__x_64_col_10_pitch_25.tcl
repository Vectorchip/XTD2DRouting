read_lef ../tech_lefs/tech_rl9_rp4_rw2_rs2_rt2_cw25_cs2_vd7.lef
read_lef ../die_lefs/x_64_col_10_pitch_25.lef
read_def ../connection_defs/x_64_col_10_pitch_25__x_64_col_10_pitch_25.def
read_chiplet_yaml -system ../../../specs/systems/x_64_col_10_pitch_25__x_64_col_10_pitch_25.yaml -chiplet_dir ../../../specs/chiplets
file mkdir ../results/x_64_col_10_pitch_25__x_64_col_10_pitch_25
cd ../results/x_64_col_10_pitch_25__x_64_col_10_pitch_25
chiplet_gr -min_layer_num 3 -threads 1 -rpt x_64_col_10_pitch_25__x_64_col_10_pitch_25__gr.rpt
write_def x_64_col_10_pitch_25__x_64_col_10_pitch_25__gr.def
chiplet_write_port_location -rpt x_64_col_10_pitch_25__x_64_col_10_pitch_25__gr.txt -only_data_port
