U='/mnt/user-data/uploads/MR003_CAD/MR003/08_design_record'
R='/mnt/user-data/uploads/MR003_render'
CF=U+'/11_compliance/00_admin/compliance_figs/MR003-ADM-COMPLIANCE-FIG-'
P=lambda h: f'/home/claude/w/popimg/{h}.png'
EQ=P
T=U+'/12_figures/tracks/'
import csv
TR=list(csv.DictReader(open(T+'MR003_d2_tracks_summary.csv')))
TF=['01_acceleration_accel','02_skidpad_skidpad','03_autocross_fsg2023_layout','04_autocross_fsaen2013_autocross','05_autocross_fsg2012_autocross','06_autocross_stage1i_gen1','07_autocross_stage1i_gen2','08_autocross_stage1i_gen3','09_autocross_stage1i_gen4','10_autocross_stage1i_gen5','11_autocross_stage1i_gen6','12_endurance_fsg2023_layout','13_endurance_fsaea2011_endurance','14_endurance_fsaem2014_endurance','15_endurance_fsaen2012_endurance','16_endurance_fsg2010_endurance','17_endurance_stage1i_gen1','18_endurance_stage1i_gen2','19_endurance_stage1i_gen3','20_endurance_stage1i_gen4','21_endurance_stage1i_gen5','22_endurance_stage1i_gen6']
