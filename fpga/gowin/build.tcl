# Execute with Gowin IDE's gw_sh, from any working directory.
set project_dir [file dirname [file normalize [info script]]]
cd $project_dir
open_project [file join $project_dir Flight_Controller_TangNano9K.gprj]
set_option -synthesis_tool gowinsynthesis
set_option -top_module TangNano9K_Top
set_option -output_base_name Flight_Controller_TangNano9K
run all
