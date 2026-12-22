set project_dir [file dirname [file normalize [info script]]]
cd $project_dir
open_project [file join $project_dir Flight_Controller_UART_Telemetry_Debug.gprj]
set_option -synthesis_tool gowinsynthesis
set_option -top_module UART_Telemetry_Debug_Top
set_option -output_base_name Flight_Controller_UART_Telemetry_Debug
run all
