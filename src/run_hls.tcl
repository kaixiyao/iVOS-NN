set Project     map_hw.prj
set Solution    solution_1
set Device      "xcu50-fsvh2104-2L-e"
set Flow        "vitis"
set Clock       3.3333333
set Root        [file dirname [file normalize [info script]]]
cd $Root

set ::env(PATH) "/usr/bin:$::env(PATH)"
proc patch_xsim_single_thread {run_xsim_sh} {
    if {![file exists $run_xsim_sh]} {
        error "run_xsim.sh not found: $run_xsim_sh"
    }

    set fp [open $run_xsim_sh r]
    set run_xsim_content [read $fp]
    close $fp

    if {[string first "xelab -mt off" $run_xsim_content] >= 0} {
        return
    }

    set patched_content [string map [list \
        "/tools/Xilinx/Vivado/2024.2/bin/xelab " \
        "/tools/Xilinx/Vivado/2024.2/bin/xelab -mt off "] \
        $run_xsim_content]

    if {$patched_content eq $run_xsim_content} {
        error "failed to patch xelab command in $run_xsim_sh"
    }

    set fp [open $run_xsim_sh w]
    puts -nonewline $fp $patched_content
    close $fp
}

proc run_single_thread_cosim {root project solution} {
    set sim_dir [file join $root $project $solution sim verilog]
    set run_xsim_sh [file join $sim_dir run_xsim.sh]
    set run_sim_tcl [file join $sim_dir run_sim.tcl]
    set current_dir [pwd]

    patch_xsim_single_thread $run_xsim_sh

    cd $sim_dir
    set status [catch {source $run_sim_tcl} result error_details]
    cd $current_dir

    if {$status} {
        return -options $error_details $result
    }
}
open_project $Project -reset

add_files [file join $Root map_cpu.h] -cflags "-I$Root"
add_files [file join $Root search_hw.cpp] -cflags "-I$Root"
add_files [file join $Root map_hw.h] -cflags "-I$Root"
add_files [file join $Root map_hw.cpp] -cflags "-I$Root"

set_top map_hw

add_files -tb [file join $Root map_cpu.cpp] -cflags "-I$Root"
add_files -tb [file join $Root map_cpu.h] -cflags "-I$Root"
add_files -tb [file join $Root main.cpp] -cflags "-I$Root"

open_solution -flow_target $Flow $Solution -reset
set_part $Device
create_clock -period $Clock -name default
config_cosim -disable_deadlock_detection -trace_level none

csim_design
csynth_design
cosim_design -setup
run_single_thread_cosim $Root $Project $Solution

set sim_dir [file join $Root $Project $Solution sim]
set checks [list [file join $sim_dir verilog temp2.log] [file join $sim_dir wrapc_pc temp0.log]]
foreach check_file $checks {
    if {![file exists $check_file]} {error "Missing simulation validation log: $check_file"}
    set fp [open $check_file r]
    set text [read $fp]
    close $fp
    if {[regexp -nocase {ERROR:|FATAL:|Bad TV file|unexpected manner|engine not responding|Simulation failed|FAIL:} $text]} {
        error "Simulation validation failed; refusing XO export: $check_file"
    }
}
set XoOutput "../hlsKernel/map_hw.xo"
if {[info exists ::env(SPI_NN_XO_OUTPUT)]} {
    set XoOutput $::env(SPI_NN_XO_OUTPUT)
}
if {[info exists ::env(SPI_NN_RTL_MAX_PS)]} {
    set fp [open [file join $sim_dir verilog temp2.log] r]
    set rtl_text [read $fp]
    close $fp
    if {![regexp {RTL Simulation\s*:\s*1 / 1[^\n]*@\s*"([0-9]+)"} $rtl_text unused rtl_finish_ps]} {
        error "Missing completed RTL transaction timestamp"
    }
    if {$rtl_finish_ps > $::env(SPI_NN_RTL_MAX_PS)} {
        error "RTL limit exceeded: $rtl_finish_ps > $::env(SPI_NN_RTL_MAX_PS)"
    }
}

if {![info exists ::env(SPI_NN_SKIP_EXPORT)] || $::env(SPI_NN_SKIP_EXPORT) ne "1"} {
    export_design \
    -format xo \
    -output $XoOutput \
    -rtl verilog
}

exit

