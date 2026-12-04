# Genus synthesis for hgc_top (ZGS scheduler + APB bridge + neural IK). Run from src/syn:
#     genus -files genus_synth.tcl -log genus.log
# Fill in LIB_DIR and LIB_FILES for your standard-cell library first. Not run here (no Genus on the
# development machine); adjust option names to your Genus version if one is rejected.

set LIB_DIR   "/vol/ece303/genus_tutorial"
set LIB_FILES {NangateOpenCellLibrary_typical.lib}
set TOP       hgc_top
set ROOT      [file normalize ../..]   ;# repo root: hgc.f lists paths as src/rtl/...

set_db init_lib_search_path $LIB_DIR
read_libs $LIB_FILES

# RTL, in hgc.f order (zgs_pkg.sv must come first). The .v files are plain Verilog and read fine
# as SystemVerilog.
set fh [open $ROOT/src/rtl/hgc.f r]
set rtl_files {}
foreach line [split [read $fh] "\n"] {
    set line [string trim $line]
    if {$line ne "" && [string index $line 0] ne "#"} { lappend rtl_files $ROOT/$line }
}
close $fh
read_hdl -sv $rtl_files
elaborate $TOP
check_design -unresolved

read_sdc constraints.sdc

# The network memories (asti_mem: 1312x8, 70x32, 70x4) synthesize to ~13k flops without reset.
# To use SRAM macros instead, replace asti_mem.v's body with the memory compiler's single-port macro
# (same ports, synchronous write and read, read data valid the cycle after the address).
set_db syn_generic_effort medium
set_db syn_map_effort     medium
set_db syn_opt_effort     medium
syn_generic
syn_map
syn_opt

file mkdir reports outputs
report_area           > reports/area.rpt
report_timing         > reports/timing.rpt
report_power          > reports/power.rpt
report_gates          > reports/gates.rpt
report_qor            > reports/qor.rpt
check_design -all     > reports/check_design.rpt

write_hdl             > outputs/${TOP}_netlist.v
write_sdc             > outputs/${TOP}.sdc
write_sdf             > outputs/${TOP}.sdf
write_design -innovus -base_name outputs/${TOP}
