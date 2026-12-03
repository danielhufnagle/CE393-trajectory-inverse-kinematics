# hgc_top timing constraints.
# The design needs 1 MHz: one 5 ms sample is 5000 cycles (SAMPLE_DIV), and the IK uses at most
# ~3050 of them. CLK_PERIOD is in ns. Start at 1000 (1 MHz); tighten it to see how much slack there is.
set CLK_PERIOD 1000.0

create_clock -name PCLK -period $CLK_PERIOD [get_ports PCLK]
set_clock_uncertainty [expr 0.02 * $CLK_PERIOD] [get_clocks PCLK]
set_clock_transition 0.1 [get_clocks PCLK]

# Active-low reset, asserted asynchronously. hgc_top has no reset synchronizer, so release must be
# synchronous to PCLK outside the block (or add a two-flop synchronizer before tape-out).
set_false_path -from [get_ports PRESETn]

# APB, footstep-planner port and motor handshake: assume 30% of the cycle is used outside the block.
set in_ports [remove_from_collection [all_inputs] [get_ports {PCLK PRESETn}]]
set_input_delay  [expr 0.3 * $CLK_PERIOD] -clock PCLK $in_ports
set_output_delay [expr 0.3 * $CLK_PERIOD] -clock PCLK [all_outputs]

# PREADY is tied to 1 inside the bridge; nothing to time on it.
set_false_path -to [get_ports PREADY]
