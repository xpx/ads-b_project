# Revision-specific Quartus QSF assignments for adsb_more1090 (sourced by bladerf.tcl).
# Avoids -qip restriction while keeping fpga/core/core/ 100% unmodified.

set_current_revision adsb_more1090

# Map only the tiny 8-deep async-read scratchpads (dupMem, phaseStateMem) to Cyclone IV E FFs
# instead of unregistered M9Ks (eliminates -1.42 ns M9K t_co without adding routing congestion).
set_instance_assignment -name AUTO_RAM_RECOGNITION OFF -to "*dupMem*"
set_instance_assignment -name AUTO_RAM_RECOGNITION OFF -to "*phaseStateMem*"

# Enable pre-mapping arithmetic/CSA resynthesis (speeds up 3-input 39-bit Stage 1 adders)
# and prioritize timing closure over power fitting (stock bladerf.tcl sets EXTRA EFFORT power opt).
set_global_assignment -name PRE_MAPPING_RESYNTHESIS ON
set_global_assignment -name OPTIMIZE_POWER_DURING_FITTING OFF
set_global_assignment -name OPTIMIZATION_MODE "AGGRESSIVE PERFORMANCE"
set_global_assignment -name PHYSICAL_SYNTHESIS_EFFORT NORMAL
set_global_assignment -name PLACEMENT_EFFORT_MULTIPLIER 4.0
set_global_assignment -name ROUTER_TIMING_OPTIMIZATION_LEVEL MAXIMUM
set_global_assignment -name OPTIMIZE_HOLD_TIMING "ALL PATHS"

# Close hold margin on external LMS6002D RX pins (+15 ns setup slack) & Si5338 I2C OE timing
set_instance_assignment -name FAST_INPUT_REGISTER OFF -to lms_rx_data[*]
set_instance_assignment -name FAST_OUTPUT_ENABLE_REGISTER ON -to si_scl
set_instance_assignment -name FAST_OUTPUT_ENABLE_REGISTER ON -to si_sda

export_assignments
