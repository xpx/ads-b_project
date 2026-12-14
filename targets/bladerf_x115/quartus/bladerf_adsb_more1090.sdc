# TimeQuest SDC timing constraints for bladeRF 1.0 x115 adsb_more1090 revision.
# Extends Nuand's stock constraints/bladerf.sdc with exact 128.000 MHz ADS-B PLL clock
# and clean asynchronous clock-group isolation across c4/nios(80M), fx3(100M), lms_rx(32M), and adsb(128M).

# Base clock inputs
create_clock -period "100.0 MHz" -waveform {0.6 5.6} [get_ports fx3_pclk]
create_clock -period "38.4 MHz"  [get_ports c4_clock]
create_clock -period "38.4 MHz"  [get_ports lms_pll_out]
create_clock -period "32.0 MHz"  [get_ports lms_rx_clock_out]
create_clock -period "80.0 MHz"  -waveform {0.34 6.59} [get_ports c4_tx_clock]

# Virtual clocks for external I/O timing
create_clock -period "100.0 MHz" -name fx3_virtual
create_clock -period "80 MHz"    -name c4_tx_virtual
create_clock -period "32 MHz"    -name lms_rx_virtual

# Derive all PLL outputs:
#   U_pll      -> 80.000 MHz (Nios II)
#   U_fx3_pll  -> 100.000 MHz (FX3 GPIF)
#   U_adsb_pll -> 128.000 MHz (AdsbRxCore + ADS-B shell)
derive_pll_clocks
derive_clock_uncertainty

# VCTCXO tuning reference (10 MHz or 1PPS)
create_clock -period "10 MHz" [get_ports ref_vctcxo_tune]

# Asynchronous clock domain groups (all crossings use Gray-coded async FIFOs or 2-FF syncs)
set_clock_groups -asynchronous \
    -group [get_clocks {c4_clock U_pll|altpll_component|auto_generated|pll1|clk[0] lms_sclk_reg lms_sclk_pin}] \
    -group [get_clocks {U_adsb_pll|altpll_component|auto_generated|pll1|clk[0]}] \
    -group [get_clocks {fx3_pclk fx3_virtual U_fx3_pll|altpll_component|auto_generated|pll1|clk[0]}] \
    -group [get_clocks {lms_rx_clock_out lms_rx_virtual}] \
    -group [get_clocks {c4_tx_clock c4_tx_virtual}] \
    -group [get_clocks {ref_vctcxo_tune}] \
    -group [get_clocks {lms_pll_out}]

# First-flop synchronizer false path (Nuand stock + our async FIFOs/syncs)
set_false_path -from [get_registers {*source_holding[*]}] -to *
set_false_path -to [get_registers {*U_adsb_shell*sync1*}]
set_false_path -to [get_registers {*U_adsb_shell*_s1*}]
set_false_path -to [get_registers {*U_adsb_shell*aclk_rst_sync*}]
# Quasi-static mailbox hold registers captured strictly after toggle handshake synchronization
set_false_path -from [get_registers {*u_csr_mb|nios_cmd_hold[*]}]   -to [get_registers {*u_csr_mb|*}]
set_false_path -from [get_registers {*u_csr_mb|nios_wdata_hold[*]}] -to [get_registers {*u_csr_mb|*}]
set_false_path -from [get_registers {*u_csr_mb|aclk_rdata_hold[*]}] -to [get_registers {*u_csr_mb|xb_gpio_in[*]}]

### Fast Interfaces (stock Nuand bladeRF board timing) ###

# FX3 GPIF/CTL interface
set_input_delay -clock [get_clocks fx3_virtual] -max 8.225 [get_ports {fx3_gpif* fx3_ctl*}]
set_input_delay -clock [get_clocks fx3_virtual] -min 0.225 [get_ports {fx3_gpif* fx3_ctl*}] -add_delay

set_output_delay -clock [get_clocks fx3_virtual] -max 2.5  [get_ports {fx3_gpif* fx3_ctl*}]
set_output_delay -clock [get_clocks fx3_virtual] -min 0.75 [get_ports {fx3_gpif* fx3_ctl*}] -add_delay

set_multicycle_path -from [get_clocks {fx3_virtual}] -to [get_clocks {U_fx3_pll|altpll_component|auto_generated|pll1|clk[0]}] -setup -start 2
set_multicycle_path -from [get_clocks {fx3_virtual}] -to [get_clocks {U_fx3_pll|altpll_component|auto_generated|pll1|clk[0]}] -hold  -start 2

# LMS6002D sample interface
set_input_delay -clock [get_clocks lms_rx_virtual] -max  5.832 [get_ports {lms_rx_data* lms_rx_iq_select}]
set_input_delay -clock [get_clocks lms_rx_virtual] -min -0.168 [get_ports {lms_rx_data* lms_rx_iq_select}] -add_delay

set_output_delay -clock [get_clocks c4_tx_virtual] -min -0.014 [get_ports {lms_tx_data* lms_tx_iq_select}]
set_output_delay -clock [get_clocks c4_tx_virtual] -max  1.185 [get_ports {lms_tx_data* lms_tx_iq_select}] -add_delay

### Slow Interfaces ###

# FX3 UART interface
set_output_delay -clock [get_clocks {U_pll|altpll_component|auto_generated|pll1|clk[0]}]     -max 1.0 [get_ports {fx3_uart_rxd}]
set_output_delay -clock [get_clocks {U_pll|altpll_component|auto_generated|pll1|clk[0]}]     -min 0.0 [get_ports {fx3_uart_rxd}] -add_delay
set_output_delay -clock [get_clocks {U_fx3_pll|altpll_component|auto_generated|pll1|clk[0]}] -max 1.0 [get_ports {fx3_uart_cts}]
set_output_delay -clock [get_clocks {U_fx3_pll|altpll_component|auto_generated|pll1|clk[0]}] -min 0.0 [get_ports {fx3_uart_cts}] -add_delay
set_input_delay  -clock [get_clocks {U_pll|altpll_component|auto_generated|pll1|clk[0]}]     -max 1.0 [get_ports {fx3_uart_txd}]
set_input_delay  -clock [get_clocks {U_pll|altpll_component|auto_generated|pll1|clk[0]}]     -min 0.0 [get_ports {fx3_uart_txd}] -add_delay

# LMS SPI interface
create_generated_clock -name lms_sclk_reg -source [get_pins {U_pll|altpll_component|auto_generated|pll1|clk[0]}] -divide_by 4 [get_registers {*rffe_spi*current.sclk}]
create_generated_clock -name lms_sclk_pin -source [get_registers -no_duplicates {*rffe_spi*current.sclk}] [get_ports {lms_sclk}]

set_input_delay  -clock_fall -clock lms_sclk_pin -min 1.0 [get_ports {lms_sdo}]
set_input_delay  -clock_fall -clock lms_sclk_pin -max 9.0 [get_ports {lms_sdo}] -add_delay

set_output_delay -clock lms_sclk_pin -min 1.0 [get_ports {lms_sen lms_sdio lms_sclk}]
set_output_delay -clock lms_sclk_pin -max 2.0 [get_ports {lms_sen lms_sdio lms_sclk}] -add_delay

set_multicycle_path -setup -start -from [get_clocks {U_pll*clk[0]}] -to [get_clocks lms_sclk_pin] 4
set_multicycle_path -hold  -start -from [get_clocks {U_pll*clk[0]}] -to [get_clocks lms_sclk_pin] 4
set_multicycle_path -setup -end   -from [get_clocks lms_sclk_pin]   -to [get_clocks {U_pll*clk[0]}] 4
set_multicycle_path -hold  -end   -from [get_clocks lms_sclk_pin]   -to [get_clocks {U_pll*clk[0]}] 4

# Si5338 I2C interface
set_input_delay  -clock [get_clocks U_pll*0*] -min 1.0 [get_ports {si_scl si_sda}]
set_input_delay  -clock [get_clocks U_pll*0*] -max 1.0 [get_ports {si_scl si_sda}] -add_delay
set_output_delay -clock [get_clocks U_pll*0*] -min 0.0 [get_ports {si_scl si_sda}]
set_output_delay -clock [get_clocks U_pll*0*] -max 1.0 [get_ports {si_scl si_sda}] -add_delay

# VCTCXO trim DAC
set_output_delay -clock [get_clocks U_pll*0*] -min 0.0 [get_ports {dac_csx dac_sclk dac_sdi}]
set_output_delay -clock [get_clocks U_pll*0*] -max 0.2 [get_ports {dac_csx dac_sclk dac_sdi}] -add_delay
set_input_delay  -clock [get_clocks U_pll*0*] -min 1.0 [get_ports dac_sdo]
set_input_delay  -clock [get_clocks U_pll*0*] -max 1.0 [get_ports dac_sdo] -add_delay

# LEDs & static RF switches
set_false_path -from * -to [get_ports led*]
set_false_path -from * -to [get_ports {lms_*x_v* lms_*x_enable lms_reset}]

# JTAG
set_clock_groups -exclusive -group [get_clocks altera_reserved_tck]
set_input_delay  -clock [get_clocks altera_reserved_tck] 20 [get_ports altera_reserved_tdi]
set_input_delay  -clock [get_clocks altera_reserved_tck] 20 [get_ports altera_reserved_tms]
set_output_delay -clock [get_clocks altera_reserved_tck] 20 [get_ports altera_reserved_tdo]

# Asynchronous clear on RX FIFO when disabling RX
set_false_path -from {fx3_gpif*rx_enable} -to {rx_meta_fifo*:wraclr|*}
set_false_path -from {fx3_gpif*rx_enable} -to {rx_fifo*:wraclr|*}

# Expansion header pins (unused)
set_false_path -from * -to [get_ports {exp_spi_clock exp_spi_mosi exp_gpio[*] mini_exp1 mini_exp2}]
set_false_path -from [get_ports {exp_gpio[*] exp_clock_in mini_exp1 mini_exp2}]
