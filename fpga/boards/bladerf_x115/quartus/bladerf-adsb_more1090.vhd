-- Nuand bladeRF 1.0 x115 Top-Level Architecture: High-Sensitivity Coherent ADS-B Receiver
--
-- Reuses only Nuand's stock BSP (nios_system, fx3_gpif, lms6002d, U_pll 80MHz, U_fx3_pll 100MHz)
-- and adds:
--   - U_adsb_pll: 38.4 MHz -> 128.000 MHz exact ALTPLL
--   - U_adsb_shell: Portable Verilog shell wrapping unmodified SpinalHDL AdsbRxCore
--     * Mode 0: RAW_IQ_PASSTHROUGH (LMS6002D -> FX3 RX)
--     * Mode 1: ADSB_RF_LIVE (LMS6002D -> 15-tap HB DDC -> AdsbRxCore -> Packetizer -> FX3 RX)
--     * Mode 2: ADSB_SIGMF_REPLAY (FX3 TX -> 8 Msps Pacer -> AdsbRxCore -> Packetizer -> FX3 RX)
--   - Dedicated xb_gpio PIO CSR mailbox (zero Nios II firmware edits, stock libbladeRF).

library ieee;
    use ieee.std_logic_1164.all;
    use ieee.numeric_std.all;

library work;
    use work.bladerf_p.all;
    use work.fifo_readwrite_p.all;

architecture adsb_more1090_bladerf of bladerf is

    alias sys_rst  is fx3_ctl(7);
    alias rx_clock is lms_rx_clock_out;
    alias tx_clock is c4_tx_clock;

    -- Dedicated 8192-word TX sample FIFO (32 M9K = 4x USB 3.0 SS DMA blocks)
    constant ADSB_TX_FIFO_LENGTH : natural := 8192;
    constant ADSB_RX_FIFO_LENGTH : natural := RX_FIFO_LENGTH; -- 4096 words (16 M9K)

    -- Portable Verilog ADS-B shell component declaration
    component adsb_bladerf_x115_shell is
        port (
            aclk               : in  std_logic;
            adsb_pll_locked    : in  std_logic;
            nios_clk           : in  std_logic;
            nios_reset         : in  std_logic;
            xb_gpio_dir        : in  std_logic_vector(31 downto 0);
            xb_gpio_out        : in  std_logic_vector(31 downto 0);
            xb_gpio_in         : out std_logic_vector(31 downto 0);
            lms_rx_clk         : in  std_logic;
            lms_rx_reset       : in  std_logic;
            lms_rx_i           : in  std_logic_vector(11 downto 0);
            lms_rx_q           : in  std_logic_vector(11 downto 0);
            lms_rx_valid       : in  std_logic;
            fx3_pclk           : in  std_logic;
            fx3_reset          : in  std_logic;
            fx3_usb_speed_hs   : in  std_logic;
            fx3_rx_en          : in  std_logic;
            fx3_tx_en          : in  std_logic;
            tx_fifo_rdata      : in  std_logic_vector(31 downto 0);
            tx_fifo_empty      : in  std_logic;
            tx_fifo_rdreq      : out std_logic;
            rx_fifo_wdata      : out std_logic_vector(31 downto 0);
            rx_fifo_wrreq      : out std_logic;
            rx_fifo_full       : in  std_logic;
            led_frame_activity : out std_logic;
            led_overflow       : out std_logic
        );
    end component;

    signal \80MHz\          : std_logic;
    signal fx3_pclk_pll     : std_logic;
    signal adsb_aclk        : std_logic;
    signal adsb_pll_locked  : std_logic;

    signal nios_gpio        : nios_gpio_t;
    signal nios_gpo_slv     : std_logic_vector(31 downto 0);

    signal nios_xb_gpio_in  : std_logic_vector(31 downto 0);
    signal nios_xb_gpio_out : std_logic_vector(31 downto 0);
    signal nios_xb_gpio_dir : std_logic_vector(31 downto 0);

    signal i2c_scl_in       : std_logic;
    signal i2c_scl_out      : std_logic;
    signal i2c_scl_oen      : std_logic;
    signal i2c_sda_in       : std_logic;
    signal i2c_sda_out      : std_logic;
    signal i2c_sda_oen      : std_logic;

    signal sys_rst_sync     : std_logic;
    signal sys_rst_80M      : std_logic;
    signal rx_reset         : std_logic;
    signal tx_reset         : std_logic;

    signal usb_speed        : std_logic;
    signal pclk_rx_enable   : std_logic;
    signal pclk_tx_enable   : std_logic;
    signal lms_rx_en_sync   : std_logic;

    -- TX sample FIFO signals (both clocks on fx3_pclk_pll)
    signal tx_fifo_wdata    : std_logic_vector(31 downto 0);
    signal tx_fifo_wreq     : std_logic;
    signal tx_fifo_wfull    : std_logic;
    signal tx_fifo_wempty   : std_logic;
    signal tx_fifo_wused    : std_logic_vector(12 downto 0);
    signal tx_fifo_rdata    : std_logic_vector(31 downto 0);
    signal tx_fifo_rreq     : std_logic;
    signal tx_fifo_rempty   : std_logic;

    -- RX sample FIFO signals (both clocks on fx3_pclk_pll)
    signal rx_fifo_wdata    : std_logic_vector(31 downto 0);
    signal rx_fifo_wreq     : std_logic;
    signal rx_fifo_wfull    : std_logic;
    signal rx_fifo_rdata    : std_logic_vector(31 downto 0);
    signal rx_fifo_rreq     : std_logic;
    signal rx_fifo_rempty   : std_logic;
    signal rx_fifo_rfull    : std_logic;
    signal rx_fifo_rused    : std_logic_vector(11 downto 0);

    -- Meta FIFOs (kept minimal for stock fx3_gpif port compatibility; meta_enable='0')
    signal rx_meta_fifo     : meta_fifo_rx_t := META_FIFO_RX_T_DEFAULT;
    signal tx_meta_fifo     : meta_fifo_tx_t := META_FIFO_TX_T_DEFAULT;

    signal fx3_gpif_in      : std_logic_vector(31 downto 0);
    signal fx3_gpif_out     : std_logic_vector(31 downto 0);
    signal fx3_gpif_oe      : std_logic;
    signal fx3_ctl_in       : std_logic_vector(12 downto 0);
    signal fx3_ctl_out      : std_logic_vector(12 downto 0);
    signal fx3_ctl_oe       : std_logic_vector(12 downto 0);

    signal lms_rx_data_reg      : signed(11 downto 0);
    signal lms_rx_iq_select_reg : std_logic;
    signal lms_sample_i         : signed(11 downto 0);
    signal lms_sample_q         : signed(11 downto 0);
    signal lms_sample_valid     : std_logic;

    signal nios_sdo         : std_logic;
    signal nios_sdio        : std_logic;
    signal nios_sclk        : std_logic;
    signal nios_ss_n        : std_logic_vector(1 downto 0);
    signal nios_lms_sdio    : std_logic;
    signal nios_lms_sclk    : std_logic;
    signal nios_lms_sen     : std_logic;

    signal command_serial_in  : std_logic;
    signal command_serial_out : std_logic;

    signal rx_trigger_ctl   : std_logic_vector(7 downto 0);
    signal tx_trigger_ctl   : std_logic_vector(7 downto 0);

    signal led1_blink       : std_logic := '0';
    signal led_frame_act    : std_logic;
    signal led_ovf          : std_logic;

begin

    -- =========================================================================
    -- 1. PLLs: Stock 80 MHz Nios + 100 MHz FX3 + Dedicated 128.000 MHz ADS-B PLL
    -- =========================================================================
    U_pll : entity work.pll
        port map (
            inclk0 => c4_clock,
            c0     => \80MHz\,
            locked => open
        );

    U_fx3_pll : entity work.fx3_pll
        port map (
            inclk0 => fx3_pclk,
            c0     => fx3_pclk_pll,
            locked => open
        );

    U_adsb_pll : entity work.adsb_pll
        port map (
            areset => '0',
            inclk0 => c4_clock,
            c0     => adsb_aclk,
            locked => adsb_pll_locked
        );

    -- =========================================================================
    -- 2. Reset & Control Synchronizers
    -- =========================================================================
    U_sys_reset_sync : entity work.reset_synchronizer
        generic map (
            INPUT_LEVEL  => '1',
            OUTPUT_LEVEL => '1'
        )
        port map (
            clock => fx3_pclk_pll,
            async => sys_rst,
            sync  => sys_rst_sync
        );

    U_80M_reset_sync : entity work.reset_synchronizer
        generic map (
            INPUT_LEVEL  => '1',
            OUTPUT_LEVEL => '1'
        )
        port map (
            clock => \80MHz\,
            async => sys_rst,
            sync  => sys_rst_80M
        );

    U_rx_clock_reset : entity work.reset_synchronizer
        generic map (
            INPUT_LEVEL  => '1',
            OUTPUT_LEVEL => '1'
        )
        port map (
            clock => rx_clock,
            async => sys_rst_sync,
            sync  => rx_reset
        );

    U_tx_clock_reset : entity work.reset_synchronizer
        generic map (
            INPUT_LEVEL  => '1',
            OUTPUT_LEVEL => '1'
        )
        port map (
            clock => tx_clock,
            async => sys_rst_sync,
            sync  => tx_reset
        );

    U_usb_speed : entity work.synchronizer
        generic map (
            RESET_LEVEL => '0'
        )
        port map (
            reset => '0',
            clock => fx3_pclk_pll,
            async => nios_gpio.o.usb_speed,
            sync  => usb_speed
        );

    U_lms_rx_en_sync : entity work.synchronizer
        generic map (
            RESET_LEVEL => '0'
        )
        port map (
            reset => rx_reset,
            clock => rx_clock,
            async => nios_gpio.o.lms_rx_enable,
            sync  => lms_rx_en_sync
        );

    -- =========================================================================
    -- 3. FX3 Sample FIFOs (Both clocked on fx3_pclk_pll; CDC handled inside shell)
    -- =========================================================================
    U_tx_sample_fifo : entity work.tx_fifo
        generic map (
            LPM_NUMWORDS            => ADSB_TX_FIFO_LENGTH,
            CLOCKS_ARE_SYNCHRONIZED => "TRUE"
        )
        port map (
            aclr    => sys_rst_sync,
            data    => tx_fifo_wdata,
            rdclk   => fx3_pclk_pll,
            rdreq   => tx_fifo_rreq,
            wrclk   => fx3_pclk_pll,
            wrreq   => tx_fifo_wreq,
            q       => tx_fifo_rdata,
            rdempty => tx_fifo_rempty,
            rdfull  => open,
            rdusedw => open,
            wrempty => tx_fifo_wempty,
            wrfull  => tx_fifo_wfull,
            wrusedw => tx_fifo_wused
        );

    U_rx_sample_fifo : entity work.rx_fifo
        generic map (
            LPM_NUMWORDS            => ADSB_RX_FIFO_LENGTH,
            CLOCKS_ARE_SYNCHRONIZED => "TRUE"
        )
        port map (
            aclr    => not pclk_rx_enable,
            data    => rx_fifo_wdata,
            rdclk   => fx3_pclk_pll,
            rdreq   => rx_fifo_rreq,
            wrclk   => fx3_pclk_pll,
            wrreq   => rx_fifo_wreq,
            q       => rx_fifo_rdata,
            rdempty => rx_fifo_rempty,
            rdfull  => rx_fifo_rfull,
            rdusedw => rx_fifo_rused,
            wrempty => open,
            wrfull  => rx_fifo_wfull,
            wrusedw => open
        );

    -- Stock meta FIFOs kept idle (meta_enable = '0', packet_enable = '0')
    tx_meta_fifo.aclr   <= sys_rst_sync;
    tx_meta_fifo.wclock <= fx3_pclk_pll;
    tx_meta_fifo.rclock <= fx3_pclk_pll;
    tx_meta_fifo.rreq   <= not tx_meta_fifo.rempty;
    U_tx_meta_fifo : entity work.tx_meta_fifo
        generic map (
            LPM_NUMWORDS => META_FIFO_TX_LENGTH
        )
        port map (
            aclr    => tx_meta_fifo.aclr,
            data    => tx_meta_fifo.wdata,
            rdclk   => tx_meta_fifo.rclock,
            rdreq   => tx_meta_fifo.rreq,
            wrclk   => tx_meta_fifo.wclock,
            wrreq   => tx_meta_fifo.wreq,
            q       => tx_meta_fifo.rdata,
            rdempty => tx_meta_fifo.rempty,
            rdfull  => tx_meta_fifo.rfull,
            rdusedw => tx_meta_fifo.rused,
            wrempty => tx_meta_fifo.wempty,
            wrfull  => tx_meta_fifo.wfull,
            wrusedw => tx_meta_fifo.wused
        );

    rx_meta_fifo.aclr   <= not pclk_rx_enable;
    rx_meta_fifo.wclock <= fx3_pclk_pll;
    rx_meta_fifo.rclock <= fx3_pclk_pll;
    rx_meta_fifo.wreq   <= '0';
    rx_meta_fifo.wdata  <= (others => '0');
    U_rx_meta_fifo : entity work.rx_meta_fifo
        generic map (
            LPM_NUMWORDS => META_FIFO_RX_LENGTH
        )
        port map (
            aclr    => rx_meta_fifo.aclr,
            data    => rx_meta_fifo.wdata,
            rdclk   => rx_meta_fifo.rclock,
            rdreq   => rx_meta_fifo.rreq,
            wrclk   => rx_meta_fifo.wclock,
            wrreq   => rx_meta_fifo.wreq,
            q       => rx_meta_fifo.rdata,
            rdempty => rx_meta_fifo.rempty,
            rdfull  => rx_meta_fifo.rfull,
            rdusedw => rx_meta_fifo.rused,
            wrempty => rx_meta_fifo.wempty,
            wrfull  => rx_meta_fifo.wfull,
            wrusedw => rx_meta_fifo.wused
        );

    -- =========================================================================
    -- 4. Stock Nuand FX3 GPIF II Interface
    -- =========================================================================
    U_fx3_gpif : entity work.fx3_gpif
        port map (
            pclk               => fx3_pclk_pll,
            reset              => sys_rst_sync,
            usb_speed          => usb_speed,
            meta_enable        => '0',
            packet_enable      => '0',
            rx_enable          => pclk_rx_enable,
            tx_enable          => pclk_tx_enable,
            gpif_in            => fx3_gpif_in,
            gpif_out           => fx3_gpif_out,
            gpif_oe            => fx3_gpif_oe,
            ctl_in             => fx3_ctl_in,
            ctl_out            => fx3_ctl_out,
            ctl_oe             => fx3_ctl_oe,
            tx_fifo_write      => tx_fifo_wreq,
            tx_fifo_full       => tx_fifo_wfull,
            tx_fifo_empty      => tx_fifo_wempty,
            tx_fifo_usedw      => tx_fifo_wused,
            tx_fifo_data       => tx_fifo_wdata,
            tx_timestamp       => (others => '0'),
            tx_meta_fifo_write => tx_meta_fifo.wreq,
            tx_meta_fifo_full  => tx_meta_fifo.wfull,
            tx_meta_fifo_empty => tx_meta_fifo.wempty,
            tx_meta_fifo_usedw => tx_meta_fifo.wused,
            tx_meta_fifo_data  => tx_meta_fifo.wdata,
            rx_fifo_read       => rx_fifo_rreq,
            rx_fifo_full       => rx_fifo_rfull,
            rx_fifo_empty      => rx_fifo_rempty,
            rx_fifo_usedw      => rx_fifo_rused,
            rx_fifo_data       => rx_fifo_rdata,
            rx_meta_fifo_read  => rx_meta_fifo.rreq,
            rx_meta_fifo_full  => rx_meta_fifo.rfull,
            rx_meta_fifo_empty => rx_meta_fifo.rempty,
            rx_meta_fifo_usedr => rx_meta_fifo.rused,
            rx_meta_fifo_data  => rx_meta_fifo.rdata
        );

    -- FX3 GPIF bidirectional pins
    register_gpif : process(sys_rst_sync, fx3_pclk_pll)
    begin
        if (sys_rst_sync = '1') then
            fx3_gpif    <= (others => 'Z');
            fx3_gpif_in <= (others => '0');
        elsif rising_edge(fx3_pclk_pll) then
            fx3_gpif_in <= fx3_gpif;
            if (fx3_gpif_oe = '1') then
                fx3_gpif <= fx3_gpif_out;
            else
                fx3_gpif <= (others => 'Z');
            end if;
        end if;
    end process;

    generate_ctl : for i in fx3_ctl'range generate
        fx3_ctl(i) <= fx3_ctl_out(i) when fx3_ctl_oe(i) = '1' else 'Z';
    end generate;

    generate_fx3_ctl_in_synch : for i in fx3_ctl'range generate
        U_fx3_ctl_in_sync : entity work.synchronizer
            generic map (
                RESET_LEVEL => '0'
            )
            port map (
                reset => sys_rst_sync,
                clock => fx3_pclk_pll,
                async => fx3_ctl(i),
                sync  => fx3_ctl_in(i)
            );
    end generate;

    -- =========================================================================
    -- 5. LMS6002D Interface (RX Active, RF TX Permanently Muted)
    -- =========================================================================
    lms_rx_data_reg      <= lms_rx_data when rising_edge(rx_clock);
    lms_rx_iq_select_reg <= lms_rx_iq_select when rising_edge(rx_clock);

    U_lms6002d : entity work.lms6002d
        port map (
            rx_clock        => rx_clock,
            rx_reset        => rx_reset,
            rx_enable       => lms_rx_en_sync,
            rx_lms_data     => lms_rx_data_reg,
            rx_lms_iq_sel   => lms_rx_iq_select_reg,
            rx_lms_enable   => open,
            rx_sample_i     => lms_sample_i,
            rx_sample_q     => lms_sample_q,
            rx_sample_valid => lms_sample_valid,
            tx_clock        => tx_clock,
            tx_reset        => tx_reset,
            tx_enable       => '0',
            tx_sample_i     => (others => '0'),
            tx_sample_q     => (others => '0'),
            tx_sample_valid => '0',
            tx_lms_data     => lms_tx_data,
            tx_lms_iq_sel   => lms_tx_iq_select,
            tx_lms_enable   => open
        );

    -- =========================================================================
    -- 6. High-Sensitivity ADS-B Receiver Shell + Unmodified AdsbRxCore
    -- =========================================================================
    U_adsb_shell : adsb_bladerf_x115_shell
        port map (
            aclk               => adsb_aclk,
            adsb_pll_locked    => adsb_pll_locked,
            nios_clk           => \80MHz\,
            nios_reset         => sys_rst_80M,
            xb_gpio_dir        => nios_xb_gpio_dir,
            xb_gpio_out        => nios_xb_gpio_out,
            xb_gpio_in         => nios_xb_gpio_in,
            lms_rx_clk         => rx_clock,
            lms_rx_reset       => rx_reset,
            lms_rx_i           => std_logic_vector(lms_sample_i),
            lms_rx_q           => std_logic_vector(lms_sample_q),
            lms_rx_valid       => lms_sample_valid,
            fx3_pclk           => fx3_pclk_pll,
            fx3_reset          => sys_rst_sync,
            fx3_usb_speed_hs   => usb_speed,
            fx3_rx_en          => pclk_rx_enable,
            fx3_tx_en          => pclk_tx_enable,
            tx_fifo_rdata      => tx_fifo_rdata,
            tx_fifo_empty      => tx_fifo_rempty,
            tx_fifo_rdreq      => tx_fifo_rreq,
            rx_fifo_wdata      => rx_fifo_wdata,
            rx_fifo_wrreq      => rx_fifo_wreq,
            rx_fifo_full       => rx_fifo_wfull,
            led_frame_activity => led_frame_act,
            led_overflow       => led_ovf
        );

    -- =========================================================================
    -- 7. Stock Nuand Nios II Control System (LMS SPI, Si5338, VCTCXO, CSR Mailbox)
    -- =========================================================================
    register_uart : process(sys_rst_80M, \80MHz\) is
    begin
        if (sys_rst_80M = '1') then
            command_serial_in <= '1';
            fx3_uart_rxd      <= 'Z';
        elsif rising_edge(\80MHz\) then
            command_serial_in <= fx3_uart_txd;
            fx3_uart_rxd      <= command_serial_out;
        end if;
    end process;

    U_nios_system : component nios_system
        port map (
            clk_clk                         => \80MHz\,
            reset_reset_n                   => '1',
            dac_MISO                        => nios_sdo,
            dac_MOSI                        => nios_sdio,
            dac_SCLK                        => nios_sclk,
            dac_SS_n                        => nios_ss_n,
            spi_MISO                        => lms_sdo,
            spi_MOSI                        => nios_lms_sdio,
            spi_SCLK                        => nios_lms_sclk,
            spi_SS_n                        => nios_lms_sen,
            gpio_in_port                    => pack(nios_gpio.i, '0'),
            gpio_out_port                   => nios_gpo_slv,
            xb_gpio_in_port                 => nios_xb_gpio_in,
            xb_gpio_out_port                => nios_xb_gpio_out,
            xb_gpio_dir_export              => nios_xb_gpio_dir,
            command_serial_in               => command_serial_in,
            command_serial_out              => command_serial_out,
            correction_tx_phase_gain_export => open,
            correction_rx_phase_gain_export => open,
            oc_i2c_scl_pad_o                => i2c_scl_out,
            oc_i2c_scl_padoen_o             => i2c_scl_oen,
            oc_i2c_sda_pad_i                => i2c_sda_in,
            oc_i2c_sda_pad_o                => i2c_sda_out,
            oc_i2c_sda_padoen_o             => i2c_sda_oen,
            oc_i2c_arst_i                   => '0',
            oc_i2c_scl_pad_i                => i2c_scl_in,
            rx_tamer_ts_sync_in             => '0',
            rx_tamer_ts_sync_out            => open,
            rx_tamer_ts_pps                 => '0',
            rx_tamer_ts_clock               => rx_clock,
            rx_tamer_ts_reset               => '1',
            rx_tamer_ts_time                => open,
            tx_tamer_ts_sync_in             => '0',
            tx_tamer_ts_sync_out            => open,
            tx_tamer_ts_pps                 => '0',
            tx_tamer_ts_clock               => tx_clock,
            tx_tamer_ts_reset               => '1',
            tx_tamer_ts_time                => open,
            vctcxo_tamer_tune_ref           => ref_vctcxo_tune,
            vctcxo_tamer_vctcxo_clock       => c4_clock,
            rx_trigger_ctl_out_port         => rx_trigger_ctl,
            tx_trigger_ctl_out_port         => tx_trigger_ctl,
            rx_trigger_ctl_in_port          => rx_trigger_ctl,
            tx_trigger_ctl_in_port          => tx_trigger_ctl,
            arbiter_request                 => "00",
            arbiter_granted                 => open,
            arbiter_ack                     => "00",
            agc_dc_i_max_export             => open,
            agc_dc_q_max_export             => open,
            agc_dc_i_mid_export             => open,
            agc_dc_q_mid_export             => open,
            agc_dc_i_min_export             => open,
            agc_dc_q_min_export             => open
        );

    nios_gpio.o              <= unpack(nios_gpo_slv);
    nios_gpio.i.gpo_readback <= nios_gpio.o;
    nios_gpio.i.nios_ss_n    <= nios_ss_n;
    nios_gpio.i.xb_mode2     <= nios_gpio.o.xb_mode;

    -- LMS SPI owned directly by Nios II
    lms_sdio <= nios_lms_sdio;
    lms_sclk <= nios_lms_sclk;
    lms_sen  <= nios_lms_sen;

    -- VCTCXO trim DAC SPI (register dac_csx on 80 MHz to match bladerf-hosted timing)
    dac_sclk <= nios_sclk;
    dac_sdi  <= nios_sdio;
    nios_sdo <= dac_sdo;

    reg_dac_csx : process(sys_rst_80M, \80MHz\) is
    begin
        if (sys_rst_80M = '1') then
            dac_csx <= '1';
        elsif rising_edge(\80MHz\) then
            dac_csx <= nios_ss_n(0);
        end if;
    end process;

    -- Si5338 I2C
    si_scl     <= i2c_scl_out when i2c_scl_oen = '0' else 'Z';
    si_sda     <= i2c_sda_out when i2c_sda_oen = '0' else 'Z';
    i2c_scl_in <= si_scl;
    i2c_sda_in <= si_sda;

    -- LMS6002D control & RF switches
    -- Note: lms_tx_enable must follow nios_gpio.o.lms_tx_enable so libbladeRF can lock
    -- the LMS6002D TX VCO/PLL during bladerf1_initialize(); TX baseband stays zeroed in U_lms6002d.
    lms_reset     <= nios_gpio.o.lms_reset;
    lms_rx_enable <= nios_gpio.o.lms_rx_enable;
    lms_tx_enable <= nios_gpio.o.lms_tx_enable;
    lms_rx_v      <= nios_gpio.o.lms_rx_v;
    lms_tx_v      <= nios_gpio.o.lms_tx_v;

    -- Expansion header unused (xb_gpio PIOs dedicated internally to ADS-B CSR mailbox)
    exp_gpio      <= (others => 'Z');
    exp_spi_clock <= '0';
    exp_spi_mosi  <= '0';
    mini_exp1     <= 'Z';
    mini_exp2     <= 'Z';

    -- FX3 UART CTS
    set_fx3_uart_cts : process(sys_rst_sync, fx3_pclk_pll) is
    begin
        if (sys_rst_sync = '1') then
            fx3_uart_cts <= 'Z';
        elsif rising_edge(fx3_pclk_pll) then
            fx3_uart_cts <= '1';
        end if;
    end process;

    -- Board LEDs: LED1 = 1 Hz heartbeat, LED2 = decoded ADS-B frame activity, LED3 = overflow
    toggle_led1 : process(fx3_pclk_pll)
        variable count : natural range 0 to 100_000_000 := 100_000_000;
    begin
        if rising_edge(fx3_pclk_pll) then
            count := count - 1;
            if (count = 0) then
                count      := 100_000_000;
                led1_blink <= not led1_blink;
            end if;
        end if;
    end process;

    led(1) <= led1_blink    when nios_gpio.o.led_mode = '0' else not nios_gpio.o.leds(1);
    led(2) <= led_frame_act when nios_gpio.o.led_mode = '0' else not nios_gpio.o.leds(2);
    led(3) <= led_ovf       when nios_gpio.o.led_mode = '0' else not nios_gpio.o.leds(3);

end architecture adsb_more1090_bladerf;
