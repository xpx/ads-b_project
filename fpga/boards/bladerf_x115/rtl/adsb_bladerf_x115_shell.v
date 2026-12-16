// Top-Level Portable Shell for Nuand bladeRF 1.0 x115 (Cyclone IV E EP4CE115F23C8).
//
// Wraps unmodified vendor-agnostic AdsbRxCore (Stages 0-6a + AXI4-Lite CSR) with:
//   - Mode 0 (RAW_IQ_PASSTHROUGH): Raw 12-bit LMS6002D SC16_Q11 -> FX3 RX FIFO
//   - Mode 1 (ADSB_RF_LIVE): LMS6002D -> adsb_hb_ddc2x (0/+fs/4/-fs/4 + 2x HB FIR) -> CDC -> Core -> Packetizer -> FX3 RX
//   - Mode 2 (ADSB_SIGMF_REPLAY): FX3 TX FIFO -> CDC -> 8.000 Msps Pacer -> Core -> Packetizer -> FX3 RX
//   - Runtime CSR control via stock libbladeRF expansion_gpio mailbox (zero Nios II firmware edits)
//   - Clean 32-cycle mode-switch drain & AdsbRxCore soft-reset FSM (preserves CSR settings)
`timescale 1ns/1ps

module adsb_bladerf_x115_shell (
    // 128.000 MHz ADS-B fabric clock + PLL lock
    input  wire        aclk,
    input  wire        adsb_pll_locked,

    // Nios II control domain (80 MHz)
    input  wire        nios_clk,
    input  wire        nios_reset,         // active-high sys_rst_80M
    input  wire [31:0] xb_gpio_dir,
    input  wire [31:0] xb_gpio_out,
    output wire [31:0] xb_gpio_in,

    // LMS6002D RX domain (32 MHz @ 16 Msps or 16 MHz @ 8 Msps)
    input  wire        lms_rx_clk,
    input  wire        lms_rx_reset,       // active-high rx_reset
    input  wire [11:0] lms_rx_i,
    input  wire [11:0] lms_rx_q,
    input  wire        lms_rx_valid,

    // FX3 GPIF domain (fx3_pclk_pll = 100 MHz)
    input  wire        fx3_pclk,
    input  wire        fx3_reset,          // active-high sys_rst_sync
    input  wire        fx3_usb_speed_hs,   // 0 = SS (2048w), 1 = HS (1024w)
    input  wire        fx3_rx_en,          // pclk_rx_enable
    input  wire        fx3_tx_en,          // pclk_tx_enable

    // FX3 TX Sample FIFO read interface (Show-Ahead / LPM_SHOWAHEAD = "ON", fx3_pclk domain)
    input  wire [31:0] tx_fifo_rdata,
    input  wire        tx_fifo_empty,
    output wire        tx_fifo_rdreq,

    // FX3 RX Sample FIFO write interface (fx3_pclk domain)
    output wire [31:0] rx_fifo_wdata,
    output wire        rx_fifo_wrreq,
    input  wire        rx_fifo_full,

    // Status LEDs (aclk domain, optional board indicators)
    output wire        led_frame_activity,
    output wire        led_overflow
);
    localparam [1:0]
        MODE_RAW_IQ       = 2'd0,
        MODE_ADSB_RF_LIVE = 2'd1,
        MODE_ADSB_SIGMF   = 2'd2;

    // Symmetric signed 16-bit left-shift with saturation (0..4 bits) for SigMF Replay
    function [15:0] sat_lshift16;
        input signed [15:0] x;
        input [2:0]         sh;
        reg signed [20:0]   shifted;
        begin
            case (sh)
                3'd0:    shifted = {{5{x[15]}}, x};
                3'd1:    shifted = {{4{x[15]}}, x, 1'b0};
                3'd2:    shifted = {{3{x[15]}}, x, 2'b00};
                3'd3:    shifted = {{2{x[15]}}, x, 3'b000};
                default: shifted = {{1{x[15]}}, x, 4'b0000};
            endcase
            if (shifted > 21'sd32767)
                sat_lshift16 = 16'h7FFF;
            else if (shifted < -21'sd32767)
                sat_lshift16 = 16'h8001;
            else
                sat_lshift16 = shifted[15:0];
        end
    endfunction

    // =========================================================================
    // 1. Reset Bridges (Async-Assert / Sync-Deassert per Clock Domain)
    // =========================================================================
    wire raw_aclk_rst_n = adsb_pll_locked && !nios_reset;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg [2:0] aclk_rst_sync;
    (* keep = "true" *) reg aclk_rst_n;
    (* keep = "true" *) reg core_rst_n;

    always @(posedge aclk or negedge raw_aclk_rst_n) begin
        if (!raw_aclk_rst_n) begin
            aclk_rst_sync <= 3'b000;
            aclk_rst_n    <= 1'b0;
            core_rst_n    <= 1'b0;
        end else begin
            aclk_rst_sync <= {aclk_rst_sync[1:0], 1'b1};
            aclk_rst_n    <= aclk_rst_sync[2];
            core_rst_n    <= aclk_rst_sync[1];
        end
    end

    wire nios_rst_n = !nios_reset;
    wire lms_rst_n  = !lms_rx_reset;
    wire fx3_rst_n  = !fx3_reset;

    // Synchronize FX3 control flags into aclk domain
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg fx3_rx_en_s1, fx3_rx_en_s2;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg fx3_hs_s1, fx3_hs_s2;

    always @(posedge aclk or negedge aclk_rst_n) begin
        if (!aclk_rst_n) begin
            fx3_rx_en_s1 <= 1'b0;
            fx3_rx_en_s2 <= 1'b0;
            fx3_hs_s1    <= 1'b0;
            fx3_hs_s2    <= 1'b0;
        end else begin
            fx3_rx_en_s1 <= fx3_rx_en;
            fx3_rx_en_s2 <= fx3_rx_en_s1;
            fx3_hs_s1    <= fx3_usb_speed_hs;
            fx3_hs_s2    <= fx3_hs_s1;
        end
    end

    // =========================================================================
    // 2. CSR Mailbox & Configuration Wires (aclk domain)
    // =========================================================================
    wire [7:0]  axil_awaddr;
    wire        axil_awvalid;
    wire        axil_awready;
    wire [31:0] axil_wdata;
    wire [3:0]  axil_wstrb;
    wire        axil_wvalid;
    wire        axil_wready;
    wire [1:0]  axil_bresp;
    wire        axil_bvalid;
    wire        axil_bready;
    wire [7:0]  axil_araddr;
    wire        axil_arvalid;
    wire        axil_arready;
    wire [31:0] axil_rdata;
    wire [1:0]  axil_rresp;
    wire        axil_rvalid;
    wire        axil_rready;

    wire [1:0]  cfg_rx_mode;
    wire        cfg_ddc_enable;
    wire        cfg_hb_enable;
    wire        cfg_sw_flush_pulse;
    wire        cfg_mode_reset_pulse;
    wire [1:0]  cfg_ddc_mix_mode;
    wire [2:0]  cfg_rf_lshift;
    wire [2:0]  cfg_sigmf_lshift;
    wire        cfg_pre_dc_en;
    wire [15:0] cfg_sigmf_pace_div;
    wire [23:0] cfg_flush_timeout_cycles;
    wire [31:0] cfg_hb_period_cycles;
    wire [1:0]  cfg_iq_tap_mode;
    wire        cfg_iq_snap_trig_pulse;
    wire        sticky_rf_ovf;
    wire        sticky_pkt_drop;

    reg         core_soft_rst_req;
    wire        core_soft_rst_ack;

    // Mode-switch drain FSM signals
    reg  [1:0]  active_mode;
    reg         mode_switching;
    reg         drain_flush_req;
    wire        drain_flush_done;
    reg         fifo_clr_req;
    reg  [4:0]  drain_cnt;

    // Counters
    reg  [47:0] shell_sample_cnt;
    reg  [31:0] cnt_rf_samples;
    reg  [31:0] cnt_sigmf_samples;
    reg  [31:0] cnt_rf_ovf;
    reg  [31:0] cnt_pkt_sent;
    reg  [31:0] cnt_pkt_drop;
    reg  [31:0] cnt_hb_sent;
    reg  [31:0] cnt_iq_blk_sent;
    reg  [31:0] cnt_iq_drop;

    // FIFO level wires
    wire [9:0]  rf_fifo_wr_level;
    wire [9:0]  rf_fifo_rd_level;
    wire [9:0]  tx_fifo_wr_level;
    wire [9:0]  tx_fifo_rd_level;
    wire [9:0]  rx_fifo_wr_level;
    wire [9:0]  rx_fifo_rd_level;

    // Overflow / packet event pulses
    wire        ev_rf_ovf_pulse;
    wire        ev_pkt_sent_pulse;
    wire        ev_pkt_drop_pulse;
    wire        ev_hb_sent_pulse;
    wire        ev_iq_blk_sent_pulse;
    wire        ev_iq_drop_pulse;

    /* verilator lint_off UNUSEDSIGNAL */
    wire _unused_levels = &{1'b0, rf_fifo_wr_level, tx_fifo_wr_level, rx_fifo_rd_level,
                            rf_fifo_rd_level[1:0], tx_fifo_rd_level[1:0], rx_fifo_wr_level[1:0]};
    /* verilator lint_on UNUSEDSIGNAL */

    adsb_csr_mailbox u_csr_mb (
        .nios_clk                 (nios_clk),
        .nios_rst_n               (nios_rst_n),
        .xb_gpio_dir              (xb_gpio_dir),
        .xb_gpio_out              (xb_gpio_out),
        .xb_gpio_in               (xb_gpio_in),
        .aclk                     (aclk),
        .aresetn                  (aclk_rst_n),
        .m_axil_awaddr            (axil_awaddr),
        .m_axil_awvalid           (axil_awvalid),
        .m_axil_awready           (axil_awready),
        .m_axil_wdata             (axil_wdata),
        .m_axil_wstrb             (axil_wstrb),
        .m_axil_wvalid            (axil_wvalid),
        .m_axil_wready            (axil_wready),
        .m_axil_bresp             (axil_bresp),
        .m_axil_bvalid            (axil_bvalid),
        .m_axil_bready            (axil_bready),
        .m_axil_araddr            (axil_araddr),
        .m_axil_arvalid           (axil_arvalid),
        .m_axil_arready           (axil_arready),
        .m_axil_rdata             (axil_rdata),
        .m_axil_rresp             (axil_rresp),
        .m_axil_rvalid            (axil_rvalid),
        .m_axil_rready            (axil_rready),
        .core_soft_rst_req        (core_soft_rst_req),
        .core_soft_rst_ack        (core_soft_rst_ack),
        .cfg_rx_mode              (cfg_rx_mode),
        .cfg_ddc_enable           (cfg_ddc_enable),
        .cfg_hb_enable            (cfg_hb_enable),
        .cfg_sw_flush_pulse       (cfg_sw_flush_pulse),
        .cfg_mode_reset_pulse     (cfg_mode_reset_pulse),
        .cfg_ddc_mix_mode         (cfg_ddc_mix_mode),
        .cfg_rf_lshift            (cfg_rf_lshift),
        .cfg_sigmf_lshift         (cfg_sigmf_lshift),
        .cfg_pre_dc_en            (cfg_pre_dc_en),
        .cfg_sigmf_pace_div       (cfg_sigmf_pace_div),
        .cfg_flush_timeout_cycles (cfg_flush_timeout_cycles),
        .cfg_hb_period_cycles     (cfg_hb_period_cycles),
        .cfg_iq_tap_mode          (cfg_iq_tap_mode),
        .cfg_iq_snap_trig_pulse   (cfg_iq_snap_trig_pulse),
        .st_pll_locked            (adsb_pll_locked),
        .st_mode_switching        (mode_switching),
        .st_active_mode           (active_mode),
        .st_usb_speed_hs          (fx3_hs_s2),
        .st_fx3_rx_en             (fx3_rx_en_s2),
        .st_rf_fifo_level         (rf_fifo_rd_level[9:2]),
        .st_tx_fifo_level         (tx_fifo_rd_level[9:2]),
        .st_rx_fifo_level         (rx_fifo_wr_level[9:2]),
        .ev_rf_ovf_pulse          (ev_rf_ovf_pulse),
        .ev_pkt_drop_pulse        (ev_pkt_drop_pulse),
        .cnt_rf_samples           (cnt_rf_samples),
        .cnt_sigmf_samples        (cnt_sigmf_samples),
        .cnt_rf_ovf               (cnt_rf_ovf),
        .cnt_pkt_sent             (cnt_pkt_sent),
        .cnt_pkt_drop             (cnt_pkt_drop),
        .cnt_hb_sent              (cnt_hb_sent),
        .cnt_iq_blk_sent          (cnt_iq_blk_sent),
        .cnt_iq_drop              (cnt_iq_drop),
        .sticky_rf_ovf            (sticky_rf_ovf),
        .sticky_pkt_drop          (sticky_pkt_drop)
    );

    // =========================================================================
    // 3. Clean Runtime Mode-Switch Drain & Soft-Reset FSM (aclk domain)
    // =========================================================================
    localparam [2:0]
        MS_RUN        = 3'd0,
        MS_FLUSH_PKT  = 3'd1,
        MS_FIFO_CLR   = 3'd2,
        MS_CORE_SR    = 3'd3,
        MS_SETTLE     = 3'd4;

    reg [2:0] ms_state;

    always @(posedge aclk or negedge aclk_rst_n) begin
        if (!aclk_rst_n) begin
            ms_state          <= MS_RUN;
            active_mode       <= MODE_ADSB_RF_LIVE;
            mode_switching    <= 1'b0;
            drain_flush_req   <= 1'b0;
            fifo_clr_req      <= 1'b0;
            core_soft_rst_req <= 1'b0;
            drain_cnt         <= 5'd0;
        end else begin
            case (ms_state)
                MS_RUN: begin
                    mode_switching    <= 1'b0;
                    drain_flush_req   <= 1'b0;
                    fifo_clr_req      <= 1'b0;
                    core_soft_rst_req <= 1'b0;
                    if (cfg_mode_reset_pulse || (cfg_rx_mode != active_mode)) begin
                        mode_switching  <= 1'b1;
                        drain_flush_req <= (active_mode != MODE_RAW_IQ);
                        ms_state        <= MS_FLUSH_PKT;
                    end
                end

                MS_FLUSH_PKT: begin
                    if ((active_mode == MODE_RAW_IQ) || drain_flush_done) begin
                        drain_flush_req <= 1'b0;
                        fifo_clr_req    <= 1'b1;
                        drain_cnt       <= 5'd0;
                        ms_state        <= MS_FIFO_CLR;
                    end
                end

                MS_FIFO_CLR: begin
                    // Hold FIFO clear long enough to synchronize across lms_rx_clk & fx3_pclk
                    if (drain_cnt == 5'd31) begin
                        fifo_clr_req      <= 1'b0;
                        core_soft_rst_req <= 1'b1;
                        ms_state          <= MS_CORE_SR;
                    end else begin
                        drain_cnt <= drain_cnt + 5'd1;
                    end
                end

                MS_CORE_SR: begin
                    if (core_soft_rst_ack) begin
                        core_soft_rst_req <= 1'b0;
                        active_mode       <= cfg_rx_mode;
                        drain_cnt         <= 5'd0;
                        ms_state          <= MS_SETTLE;
                    end
                end

                MS_SETTLE: begin
                    if (drain_cnt == 5'd15) begin
                        mode_switching <= 1'b0;
                        ms_state       <= MS_RUN;
                    end else begin
                        drain_cnt <= drain_cnt + 5'd1;
                    end
                end

                default: ms_state <= MS_RUN;
            endcase
        end
    end

    // =========================================================================
    // 4. Synchronize Static/Quasi-Static Controls to lms_rx_clk & fx3_pclk
    // =========================================================================
    // lms_rx_clk domain sync
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg [1:0] lms_mode_s1, lms_mode_s2;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg       lms_ddc_en_s1, lms_ddc_en_s2;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg [1:0] lms_mix_s1, lms_mix_s2;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg [2:0] lms_lsh_s1, lms_lsh_s2;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg       lms_predc_s1, lms_predc_s2;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg       lms_clr_s1, lms_clr_s2;

    always @(posedge lms_rx_clk or negedge lms_rst_n) begin
        if (!lms_rst_n) begin
            lms_mode_s1   <= MODE_ADSB_RF_LIVE; lms_mode_s2   <= MODE_ADSB_RF_LIVE;
            lms_ddc_en_s1 <= 1'b1;              lms_ddc_en_s2 <= 1'b1;
            lms_mix_s1    <= 2'b00;             lms_mix_s2    <= 2'b00;
            lms_lsh_s1    <= 3'd4;              lms_lsh_s2    <= 3'd4;
            lms_predc_s1  <= 1'b0;              lms_predc_s2  <= 1'b0;
            lms_clr_s1    <= 1'b0;              lms_clr_s2    <= 1'b0;
        end else begin
            lms_mode_s1   <= active_mode;       lms_mode_s2   <= lms_mode_s1;
            lms_ddc_en_s1 <= cfg_ddc_enable;    lms_ddc_en_s2 <= lms_ddc_en_s1;
            lms_mix_s1    <= cfg_ddc_mix_mode;  lms_mix_s2    <= lms_mix_s1;
            lms_lsh_s1    <= cfg_rf_lshift;     lms_lsh_s2    <= lms_lsh_s1;
            lms_predc_s1  <= cfg_pre_dc_en;     lms_predc_s2  <= lms_predc_s1;
            lms_clr_s1    <= fifo_clr_req;      lms_clr_s2    <= lms_clr_s1;
        end
    end

    // fx3_pclk domain sync
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg [1:0] fx3_mode_s1, fx3_mode_s2;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg       fx3_sw_s1, fx3_sw_s2;
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg       fx3_clr_s1, fx3_clr_s2;

    always @(posedge fx3_pclk or negedge fx3_rst_n) begin
        if (!fx3_rst_n) begin
            fx3_mode_s1 <= MODE_ADSB_RF_LIVE; fx3_mode_s2 <= MODE_ADSB_RF_LIVE;
            fx3_sw_s1   <= 1'b0;              fx3_sw_s2   <= 1'b0;
            fx3_clr_s1  <= 1'b0;              fx3_clr_s2  <= 1'b0;
        end else begin
            fx3_mode_s1 <= active_mode;       fx3_mode_s2 <= fx3_mode_s1;
            fx3_sw_s1   <= mode_switching;    fx3_sw_s2   <= fx3_sw_s1;
            fx3_clr_s1  <= fifo_clr_req;      fx3_clr_s2  <= fx3_clr_s1;
        end
    end

    // =========================================================================
    // 5. RF Ingress Path: LMS6002D -> adsb_hb_ddc2x -> u_fifo_rf (lms -> aclk)
    // =========================================================================
    wire [15:0] ddc_out_i;
    wire [15:0] ddc_out_q;
    wire        ddc_out_valid;

    wire lms_ddc_rst_n = lms_rst_n && !lms_clr_s2;

    adsb_hb_ddc2x u_ddc (
        .clk          (lms_rx_clk),
        .rst_n        (lms_ddc_rst_n),
        .in_i         (lms_rx_i),
        .in_q         (lms_rx_q),
        .in_valid     (lms_rx_valid),
        .raw_mode     (lms_mode_s2 == MODE_RAW_IQ),
        .ddc_enable   (lms_ddc_en_s2),
        .ddc_mix_mode (lms_mix_s2),
        .pre_dc_en    (lms_predc_s2),
        .rf_lshift    (lms_lsh_s2),
        .out_i        (ddc_out_i),
        .out_q        (ddc_out_q),
        .out_valid    (ddc_out_valid)
    );

    wire        rf_fifo_wr_full;
    wire [31:0] rf_fifo_rd_data;
    wire        rf_fifo_rd_empty;
    wire        rf_fifo_rd_en;
    wire        rf_fifo_wr_en = ddc_out_valid && (lms_mode_s2 != MODE_ADSB_SIGMF) && !lms_clr_s2;

    // Cross RF overflow toggle from lms_rx_clk -> aclk
    reg rf_ovf_tog_lms;
    always @(posedge lms_rx_clk or negedge lms_rst_n) begin
        if (!lms_rst_n) begin
            rf_ovf_tog_lms <= 1'b0;
        end else if (rf_fifo_wr_en && rf_fifo_wr_full) begin
            rf_ovf_tog_lms <= ~rf_ovf_tog_lms;
        end
    end

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg rf_ovf_s1, rf_ovf_s2, rf_ovf_prev;
    always @(posedge aclk or negedge aclk_rst_n) begin
        if (!aclk_rst_n) begin
            rf_ovf_s1   <= 1'b0;
            rf_ovf_s2   <= 1'b0;
            rf_ovf_prev <= 1'b0;
        end else begin
            rf_ovf_s1   <= rf_ovf_tog_lms;
            rf_ovf_s2   <= rf_ovf_s1;
            rf_ovf_prev <= rf_ovf_s2;
        end
    end
    assign ev_rf_ovf_pulse = (rf_ovf_s2 != rf_ovf_prev);

    wire fifo_aclk_rst_n = aclk_rst_n && !fifo_clr_req;

    adsb_async_fifo #(
        .DATA_WIDTH (32),
        .ADDR_WIDTH (9)
    ) u_fifo_rf (
        .wr_clk   (lms_rx_clk),
        .wr_rst_n (lms_ddc_rst_n),
        .wr_en    (rf_fifo_wr_en),
        .wr_data  ({ddc_out_q, ddc_out_i}),
        .wr_full  (rf_fifo_wr_full),
        .wr_level (rf_fifo_wr_level),
        .rd_clk   (aclk),
        .rd_rst_n (fifo_aclk_rst_n),
        .rd_en    (rf_fifo_rd_en),
        .rd_data  (rf_fifo_rd_data),
        .rd_empty (rf_fifo_rd_empty),
        .rd_level (rf_fifo_rd_level)
    );

    // =========================================================================
    // 6. SigMF Replay Ingress Path: FX3 TX FIFO -> u_fifo_tx (fx3 -> aclk) -> 8 Msps Pacer
    // =========================================================================
    wire        tx_cdc_wr_full;
    wire [31:0] tx_cdc_rd_data;
    wire        tx_cdc_rd_empty;
    wire        tx_cdc_rd_en;

    wire fx3_tx_cdc_rst_n = fx3_rst_n && !fx3_clr_s2;
    wire tx_sigmf_active  = (fx3_mode_s2 == MODE_ADSB_SIGMF) && !fx3_sw_s2 && !fx3_clr_s2;
    wire tx_cdc_wr_en     = tx_sigmf_active && fx3_tx_en && !tx_fifo_empty && !tx_cdc_wr_full;

    assign tx_fifo_rdreq  = tx_cdc_wr_en;

    adsb_async_fifo #(
        .DATA_WIDTH (32),
        .ADDR_WIDTH (9)
    ) u_fifo_tx (
        .wr_clk   (fx3_pclk),
        .wr_rst_n (fx3_tx_cdc_rst_n),
        .wr_en    (tx_cdc_wr_en),
        .wr_data  (tx_fifo_rdata),
        .wr_full  (tx_cdc_wr_full),
        .wr_level (tx_fifo_wr_level),
        .rd_clk   (aclk),
        .rd_rst_n (fifo_aclk_rst_n),
        .rd_en    (tx_cdc_rd_en),
        .rd_data  (tx_cdc_rd_data),
        .rd_empty (tx_cdc_rd_empty),
        .rd_level (tx_fifo_rd_level)
    );

    // Exact 8.000 Msps SigMF Pacer (default pace_div = 16 @ 128 MHz)
    // Registered 1-stage IQ pipeline buffer decouples u_fifo_rf / u_fifo_tx read pointers
    // from AdsbRxCore.s_axis_iq_tready for clean 128 MHz timing closure on Cyclone IV E -8.
    reg [15:0] pace_cnt;
    wire       sigmf_mode_run = (active_mode == MODE_ADSB_SIGMF) && !mode_switching;
    wire       rf_mode_run    = (active_mode == MODE_ADSB_RF_LIVE) && !mode_switching;
    wire       raw_mode_run   = (active_mode == MODE_RAW_IQ) && !mode_switching;

    wire       core_iq_tready;
    reg [31:0] iq_pipe_tdata;
    reg        iq_pipe_tvalid;
    // Pure registered ready (64 Msps max rate vs 8 Msps required) severs core_iq_tready -> FIFO path
    wire       iq_pipe_can_load = !iq_pipe_tvalid;

    wire       sigmf_pace_fire = sigmf_mode_run && (pace_cnt == 16'd0) && !tx_cdc_rd_empty && iq_pipe_can_load;

    always @(posedge aclk or negedge aclk_rst_n) begin
        if (!aclk_rst_n) begin
            pace_cnt <= 16'd0;
        end else if (!sigmf_mode_run) begin
            pace_cnt <= 16'd0;
        end else if (sigmf_pace_fire) begin
            pace_cnt <= (cfg_sigmf_pace_div > 16'd1) ? (cfg_sigmf_pace_div - 16'd1) : 16'd0;
        end else if (pace_cnt != 16'd0) begin
            pace_cnt <= pace_cnt - 16'd1;
        end
    end

    wire [15:0] sigmf_i_scaled = sat_lshift16(tx_cdc_rd_data[15:0],  cfg_sigmf_lshift);
    wire [15:0] sigmf_q_scaled = sat_lshift16(tx_cdc_rd_data[31:16], cfg_sigmf_lshift);

    // =========================================================================
    // 7. Runtime IQ Input Mux (Registered Pipeline Stage) -> Unmodified AdsbRxCore
    // =========================================================================
    // Registered 1-stage RX egress buffer (64M words/s = 256 MB/s) severs u_fifo_rx.wr_full -> u_pkt/u_fifo_rf
    wire        rx_cdc_wr_full;
    reg  [31:0] rx_pipe_data;
    reg         rx_pipe_valid;
    wire        rx_pipe_can_load = !rx_pipe_valid;

    wire        raw_pass_fire  = raw_mode_run && fx3_rx_en_s2 && !rf_fifo_rd_empty && rx_pipe_can_load;
    wire        rf_core_fire   = rf_mode_run && !rf_fifo_rd_empty && iq_pipe_can_load;

    assign rf_fifo_rd_en = raw_pass_fire || rf_core_fire;
    assign tx_cdc_rd_en  = sigmf_pace_fire;

    always @(posedge aclk or negedge aclk_rst_n) begin
        if (!aclk_rst_n) begin
            iq_pipe_tdata  <= 32'd0;
            iq_pipe_tvalid <= 1'b0;
        end else if (mode_switching) begin
            iq_pipe_tvalid <= 1'b0;
        end else if (sigmf_pace_fire) begin
            iq_pipe_tdata  <= {sigmf_q_scaled, sigmf_i_scaled};
            iq_pipe_tvalid <= 1'b1;
        end else if (rf_core_fire) begin
            iq_pipe_tdata  <= rf_fifo_rd_data;
            iq_pipe_tvalid <= 1'b1;
        end else if (iq_pipe_tvalid && core_iq_tready) begin
            iq_pipe_tvalid <= 1'b0;
        end
    end

    wire [31:0] core_iq_tdata  = iq_pipe_tdata;
    wire        core_iq_tvalid = iq_pipe_tvalid;

    wire [31:0] core_frame_tdata;
    wire        core_frame_tvalid;
    wire        core_frame_tready;
    wire        core_frame_tlast;

    AdsbRxCore u_core (
        .aclk                (aclk),
        .aresetn             (core_rst_n),
        .s_axis_iq_tdata     (core_iq_tdata),
        .s_axis_iq_tvalid    (core_iq_tvalid),
        .s_axis_iq_tready    (core_iq_tready),
        .m_axis_frame_tdata  (core_frame_tdata),
        .m_axis_frame_tvalid (core_frame_tvalid),
        .m_axis_frame_tready (core_frame_tready),
        .m_axis_frame_tlast  (core_frame_tlast),
        .s_axil_ctrl_awaddr  (axil_awaddr),
        .s_axil_ctrl_awvalid (axil_awvalid),
        .s_axil_ctrl_awready (axil_awready),
        .s_axil_ctrl_wdata   (axil_wdata),
        .s_axil_ctrl_wstrb   (axil_wstrb),
        .s_axil_ctrl_wvalid  (axil_wvalid),
        .s_axil_ctrl_wready  (axil_wready),
        .s_axil_ctrl_bresp   (axil_bresp),
        .s_axil_ctrl_bvalid  (axil_bvalid),
        .s_axil_ctrl_bready  (axil_bready),
        .s_axil_ctrl_araddr  (axil_araddr),
        .s_axil_ctrl_arvalid (axil_arvalid),
        .s_axil_ctrl_arready (axil_arready),
        .s_axil_ctrl_rdata   (axil_rdata),
        .s_axil_ctrl_rresp   (axil_rresp),
        .s_axil_ctrl_rvalid  (axil_rvalid),
        .s_axil_ctrl_rready  (axil_rready)
    );

    // =========================================================================
    // 8. Post-DDC IQ Tap (32 M9Ks), Decoded Frame Packetizer & Egress CDC
    // =========================================================================
    // Register tap write port so AdsbRxCore.s_axis_iq_tready stays isolated from u_iq_tap
    reg        iq_tap_we_r;
    reg [31:0] iq_tap_wdata_r;
    reg [47:0] iq_tap_scnt_r;
    wire       iq_tap_clear = fifo_clr_req || mode_switching || !fx3_rx_en_s2 ||
                              (active_mode == MODE_RAW_IQ);

    always @(posedge aclk or negedge aclk_rst_n) begin
        if (!aclk_rst_n) begin
            iq_tap_we_r    <= 1'b0;
            iq_tap_wdata_r <= 32'd0;
            iq_tap_scnt_r  <= 48'd0;
        end else if (iq_tap_clear) begin
            iq_tap_we_r    <= 1'b0;
        end else begin
            iq_tap_we_r    <= core_iq_tvalid && core_iq_tready;
            iq_tap_wdata_r <= core_iq_tdata;
            iq_tap_scnt_r  <= shell_sample_cnt;
        end
    end

    wire        iq_blk_req;
    wire [47:0] iq_blk_first_scnt;
    wire [15:0] iq_blk_num_words;
    wire [1:0]  iq_blk_tap_mode;
    wire        iq_blk_ack;
    wire [31:0] iq_tap_data_out;
    wire        iq_tap_data_valid;
    wire        iq_tap_data_rd;

    adsb_iq_tap u_iq_tap (
        .aclk             (aclk),
        .aresetn          (aclk_rst_n),
        .clear            (iq_tap_clear),
        .iq_wdata         (iq_tap_wdata_r),
        .iq_scnt          (iq_tap_scnt_r),
        .iq_we            (iq_tap_we_r),
        .cfg_tap_mode     (cfg_iq_tap_mode),
        .snap_trig_pulse  (cfg_iq_snap_trig_pulse),
        .frame_trig_pulse (ev_pkt_sent_pulse),
        .blk_req          (iq_blk_req),
        .blk_first_scnt   (iq_blk_first_scnt),
        .blk_num_words    (iq_blk_num_words),
        .blk_tap_mode     (iq_blk_tap_mode),
        .blk_ack          (iq_blk_ack),
        .data_out         (iq_tap_data_out),
        .data_valid       (iq_tap_data_valid),
        .data_rd          (iq_tap_data_rd),
        .ev_iq_drop_pulse (ev_iq_drop_pulse)
    );

    wire [31:0] pkt_tdata;
    wire        pkt_tvalid;
    wire        pkt_tready = (active_mode != MODE_RAW_IQ) && rx_pipe_can_load;

    adsb_frame_packetizer u_pkt (
        .aclk                 (aclk),
        .aresetn              (aclk_rst_n),
        .s_axis_tdata         (core_frame_tdata),
        .s_axis_tvalid        (core_frame_tvalid),
        .s_axis_tready        (core_frame_tready),
        .s_axis_tlast         (core_frame_tlast),
        .m_axis_tdata         (pkt_tdata),
        .m_axis_tvalid        (pkt_tvalid),
        .m_axis_tready        (pkt_tready),
        .enable_pkt           (active_mode != MODE_RAW_IQ),
        .fx3_rx_en            (fx3_rx_en_s2),
        .usb_speed_hs         (fx3_hs_s2),
        .hb_enable            (cfg_hb_enable),
        .hb_period_cycles     (cfg_hb_period_cycles),
        .flush_timeout_cycles (cfg_flush_timeout_cycles),
        .sw_flush_pulse       (cfg_sw_flush_pulse),
        .drain_flush_req      (drain_flush_req),
        .drain_flush_done     (drain_flush_done),
        .active_mode          (active_mode),
        .ddc_enable           (cfg_ddc_enable),
        .pll_locked           (adsb_pll_locked),
        .sticky_rf_ovf        (sticky_rf_ovf),
        .sticky_pkt_drop      (sticky_pkt_drop),
        .shell_sample_cnt     (shell_sample_cnt),
        .rf_ovf_cnt           (cnt_rf_ovf),
        .pkt_drop_cnt_in      (cnt_pkt_drop),
        .ev_pkt_sent_pulse    (ev_pkt_sent_pulse),
        .ev_pkt_drop_pulse    (ev_pkt_drop_pulse),
        .ev_hb_sent_pulse     (ev_hb_sent_pulse),
        .iq_blk_req           (iq_blk_req),
        .iq_blk_first_scnt    (iq_blk_first_scnt),
        .iq_blk_num_words     (iq_blk_num_words),
        .iq_blk_tap_mode      (iq_blk_tap_mode),
        .iq_blk_ack           (iq_blk_ack),
        .iq_data_in           (iq_tap_data_out),
        .iq_data_valid        (iq_tap_data_valid),
        .iq_data_rd           (iq_tap_data_rd),
        .ev_iq_blk_sent_pulse (ev_iq_blk_sent_pulse)
    );

    wire pkt_pipe_fire = (active_mode != MODE_RAW_IQ) && pkt_tvalid && rx_pipe_can_load;

    always @(posedge aclk or negedge aclk_rst_n) begin
        if (!aclk_rst_n) begin
            rx_pipe_data  <= 32'd0;
            rx_pipe_valid <= 1'b0;
        end else if (raw_pass_fire) begin
            rx_pipe_data  <= rf_fifo_rd_data;
            rx_pipe_valid <= 1'b1;
        end else if (pkt_pipe_fire) begin
            rx_pipe_data  <= pkt_tdata;
            rx_pipe_valid <= 1'b1;
        end else if (rx_pipe_valid && !rx_cdc_wr_full) begin
            rx_pipe_valid <= 1'b0;
        end
    end

    wire [31:0] rx_cdc_wr_data = rx_pipe_data;
    wire        rx_cdc_wr_en   = rx_pipe_valid && !rx_cdc_wr_full;

    wire [31:0] rx_cdc_rd_data;
    wire        rx_cdc_rd_empty;
    wire        rx_cdc_rd_en   = fx3_rx_en && !rx_fifo_full && !rx_cdc_rd_empty;

    assign rx_fifo_wdata = rx_cdc_rd_data;
    assign rx_fifo_wrreq = rx_cdc_rd_en;

    adsb_async_fifo #(
        .DATA_WIDTH (32),
        .ADDR_WIDTH (9)
    ) u_fifo_rx (
        .wr_clk   (aclk),
        .wr_rst_n (aclk_rst_n),
        .wr_en    (rx_cdc_wr_en),
        .wr_data  (rx_cdc_wr_data),
        .wr_full  (rx_cdc_wr_full),
        .wr_level (rx_fifo_wr_level),
        .rd_clk   (fx3_pclk),
        .rd_rst_n (fx3_rst_n),
        .rd_en    (rx_cdc_rd_en),
        .rd_data  (rx_cdc_rd_data),
        .rd_empty (rx_cdc_rd_empty),
        .rd_level (rx_fifo_rd_level)
    );

    // =========================================================================
    // 9. Monotonic Shell Counters & Activity LED Stretcher (aclk domain)
    // =========================================================================
    reg [22:0] led_act_cnt;

    always @(posedge aclk or negedge aclk_rst_n) begin
        if (!aclk_rst_n) begin
            shell_sample_cnt  <= 48'd0;
            cnt_rf_samples    <= 32'd0;
            cnt_sigmf_samples <= 32'd0;
            cnt_rf_ovf        <= 32'd0;
            cnt_pkt_sent      <= 32'd0;
            cnt_pkt_drop      <= 32'd0;
            cnt_hb_sent       <= 32'd0;
            cnt_iq_blk_sent   <= 32'd0;
            cnt_iq_drop       <= 32'd0;
            led_act_cnt       <= 23'd0;
        end else begin
            if (ms_state == MS_CORE_SR && core_soft_rst_ack) begin
                // Reset shell sample counter cleanly on mode switch to align with AdsbRxCore TOA=0
                shell_sample_cnt <= 48'd0;
            end else if (core_iq_tvalid && core_iq_tready) begin
                shell_sample_cnt <= shell_sample_cnt + 48'd1;
            end

            if (rf_core_fire)         cnt_rf_samples    <= cnt_rf_samples + 32'd1;
            if (sigmf_pace_fire)      cnt_sigmf_samples <= cnt_sigmf_samples + 32'd1;
            if (ev_rf_ovf_pulse)      cnt_rf_ovf        <= cnt_rf_ovf + 32'd1;
            if (ev_pkt_sent_pulse)    cnt_pkt_sent      <= cnt_pkt_sent + 32'd1;
            if (ev_pkt_drop_pulse)    cnt_pkt_drop      <= cnt_pkt_drop + 32'd1;
            if (ev_hb_sent_pulse)     cnt_hb_sent       <= cnt_hb_sent + 32'd1;
            if (ev_iq_blk_sent_pulse) cnt_iq_blk_sent   <= cnt_iq_blk_sent + 32'd1;
            if (ev_iq_drop_pulse)     cnt_iq_drop       <= cnt_iq_drop + 32'd1;

            // Stretch decoded frame activity LED to ~65 ms @ 128 MHz
            if (ev_pkt_sent_pulse) begin
                led_act_cnt <= 23'h7F_FFFF;
            end else if (led_act_cnt != 23'd0) begin
                led_act_cnt <= led_act_cnt - 23'd1;
            end
        end
    end

    assign led_frame_activity = (led_act_cnt != 23'd0);
    assign led_overflow       = sticky_rf_ovf || sticky_pkt_drop;
endmodule
