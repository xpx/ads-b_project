// CDC-Safe CSR Mailbox bridging Nuand Nios II xb_gpio PIOs (80 MHz) to:
//   - Bank 0x00: Full 32-bit AXI4-Lite master driving AdsbRxCore.s_axil_ctrl (128 MHz)
//   - Bank 0x01: bladeRF x115 Shell CSRs (128 MHz)
//
// Also supports an internal soft-reset RMW helper (core_soft_rst_req) so mode switches
// can pulse AdsbRxCore 0x00[31] cleanly while preserving all user CSR settings.
//
// Host Protocol (stock libbladeRF bladerf_expansion_gpio_*):
//   - Command word in xb_gpio_dir:
//       [31:24] = 8'hAD (magic guard)
//       [23]    = is_write (1=write, 0=read)
//       [22]    = strobe_toggle (host flips on each transaction)
//       [15:8]  = bank (0x00=AdsbRxCore, 0x01=Shell)
//       [7:0]   = byte_addr (word-aligned 0x00..0x7C)
//   - Data word in xb_gpio_out (writes) / xb_gpio_in (reads).
`timescale 1ns/1ps

module adsb_csr_mailbox (
    // Nios II PIO domain (80 MHz)
    input  wire        nios_clk,
    input  wire        nios_rst_n,
    input  wire [31:0] xb_gpio_dir,
    input  wire [31:0] xb_gpio_out,
    output reg  [31:0] xb_gpio_in,

    // ADS-B core domain (128 MHz)
    input  wire        aclk,
    input  wire        aresetn,

    // AXI4-Lite master -> AdsbRxCore.s_axil_ctrl
    output reg  [7:0]  m_axil_awaddr,
    output reg         m_axil_awvalid,
    input  wire        m_axil_awready,
    output reg  [31:0] m_axil_wdata,
    output wire [3:0]  m_axil_wstrb,
    output reg         m_axil_wvalid,
    input  wire        m_axil_wready,
    input  wire [1:0]  m_axil_bresp,
    input  wire        m_axil_bvalid,
    output reg         m_axil_bready,
    output reg  [7:0]  m_axil_araddr,
    output reg         m_axil_arvalid,
    input  wire        m_axil_arready,
    input  wire [31:0] m_axil_rdata,
    input  wire [1:0]  m_axil_rresp,
    input  wire        m_axil_rvalid,
    output reg         m_axil_rready,

    // Internal core soft-reset pulse request from mode-switch drain FSM
    input  wire        core_soft_rst_req,
    output reg         core_soft_rst_ack,

    // Shell control outputs (aclk domain)
    output reg  [1:0]  cfg_rx_mode,
    output reg         cfg_ddc_enable,
    output reg         cfg_hb_enable,
    output reg         cfg_sw_flush_pulse,
    output reg         cfg_mode_reset_pulse,
    output reg  [1:0]  cfg_ddc_mix_mode,
    output reg  [2:0]  cfg_rf_lshift,
    output reg  [2:0]  cfg_sigmf_lshift,
    output reg         cfg_pre_dc_en,
    output reg  [15:0] cfg_sigmf_pace_div,
    output reg  [23:0] cfg_flush_timeout_cycles,
    output reg  [31:0] cfg_hb_period_cycles,
    output reg  [1:0]  cfg_iq_tap_mode,
    output reg         cfg_iq_snap_trig_pulse,

    // Shell status & counters inputs (aclk domain)
    input  wire        st_pll_locked,
    input  wire        st_mode_switching,
    input  wire [1:0]  st_active_mode,
    input  wire        st_usb_speed_hs,
    input  wire        st_fx3_rx_en,
    input  wire [7:0]  st_rf_fifo_level,
    input  wire [7:0]  st_tx_fifo_level,
    input  wire [7:0]  st_rx_fifo_level,
    input  wire        ev_rf_ovf_pulse,
    input  wire        ev_pkt_drop_pulse,
    input  wire [31:0] cnt_rf_samples,
    input  wire [31:0] cnt_sigmf_samples,
    input  wire [31:0] cnt_rf_ovf,
    input  wire [31:0] cnt_pkt_sent,
    input  wire [31:0] cnt_pkt_drop,
    input  wire [31:0] cnt_hb_sent,
    input  wire [31:0] cnt_iq_blk_sent,
    input  wire [31:0] cnt_iq_drop,

    // Sticky overflow flags exported to packetizer
    output reg         sticky_rf_ovf,
    output reg         sticky_pkt_drop
);
    localparam [31:0] SHELL_ID_VAL = 32'h4252_4631; // "BRF1"

    assign m_axil_wstrb = 4'hF;

    // Suppress unused AXI4-Lite response & reserved command bits cleanly
    /* verilator lint_off UNUSEDSIGNAL */
    wire _unused_ok = &{1'b0, m_axil_bresp, m_axil_rresp, nios_cmd_hold[31:24],
                        nios_cmd_hold[22:16], mb_addr[1:0], mb_wdata[31:20]};
    /* verilator lint_on UNUSEDSIGNAL */

    // =========================================================================
    // 1. Nios II Domain Capture (guarantees cmd/wdata settle 1 cycle before toggle)
    // =========================================================================
    reg [31:0] nios_cmd_hold;
    reg [31:0] nios_wdata_hold;
    reg        nios_prev_tog;
    reg        nios_req_tog;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg        nios_ack_s1;
    reg        nios_ack_s2;
    reg        nios_ack_prev;

    // Signals driven in aclk domain, read back into nios_clk when ack toggles
    reg [31:0] aclk_rdata_hold;
    reg        aclk_ack_tog;

    always @(posedge nios_clk or negedge nios_rst_n) begin
        if (!nios_rst_n) begin
            nios_cmd_hold   <= 32'd0;
            nios_wdata_hold <= 32'd0;
            nios_prev_tog   <= 1'b0;
            nios_req_tog    <= 1'b0;
            nios_ack_s1     <= 1'b0;
            nios_ack_s2     <= 1'b0;
            nios_ack_prev   <= 1'b0;
            xb_gpio_in      <= SHELL_ID_VAL;
        end else begin
            // Detect valid magic + strobe toggle change in Nios domain
            if ((xb_gpio_dir[31:24] == 8'hAD) && (xb_gpio_dir[22] != nios_prev_tog)) begin
                nios_prev_tog   <= xb_gpio_dir[22];
                nios_cmd_hold   <= xb_gpio_dir;
                nios_wdata_hold <= xb_gpio_out;
                nios_req_tog    <= ~nios_req_tog;
            end

            // Synchronize response toggle back from aclk domain
            nios_ack_s1 <= aclk_ack_tog;
            nios_ack_s2 <= nios_ack_s1;
            if (nios_ack_s2 != nios_ack_prev) begin
                nios_ack_prev <= nios_ack_s2;
                xb_gpio_in    <= aclk_rdata_hold;
            end
        end
    end

    // =========================================================================
    // 2. Synchronize Mailbox Request into aclk (128 MHz)
    // =========================================================================
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg aclk_req_s1;
    reg aclk_req_s2;
    reg aclk_req_prev;

    wire aclk_req_edge = (aclk_req_s2 != aclk_req_prev);

    reg        mb_pending;
    reg        mb_is_write;
    reg [7:0]  mb_bank;
    reg [7:0]  mb_addr;
    reg [31:0] mb_wdata;

    // Track last written Core reg 0x00[7:0] or read via AXI4-Lite during soft-reset RMW
    localparam [3:0]
        ST_IDLE       = 4'd0,
        ST_AXIL_WR    = 4'd1,
        ST_AXIL_BWAIT = 4'd2,
        ST_AXIL_RD    = 4'd3,
        ST_AXIL_RWAIT = 4'd4,
        ST_SR_RD      = 4'd5,
        ST_SR_RWAIT   = 4'd6,
        ST_SR_WR      = 4'd7,
        ST_SHELL_RD   = 4'd8;

    reg [3:0]  fsm_state;
    reg        aw_done;
    reg        w_done;
    reg [30:0] sr_ctrl_save;
    reg        sr_wait_bresp;
    reg [31:0] shell_rd_mux_r;

    // Clamp shift helper (0..4)
    function [2:0] clamp_shift4;
        input [3:0] raw;
        begin
            if (raw > 4'd4)
                clamp_shift4 = 3'd4;
            else
                clamp_shift4 = raw[2:0];
        end
    endfunction

    wire [31:0] shell_ctrl_rd = {
        13'd0,
        cfg_iq_tap_mode,
        cfg_pre_dc_en,
        1'b0, cfg_sigmf_lshift,
        1'b0, cfg_rf_lshift,
        cfg_ddc_mix_mode,
        2'b00,
        cfg_hb_enable,
        cfg_ddc_enable,
        cfg_rx_mode
    };

    wire [31:0] shell_status_rd = {
        st_rx_fifo_level,
        st_tx_fifo_level,
        st_rf_fifo_level,
        st_fx3_rx_en,
        st_usb_speed_hs,
        sticky_pkt_drop,
        sticky_rf_ovf,
        st_active_mode,
        st_mode_switching,
        st_pll_locked
    };

    always @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
            aclk_req_s1              <= 1'b0;
            aclk_req_s2              <= 1'b0;
            aclk_req_prev            <= 1'b0;
            mb_pending               <= 1'b0;
            mb_is_write              <= 1'b0;
            mb_bank                  <= 8'd0;
            mb_addr                  <= 8'd0;
            mb_wdata                 <= 32'd0;

            aclk_rdata_hold          <= SHELL_ID_VAL;
            aclk_ack_tog             <= 1'b0;

            fsm_state                <= ST_IDLE;
            aw_done                  <= 1'b0;
            w_done                   <= 1'b0;
            sr_ctrl_save             <= 31'd0;
            sr_wait_bresp            <= 1'b0;
            shell_rd_mux_r           <= SHELL_ID_VAL;
            core_soft_rst_ack        <= 1'b0;

            m_axil_awaddr            <= 8'd0;
            m_axil_awvalid           <= 1'b0;
            m_axil_wdata             <= 32'd0;
            m_axil_wvalid            <= 1'b0;
            m_axil_bready            <= 1'b0;
            m_axil_araddr            <= 8'd0;
            m_axil_arvalid           <= 1'b0;
            m_axil_rready            <= 1'b0;

            // Default Shell CSR configuration (Live RF + 2x HB DDC + Q1.15 <<4 + 2ms flush + 250ms HB)
            cfg_rx_mode              <= 2'd1;         // ADSB_RF_LIVE
            cfg_ddc_enable           <= 1'b1;
            cfg_hb_enable            <= 1'b1;
            cfg_sw_flush_pulse       <= 1'b0;
            cfg_mode_reset_pulse     <= 1'b0;
            cfg_ddc_mix_mode         <= 2'b00;        // 0 Hz
            cfg_rf_lshift            <= 3'd4;         // 12b -> 16b Q1.15
            cfg_sigmf_lshift         <= 3'd0;         // full-scale ci16_le
            cfg_pre_dc_en            <= 1'b0;
            cfg_sigmf_pace_div       <= 16'd16;       // 128 MHz / 16 = 8.000 Msps
            cfg_flush_timeout_cycles <= 24'd256000;   // 2.0 ms @ 128 MHz
            cfg_hb_period_cycles     <= 32'd32000000; // 250 ms @ 128 MHz
            cfg_iq_tap_mode          <= 2'd0;         // TAP_OFF by default
            cfg_iq_snap_trig_pulse   <= 1'b0;

            sticky_rf_ovf            <= 1'b0;
            sticky_pkt_drop          <= 1'b0;
        end else begin
            // Default W1P pulses low
            cfg_sw_flush_pulse     <= 1'b0;
            cfg_mode_reset_pulse   <= 1'b0;
            cfg_iq_snap_trig_pulse <= 1'b0;
            core_soft_rst_ack      <= 1'b0;

            // Sticky overflow latches
            if (ev_rf_ovf_pulse)   sticky_rf_ovf   <= 1'b1;
            if (ev_pkt_drop_pulse) sticky_pkt_drop <= 1'b1;

            // Synchronize incoming toggle from nios_clk
            aclk_req_s1 <= nios_req_tog;
            aclk_req_s2 <= aclk_req_s1;
            if (aclk_req_edge) begin
                aclk_req_prev <= aclk_req_s2;
                mb_pending    <= 1'b1;
                mb_is_write   <= nios_cmd_hold[23];
                mb_bank       <= nios_cmd_hold[15:8];
                mb_addr       <= nios_cmd_hold[7:0];
                mb_wdata      <= nios_wdata_hold;
            end

            case (fsm_state)
                ST_IDLE: begin
                    if (core_soft_rst_req && !sr_wait_bresp) begin
                        // Internal RMW of AdsbRxCore 0x00: read current flags first
                        m_axil_araddr  <= 8'h00;
                        m_axil_arvalid <= 1'b1;
                        m_axil_rready  <= 1'b1;
                        fsm_state      <= ST_SR_RD;
                    end else if (mb_pending) begin
                        mb_pending <= 1'b0;
                        if (mb_bank == 8'h01) begin
                            // Bank 0x01: Local Shell CSRs (1-cycle completion)
                            if (mb_is_write) begin
                                case (mb_addr[7:2])
                                    6'h01: begin // 0x04 SHELL_CTRL
                                        if (mb_wdata[1:0] != cfg_rx_mode) begin
                                            cfg_mode_reset_pulse <= 1'b1;
                                        end
                                        cfg_rx_mode      <= (mb_wdata[1:0] == 2'd3) ? 2'd1 : mb_wdata[1:0];
                                        cfg_ddc_enable   <= mb_wdata[2];
                                        cfg_hb_enable    <= mb_wdata[3];
                                        if (mb_wdata[4]) cfg_sw_flush_pulse   <= 1'b1;
                                        if (mb_wdata[5]) cfg_mode_reset_pulse <= 1'b1;
                                        cfg_ddc_mix_mode <= mb_wdata[7:6];
                                        cfg_rf_lshift    <= clamp_shift4(mb_wdata[11:8]);
                                        cfg_sigmf_lshift <= clamp_shift4(mb_wdata[15:12]);
                                        cfg_pre_dc_en    <= mb_wdata[16];
                                        cfg_iq_tap_mode  <= mb_wdata[18:17];
                                        if (mb_wdata[19]) cfg_iq_snap_trig_pulse <= 1'b1;
                                    end
                                    6'h02: begin // 0x08 SIGMF_PACE
                                        cfg_sigmf_pace_div <= (mb_wdata[15:0] == 16'd0) ? 16'd1 : mb_wdata[15:0];
                                    end
                                    6'h03: begin // 0x0C FLUSH_CFG
                                        cfg_flush_timeout_cycles <= mb_wdata[23:0];
                                    end
                                    6'h04: begin // 0x10 HB_PERIOD
                                        cfg_hb_period_cycles <= mb_wdata;
                                    end
                                    6'h05: begin // 0x14 SHELL_STATUS (W1C on [5:4])
                                        if (mb_wdata[4]) sticky_rf_ovf   <= 1'b0;
                                        if (mb_wdata[5]) sticky_pkt_drop <= 1'b0;
                                    end
                                    default: begin end
                                endcase
                                aclk_rdata_hold <= mb_wdata;
                                aclk_ack_tog    <= ~aclk_ack_tog;
                            end else begin
                                case (mb_addr[7:2])
                                    6'h00:   shell_rd_mux_r <= SHELL_ID_VAL;
                                    6'h01:   shell_rd_mux_r <= shell_ctrl_rd;
                                    6'h02:   shell_rd_mux_r <= {16'd0, cfg_sigmf_pace_div};
                                    6'h03:   shell_rd_mux_r <= {8'd0, cfg_flush_timeout_cycles};
                                    6'h04:   shell_rd_mux_r <= cfg_hb_period_cycles;
                                    6'h05:   shell_rd_mux_r <= shell_status_rd;
                                    6'h06:   shell_rd_mux_r <= cnt_rf_samples;
                                    6'h07:   shell_rd_mux_r <= cnt_sigmf_samples;
                                    6'h08:   shell_rd_mux_r <= cnt_rf_ovf;
                                    6'h09:   shell_rd_mux_r <= cnt_pkt_sent;
                                    6'h0A:   shell_rd_mux_r <= cnt_pkt_drop;
                                    6'h0B:   shell_rd_mux_r <= cnt_hb_sent;
                                    6'h0C:   shell_rd_mux_r <= cnt_iq_blk_sent;
                                    6'h0D:   shell_rd_mux_r <= cnt_iq_drop;
                                    default: shell_rd_mux_r <= 32'd0;
                                endcase
                                fsm_state <= ST_SHELL_RD;
                            end
                        end else if (mb_bank == 8'h00) begin
                            // Bank 0x00: AdsbRxCore AXI4-Lite CSRs
                            if (mb_is_write) begin
                                m_axil_awaddr  <= {mb_addr[7:2], 2'b00};
                                m_axil_awvalid <= 1'b1;
                                m_axil_wdata   <= mb_wdata;
                                m_axil_wvalid  <= 1'b1;
                                m_axil_bready  <= 1'b1;
                                aw_done        <= 1'b0;
                                w_done         <= 1'b0;
                                fsm_state      <= ST_AXIL_WR;
                            end else begin
                                m_axil_araddr  <= {mb_addr[7:2], 2'b00};
                                m_axil_arvalid <= 1'b1;
                                m_axil_rready  <= 1'b1;
                                fsm_state      <= ST_AXIL_RD;
                            end
                        end else begin
                            // Unknown bank: return 0xDEAD_BEEF cleanly
                            aclk_rdata_hold <= 32'hDEAD_BEEF;
                            aclk_ack_tog    <= ~aclk_ack_tog;
                        end
                    end
                end

                ST_AXIL_WR: begin
                    if (m_axil_awvalid && m_axil_awready) begin
                        m_axil_awvalid <= 1'b0;
                        aw_done        <= 1'b1;
                    end
                    if (m_axil_wvalid && m_axil_wready) begin
                        m_axil_wvalid <= 1'b0;
                        w_done        <= 1'b1;
                    end
                    if ((aw_done || (m_axil_awvalid && m_axil_awready)) &&
                        (w_done  || (m_axil_wvalid  && m_axil_wready))) begin
                        fsm_state <= ST_AXIL_BWAIT;
                    end
                end

                ST_AXIL_BWAIT: begin
                    if (m_axil_bvalid && m_axil_bready) begin
                        m_axil_bready <= 1'b0;
                        if (sr_wait_bresp) begin
                            sr_wait_bresp     <= 1'b0;
                            core_soft_rst_ack <= 1'b1;
                        end else begin
                            aclk_rdata_hold <= mb_wdata;
                            aclk_ack_tog    <= ~aclk_ack_tog;
                        end
                        fsm_state <= ST_IDLE;
                    end
                end

                ST_AXIL_RD: begin
                    if (m_axil_arvalid && m_axil_arready) begin
                        m_axil_arvalid <= 1'b0;
                        fsm_state      <= ST_AXIL_RWAIT;
                    end
                end

                ST_AXIL_RWAIT: begin
                    if (m_axil_rvalid && m_axil_rready) begin
                        m_axil_rready   <= 1'b0;
                        aclk_rdata_hold <= m_axil_rdata;
                        aclk_ack_tog    <= ~aclk_ack_tog;
                        fsm_state       <= ST_IDLE;
                    end
                end

                // Internal Core Soft-Reset RMW (preserves 0x00[7:0], pulses bit 31)
                ST_SR_RD: begin
                    if (m_axil_arvalid && m_axil_arready) begin
                        m_axil_arvalid <= 1'b0;
                        fsm_state      <= ST_SR_RWAIT;
                    end
                end

                ST_SR_RWAIT: begin
                    if (m_axil_rvalid && m_axil_rready) begin
                        m_axil_rready  <= 1'b0;
                        sr_ctrl_save   <= m_axil_rdata[30:0];
                        fsm_state      <= ST_SR_WR;
                    end
                end

                ST_SR_WR: begin
                    m_axil_awaddr  <= 8'h00;
                    m_axil_awvalid <= 1'b1;
                    m_axil_wdata   <= {1'b1, sr_ctrl_save[30:0]};
                    m_axil_wvalid  <= 1'b1;
                    m_axil_bready  <= 1'b1;
                    aw_done        <= 1'b0;
                    w_done         <= 1'b0;
                    sr_wait_bresp  <= 1'b1;
                    fsm_state      <= ST_AXIL_WR;
                end

                ST_SHELL_RD: begin
                    aclk_rdata_hold <= shell_rd_mux_r;
                    aclk_ack_tog    <= ~aclk_ack_tog;
                    fsm_state       <= ST_IDLE;
                end

                default: fsm_state <= ST_IDLE;
            endcase
        end
    end
endmodule
