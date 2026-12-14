// ADS-B Decoded Frame Packetizer, IEEE 802.3 CRC-32, Periodic Heartbeat, & FX3 DMA Flusher.
//
// Runs in aclk (128 MHz) domain.
// Wraps each 8-beat (256-bit) AdsbRxCore m_axis_frame into a self-synchronizing 16-word (64-byte)
// record with 0x41445342 ("ADSB") magic and IEEE 802.3 CRC-32 over Words 0..14 (little-endian).
//
// Idle DMA Block Flusher:
//   Nuand's stock fx3_gpif transfers 2048 x 32-bit words (USB 3.0 SS) or 1024 x 32-bit words
//   (USB 2.0 HS). Whenever dma_word_idx != 0 and no new record starts within flush_timeout_cycles
//   (default 2 ms), this module pads the remainder of the active DMA block with 32'h0000_0000
//   so FX3 commits the USB transfer immediately.
`timescale 1ns/1ps

module adsb_frame_packetizer (
    input  wire        aclk,
    input  wire        aresetn,

    // Input from AdsbRxCore.m_axis_frame (8 x 32-bit beats with tlast)
    input  wire [31:0] s_axis_tdata,
    input  wire        s_axis_tvalid,
    output wire        s_axis_tready,
    input  wire        s_axis_tlast,

    // Output stream -> u_fifo_rx (aclk -> fx3_pclk)
    output wire [31:0] m_axis_tdata,
    output wire        m_axis_tvalid,
    input  wire        m_axis_tready,

    // Control & status inputs (aclk domain)
    input  wire        enable_pkt,         // 1 in ADSB_RF_LIVE / ADSB_SIGMF_REPLAY, 0 in RAW_IQ
    input  wire        fx3_rx_en,          // Synchronized pclk_rx_enable
    input  wire        usb_speed_hs,       // 0 = USB 3.0 SS (2048w), 1 = USB 2.0 HS (1024w)
    input  wire        hb_enable,
    input  wire [31:0] hb_period_cycles,
    input  wire [23:0] flush_timeout_cycles,
    input  wire        sw_flush_pulse,
    input  wire        drain_flush_req,    // Mode-switch FSM requests immediate DMA block finish
    output wire        drain_flush_done,

    // Telemetry inputs
    input  wire [1:0]  active_mode,
    input  wire        ddc_enable,
    input  wire        pll_locked,
    input  wire        sticky_rf_ovf,
    input  wire        sticky_pkt_drop,
    input  wire [47:0] shell_sample_cnt,
    input  wire [31:0] rf_ovf_cnt,
    input  wire [31:0] pkt_drop_cnt_in,

    // Event pulses
    output reg         ev_pkt_sent_pulse,
    output reg         ev_pkt_drop_pulse,
    output reg         ev_hb_sent_pulse,

    // Optional post-DDC IQ tap block input (aclk domain)
    input  wire        iq_blk_req,
    input  wire [47:0] iq_blk_first_scnt,
    input  wire [15:0] iq_blk_num_words,
    input  wire [1:0]  iq_blk_tap_mode,
    output wire        iq_blk_ack,
    input  wire [31:0] iq_data_in,
    input  wire        iq_data_valid,
    output wire        iq_data_rd,
    output reg         ev_iq_blk_sent_pulse
);
    localparam [31:0] ADSB_MAGIC   = 32'h4144_5342; // "ADSB"
    localparam [7:0]  REC_DATA     = 8'h01;
    localparam [7:0]  REC_HB       = 8'h02;
    localparam [7:0]  REC_IQ_BLOCK = 8'h03;

    // IEEE 802.3 CRC-32 (reflected polynomial 0xEDB88320) over 32-bit little-endian word
    function [31:0] crc32_step_word;
        input [31:0] crc_in;
        input [31:0] word_in;
        integer i;
        reg [31:0] c;
        begin
            c = crc_in;
            for (i = 0; i < 32; i = i + 1) begin
                if ((c[0] ^ word_in[i]) == 1'b1)
                    c = (c >> 1) ^ 32'hEDB88320;
                else
                    c = (c >> 1);
            end
            crc32_step_word = c;
        end
    endfunction

    // =========================================================================
    // 1. Capture 8-beat AdsbRxCore Frame Buffer
    // =========================================================================
    reg [31:0] beat_buf [0:7];
    reg [2:0]  beat_idx;
    reg        frame_full;

    // Ready to accept next AdsbRxCore beat while buffer not full
    assign s_axis_tready = !frame_full;

    // =========================================================================
    // 2. Packet Emission, Heartbeat, and Idle DMA Block Flusher FSM
    //    Pipelined emit_word_r isolates the 16:1 record mux from the 32-bit CRC-32 XOR tree
    //    so both stages close >150 MHz on Cyclone IV E -8.
    // =========================================================================
    localparam [2:0]
        ST_IDLE    = 3'd0,
        ST_PRELOAD = 3'd1,
        ST_EMIT    = 3'd2,
        ST_FLUSH   = 3'd3,
        ST_IQ_HDR  = 3'd4,
        ST_IQ_DATA = 3'd5,
        ST_IQ_CRC  = 3'd6;

    reg [2:0]  state;
    reg [3:0]  word_idx;
    reg        emit_is_hb;
    reg [15:0] rec_seq;
    reg [31:0] crc_reg;
    reg [31:0] emit_word_r;
    reg [47:0] snap_iq_scnt;
    reg [15:0] snap_iq_nwords;
    reg [1:0]  snap_iq_mode;
    reg [15:0] iq_words_left;

    // Latched snapshot for the record currently being emitted
    reg [31:0] snap_beats [0:7];
    reg [47:0] snap_sample_cnt;
    reg [31:0] snap_rf_ovf;
    reg [31:0] snap_pkt_drop;
    reg [15:0] snap_seq;
    reg [3:0]  snap_flags;
    reg [1:0]  snap_mode;
    reg        snap_ddc_en;
    reg        snap_pll_lock;

    // DMA block position (modulo 2048 for USB 3.0 SS, modulo 1024 for USB 2.0 HS)
    reg [10:0] dma_word_idx;
    wire [10:0] dma_word_mask = usb_speed_hs ? 11'h3FF : 11'h7FF;
    wire        dma_non_zero  = ((dma_word_idx & dma_word_mask) != 11'd0);

    // Idle flush & heartbeat timers
    reg [23:0] idle_cnt;
    reg [31:0] hb_cnt;
    reg        hb_due;
    reg        sw_flush_pend;

    assign drain_flush_done = (state == ST_IDLE) && (!dma_non_zero || !fx3_rx_en);

    // Select word for next preload index (registered into emit_word_r before CRC-32 & output)
    function [31:0] select_record_word;
        input [3:0]  idx;
        input        is_hb;
        input [1:0]  mode_i;
        input [3:0]  flags_i;
        input [15:0] seq_i;
        input [31:0] b0, b1, b2, b3, b4, b5, b6, b7;
        input [47:0] scnt_i;
        input [31:0] rf_ovf_i;
        input [31:0] pkt_drop_i;
        input        ddc_en_i;
        input        pll_ok_i;
        begin
            case (idx)
                4'd0:  select_record_word = ADSB_MAGIC;
                4'd1:  select_record_word = {is_hb ? REC_HB : REC_DATA, 2'b00, mode_i, flags_i, seq_i};
                4'd2:  select_record_word = is_hb ? 32'd0 : b0;
                4'd3:  select_record_word = is_hb ? 32'd0 : b1;
                4'd4:  select_record_word = is_hb ? 32'd0 : b2;
                4'd5:  select_record_word = is_hb ? 32'd0 : b3;
                4'd6:  select_record_word = is_hb ? 32'd0 : b4;
                4'd7:  select_record_word = is_hb ? 32'd0 : b5;
                4'd8:  select_record_word = is_hb ? 32'd0 : b6;
                4'd9:  select_record_word = is_hb ? 32'd0 : b7;
                4'd10: select_record_word = scnt_i[31:0];
                4'd11: select_record_word = {rf_ovf_i[7:0], pkt_drop_i[7:0], ddc_en_i, pll_ok_i, mode_i, 12'd0};
                4'd12: select_record_word = is_hb ? {16'd0, scnt_i[47:32]} : 32'd0;
                4'd13: select_record_word = is_hb ? rf_ovf_i   : 32'd0;
                4'd14: select_record_word = is_hb ? pkt_drop_i : 32'd0;
                default: select_record_word = 32'd0;
            endcase
        end
    endfunction

    wire [3:0] next_word_idx = word_idx + 4'd1;
    wire [31:0] next_rec_word = select_record_word(
        next_word_idx, emit_is_hb, snap_mode, snap_flags, snap_seq,
        snap_beats[0], snap_beats[1], snap_beats[2], snap_beats[3],
        snap_beats[4], snap_beats[5], snap_beats[6], snap_beats[7],
        snap_sample_cnt, snap_rf_ovf, snap_pkt_drop, snap_ddc_en, snap_pll_lock
    );

    wire state_valid = (state == ST_EMIT) ||
                       (state == ST_FLUSH) ||
                       (state == ST_IQ_HDR) ||
                       ((state == ST_IQ_DATA) && iq_data_valid) ||
                       (state == ST_IQ_CRC);

    assign m_axis_tvalid = enable_pkt && fx3_rx_en && state_valid;
    assign m_axis_tdata  = (state == ST_EMIT)    ? ((word_idx == 4'd15) ? ~crc_reg : emit_word_r) :
                           (state == ST_IQ_HDR)  ? emit_word_r :
                           (state == ST_IQ_DATA) ? iq_data_in :
                           (state == ST_IQ_CRC)  ? ~crc_reg :
                                                   32'h0000_0000;

    wire out_fire = m_axis_tvalid && m_axis_tready;

    assign iq_blk_ack = enable_pkt && fx3_rx_en && (state == ST_IDLE) &&
                        !frame_full && !hb_due && !drain_flush_req && iq_blk_req;
    assign iq_data_rd = out_fire && (state == ST_IQ_DATA);

    integer j;

    always @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
            beat_idx          <= 3'd0;
            frame_full        <= 1'b0;
            for (j = 0; j < 8; j = j + 1) begin
                beat_buf[j]   <= 32'd0;
                snap_beats[j] <= 32'd0;
            end
            state             <= ST_IDLE;
            word_idx          <= 4'd0;
            emit_is_hb        <= 1'b0;
            rec_seq           <= 16'd0;
            crc_reg           <= 32'hFFFF_FFFF;
            emit_word_r          <= ADSB_MAGIC;
            snap_iq_scnt         <= 48'd0;
            snap_iq_nwords       <= 16'd0;
            snap_iq_mode         <= 2'd0;
            iq_words_left        <= 16'd0;
            snap_sample_cnt      <= 48'd0;
            snap_rf_ovf          <= 32'd0;
            snap_pkt_drop        <= 32'd0;
            snap_seq             <= 16'd0;
            snap_flags           <= 4'd0;
            snap_mode            <= 2'd0;
            snap_ddc_en          <= 1'b0;
            snap_pll_lock        <= 1'b0;
            dma_word_idx         <= 11'd0;
            idle_cnt             <= 24'd0;
            hb_cnt               <= 32'd0;
            hb_due               <= 1'b0;
            sw_flush_pend        <= 1'b0;
            ev_pkt_sent_pulse    <= 1'b0;
            ev_pkt_drop_pulse    <= 1'b0;
            ev_hb_sent_pulse     <= 1'b0;
            ev_iq_blk_sent_pulse <= 1'b0;
        end else begin
            ev_pkt_sent_pulse    <= 1'b0;
            ev_pkt_drop_pulse    <= 1'b0;
            ev_hb_sent_pulse     <= 1'b0;
            ev_iq_blk_sent_pulse <= 1'b0;

            if (sw_flush_pulse) begin
                sw_flush_pend <= 1'b1;
            end

            // Capture incoming 8-beat frames from AdsbRxCore
            if (s_axis_tvalid && s_axis_tready) begin
                beat_buf[beat_idx] <= s_axis_tdata;
                if (s_axis_tlast || beat_idx == 3'd7) begin
                    beat_idx <= 3'd0;
                    if (enable_pkt && fx3_rx_en) begin
                        frame_full <= 1'b1;
                    end else if (enable_pkt && !fx3_rx_en) begin
                        // Host RX stream is disabled; drop cleanly and count it
                        ev_pkt_drop_pulse <= 1'b1;
                    end
                end else begin
                    beat_idx <= beat_idx + 3'd1;
                end
            end

            // Reset DMA block alignment & timers cleanly when host disables RX or in RAW mode
            if (!enable_pkt || !fx3_rx_en) begin
                state         <= ST_IDLE;
                dma_word_idx  <= 11'd0;
                idle_cnt      <= 24'd0;
                hb_cnt        <= 32'd0;
                hb_due        <= 1'b0;
                sw_flush_pend <= 1'b0;
                if (frame_full) begin
                    frame_full        <= 1'b0;
                    ev_pkt_drop_pulse <= 1'b1;
                end
            end else begin
                // Periodic heartbeat timer
                if (hb_enable && (hb_period_cycles != 32'd0)) begin
                    if (hb_cnt >= (hb_period_cycles - 32'd1)) begin
                        hb_cnt <= 32'd0;
                        hb_due <= 1'b1;
                    end else begin
                        hb_cnt <= hb_cnt + 32'd1;
                    end
                end else begin
                    hb_cnt <= 32'd0;
                    hb_due <= 1'b0;
                end

                // Track DMA word offset within FX3 block
                if (out_fire) begin
                    dma_word_idx <= (dma_word_idx + 11'd1) & dma_word_mask;
                end

                case (state)
                    ST_IDLE: begin
                        if (frame_full && !drain_flush_req) begin
                            // Snapshot ADS-B frame and preload Word 0
                            frame_full <= 1'b0;
                            for (j = 0; j < 8; j = j + 1) begin
                                snap_beats[j] <= beat_buf[j];
                            end
                            snap_sample_cnt <= shell_sample_cnt;
                            snap_rf_ovf     <= rf_ovf_cnt;
                            snap_pkt_drop   <= pkt_drop_cnt_in;
                            snap_seq        <= rec_seq;
                            snap_flags      <= {sticky_pkt_drop, sticky_rf_ovf, ddc_enable, pll_locked};
                            snap_mode       <= active_mode;
                            snap_ddc_en     <= ddc_enable;
                            snap_pll_lock   <= pll_locked;
                            rec_seq         <= rec_seq + 16'd1;
                            emit_is_hb      <= 1'b0;
                            word_idx        <= 4'd0;
                            crc_reg         <= 32'hFFFF_FFFF;
                            emit_word_r     <= ADSB_MAGIC;
                            idle_cnt        <= 24'd0;
                            state           <= ST_PRELOAD;
                        end else if (hb_due && !drain_flush_req) begin
                            // Snapshot heartbeat record and preload Word 0
                            hb_due          <= 1'b0;
                            snap_sample_cnt <= shell_sample_cnt;
                            snap_rf_ovf     <= rf_ovf_cnt;
                            snap_pkt_drop   <= pkt_drop_cnt_in;
                            snap_seq        <= rec_seq;
                            snap_flags      <= {sticky_pkt_drop, sticky_rf_ovf, ddc_enable, pll_locked};
                            snap_mode       <= active_mode;
                            snap_ddc_en     <= ddc_enable;
                            snap_pll_lock   <= pll_locked;
                            rec_seq         <= rec_seq + 16'd1;
                            emit_is_hb      <= 1'b1;
                            word_idx        <= 4'd0;
                            crc_reg         <= 32'hFFFF_FFFF;
                            emit_word_r     <= ADSB_MAGIC;
                            idle_cnt        <= 24'd0;
                            state           <= ST_PRELOAD;
                        end else if (iq_blk_req && !drain_flush_req) begin
                            // Snapshot IQ block header (4 header words + N IQ words + 1 CRC-32)
                            snap_iq_scnt   <= iq_blk_first_scnt;
                            snap_iq_nwords <= iq_blk_num_words;
                            snap_iq_mode   <= iq_blk_tap_mode;
                            snap_seq       <= rec_seq;
                            snap_flags     <= {sticky_pkt_drop, sticky_rf_ovf, ddc_enable, pll_locked};
                            snap_mode      <= active_mode;
                            rec_seq        <= rec_seq + 16'd1;
                            word_idx       <= 4'd0;
                            crc_reg        <= 32'hFFFF_FFFF;
                            emit_word_r    <= ADSB_MAGIC;
                            idle_cnt       <= 24'd0;
                            state          <= ST_IQ_HDR;
                        end else if (dma_non_zero) begin
                            if (drain_flush_req || sw_flush_pend ||
                                (flush_timeout_cycles == 24'd0) ||
                                (idle_cnt >= (flush_timeout_cycles - 24'd1))) begin
                                sw_flush_pend <= 1'b0;
                                idle_cnt      <= 24'd0;
                                state         <= ST_FLUSH;
                            end else begin
                                idle_cnt <= idle_cnt + 24'd1;
                            end
                        end else begin
                            idle_cnt      <= 24'd0;
                            sw_flush_pend <= 1'b0;
                        end
                    end

                    ST_PRELOAD: begin
                        // One cycle settle after snapshot before ST_EMIT begins with emit_word_r = Word 0
                        state <= ST_EMIT;
                    end

                    ST_EMIT: begin
                        if (out_fire) begin
                            if (word_idx < 4'd15) begin
                                crc_reg     <= crc32_step_word(crc_reg, emit_word_r);
                                emit_word_r <= next_rec_word;
                                word_idx    <= next_word_idx;
                            end else begin
                                // Word 15 (CRC-32) accepted
                                word_idx <= 4'd0;
                                if (emit_is_hb)
                                    ev_hb_sent_pulse  <= 1'b1;
                                else
                                    ev_pkt_sent_pulse <= 1'b1;
                                state <= ST_IDLE;
                            end
                        end
                    end

                    ST_FLUSH: begin
                        if (out_fire) begin
                            if (((dma_word_idx + 11'd1) & dma_word_mask) == 11'd0) begin
                                state <= ST_IDLE;
                            end
                        end
                    end

                    ST_IQ_HDR: begin
                        if (out_fire) begin
                            crc_reg <= crc32_step_word(crc_reg, emit_word_r);
                            case (word_idx)
                                4'd0: begin
                                    emit_word_r <= {REC_IQ_BLOCK, snap_iq_mode, snap_mode, snap_flags, snap_seq};
                                    word_idx    <= 4'd1;
                                end
                                4'd1: begin
                                    emit_word_r <= snap_iq_scnt[31:0];
                                    word_idx    <= 4'd2;
                                end
                                4'd2: begin
                                    emit_word_r <= {snap_iq_nwords, snap_iq_scnt[47:32]};
                                    word_idx    <= 4'd3;
                                end
                                default: begin
                                    iq_words_left <= snap_iq_nwords;
                                    word_idx      <= 4'd0;
                                    state         <= (snap_iq_nwords != 16'd0) ? ST_IQ_DATA : ST_IQ_CRC;
                                end
                            endcase
                        end
                    end

                    ST_IQ_DATA: begin
                        if (out_fire) begin
                            crc_reg <= crc32_step_word(crc_reg, iq_data_in);
                            if (iq_words_left > 16'd1) begin
                                iq_words_left <= iq_words_left - 16'd1;
                            end else begin
                                iq_words_left <= 16'd0;
                                state         <= ST_IQ_CRC;
                            end
                        end
                    end

                    ST_IQ_CRC: begin
                        if (out_fire) begin
                            ev_iq_blk_sent_pulse <= 1'b1;
                            state                <= ST_IDLE;
                        end
                    end

                    default: state <= ST_IDLE;
                endcase
            end
        end
    end
endmodule
