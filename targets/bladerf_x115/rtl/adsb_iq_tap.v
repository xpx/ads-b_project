// Post-DDC 8.000 Msps IQ Tap & Burst Snapshot Buffer (8,192 x 32-bit = 32 M9Ks).
//
// Runs in aclk (128 MHz) domain. Taps iq_pipe_tdata ({Q[15:0], I[15:0]}) and the exact
// 48-bit shell_sample_cnt feeding AdsbRxCore without perturbing AdsbRxCore timing.
//
// Runtime CSR modes (cfg_tap_mode[1:0]):
//   2'd0 (TAP_OFF):        Disabled (zero USB traffic, backward compatible).
//   2'd1 (TAP_CONTINUOUS): Continuous FIFO emitting 507-sample (512-word w/ hdr+CRC) blocks
//                          (32.3 MB/s, lossless on USB 3.0 SS). Capped at 16 * 507 = 8,112
//                          samples so overflow recovery drains all intact complete blocks
//                          before resyncing first_sample_cnt (zero hidden timestamp jumps).
//   2'd2 (TAP_SNAPSHOT):   Continuously records into 8,192-sample ring; on snap_trig_pulse
//                          freezes latest up-to-8,192 contiguous samples (1.024 ms) and
//                          drains them while live decoding continues.
//   2'd3 (TAP_ON_FRAME):   Continuously records into 8,192-sample ring; on frame_trig_pulse
//                          freezes latest up-to-2,048 contiguous samples (256 us, enclosing
//                          the full 120 us ADS-B burst + margin) and drains them lazily.
`timescale 1ns/1ps

module adsb_iq_tap (
    input  wire        aclk,
    input  wire        aresetn,
    input  wire        clear,              // Synchronous clear on mode switch / RX disable

    // Tapped 8.000 Msps IQ stream entering AdsbRxCore
    input  wire [31:0] iq_wdata,
    input  wire [47:0] iq_scnt,
    input  wire        iq_we,

    // Control & trigger inputs (aclk domain)
    input  wire [1:0]  cfg_tap_mode,       // 0=OFF, 1=CONT, 2=SNAPSHOT, 3=ON_FRAME
    input  wire        snap_trig_pulse,    // CSR W1P trigger for TAP_SNAPSHOT
    input  wire        frame_trig_pulse,   // Decoded frame pulse for TAP_ON_FRAME

    // Block handshake -> adsb_frame_packetizer
    output wire        blk_req,
    output wire [47:0] blk_first_scnt,
    output wire [15:0] blk_num_words,
    output wire [1:0]  blk_tap_mode,
    input  wire        blk_ack,            // 1-cycle accept pulse from packetizer

    // Payload word stream -> adsb_frame_packetizer (registered BRAM output)
    output wire [31:0] data_out,
    output wire        data_valid,
    input  wire        data_rd,            // 1-cycle consume pulse from packetizer

    // Telemetry event pulse
    output reg         ev_iq_drop_pulse
);
    localparam [1:0]
        TAP_OFF        = 2'd0,
        TAP_CONTINUOUS = 2'd1,
        TAP_SNAPSHOT   = 2'd2,
        TAP_ON_FRAME   = 2'd3;

    localparam [15:0] BLK_MAX_SAMPLES    = 16'd507;   // 4 hdr + 507 IQ + 1 CRC = 512 words
    localparam [13:0] MAX_CONT_SAMPLES   = 14'd8112;  // 16 * 507 <= 8192 (exact multiple)
    localparam [13:0] RING_DEPTH         = 14'd8192;
    localparam [13:0] ON_FRAME_SAMPLES   = 14'd2048;  // 256 us @ 8.000 Msps

    // =========================================================================
    // 1. Inferred Single-Clock 8,192 x 32-bit M9K Block RAM (32 M9Ks)
    // =========================================================================
    (* ramstyle = "M9K, no_rw_check" *)
    reg [31:0] mem [0:8191];

    reg [12:0] wr_ptr;
    reg [12:0] rd_ptr;
    reg [12:0] bram_rd_addr;
    reg        bram_rd_en;
    reg [31:0] bram_q;
    reg [31:0] data_out_r;

    // Local registered control inputs (breaks long u_csr_mb -> u_iq_tap routing paths)
    reg [1:0]  tap_mode_r;
    reg        snap_trig_r;
    reg        frame_trig_r;

    // Track mode changes to cleanly reset internal pointers
    reg [1:0]  prev_mode;
    wire       mode_changed = (tap_mode_r != prev_mode);
    wire       do_reset     = clear || mode_changed || (tap_mode_r == TAP_OFF);

    // Continuous-mode FIFO state
    reg [13:0] cont_used;
    reg        cont_ovf_drain;
    reg        cont_scnt_valid;

    // Snapshot / On-Frame ring state
    reg [13:0] ring_fill;
    reg        ring_nonempty;
    reg        ring_ge_2048;
    reg [47:0] last_wr_scnt_p1;
    reg        snap_draining;
    reg [13:0] snap_rem;
    reg [1:0]  snap_mode_lat;
    reg        snap_pend_csr;

    // Active block read state
    reg [47:0] rd_scnt;
    reg        blk_active;
    reg [15:0] blk_words_rem;
    reg [15:0] blk_words_lat;
    reg        fetch_d1;
    reg        fetch_d2;
    reg        data_valid_r;

    // Snapshot / On-Frame freeze trigger qualification
    wire want_snap_trig  = (tap_mode_r == TAP_SNAPSHOT) &&
                           (snap_trig_r || snap_pend_csr) &&
                           !snap_draining && !blk_active && ring_nonempty;
    wire want_frame_trig = (tap_mode_r == TAP_ON_FRAME) &&
                           frame_trig_r &&
                           !snap_draining && !blk_active && ring_nonempty;
    wire [13:0] frame_cap_len = ring_ge_2048 ? ON_FRAME_SAMPLES : ring_fill;
    wire [13:0] snap_cap_len  = want_snap_trig ? ring_fill : frame_cap_len;

    // Determine if current cycle writes to RAM
    wire cont_can_write = (tap_mode_r == TAP_CONTINUOUS) && iq_we &&
                          !cont_ovf_drain && (cont_used < MAX_CONT_SAMPLES);
    wire cont_overflow  = (tap_mode_r == TAP_CONTINUOUS) && iq_we &&
                          (cont_ovf_drain || (cont_used >= MAX_CONT_SAMPLES));
    wire ring_can_write = ((tap_mode_r == TAP_SNAPSHOT) || (tap_mode_r == TAP_ON_FRAME)) &&
                          iq_we && !snap_draining && !want_snap_trig && !want_frame_trig;
    wire mem_we         = !do_reset && (cont_can_write || ring_can_write);

    // Block readiness for packetizer
    wire cont_blk_ready = (tap_mode_r == TAP_CONTINUOUS) && (cont_used >= {2'd0, BLK_MAX_SAMPLES[11:0]});
    wire snap_blk_ready = ((tap_mode_r == TAP_SNAPSHOT) || (tap_mode_r == TAP_ON_FRAME)) &&
                          snap_draining && (snap_rem != 14'd0);
    wire [15:0] snap_next_len = (snap_rem >= {2'd0, BLK_MAX_SAMPLES[11:0]})
                                ? BLK_MAX_SAMPLES
                                : {2'd0, snap_rem};

    assign blk_req        = !do_reset && !blk_active && (cont_blk_ready || snap_blk_ready);
    assign blk_first_scnt = rd_scnt;
    assign blk_num_words  = (tap_mode_r == TAP_CONTINUOUS) ? BLK_MAX_SAMPLES : snap_next_len;
    assign blk_tap_mode   = (tap_mode_r == TAP_CONTINUOUS) ? TAP_CONTINUOUS : snap_mode_lat;

    assign data_out   = data_out_r;
    assign data_valid = data_valid_r;

    // Synchronous BRAM write + read (separate always block for clean Quartus M9K inference)
    always @(posedge aclk) begin
        if (mem_we) begin
            mem[wr_ptr] <= iq_wdata;
        end
        if (bram_rd_en) begin
            bram_q <= mem[bram_rd_addr];
        end
    end

    // Main control FSM (aclk domain)
    always @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
            tap_mode_r       <= TAP_OFF;
            snap_trig_r      <= 1'b0;
            frame_trig_r     <= 1'b0;
            prev_mode        <= TAP_OFF;
            wr_ptr           <= 13'd0;
            rd_ptr           <= 13'd0;
            bram_rd_addr     <= 13'd0;
            bram_rd_en       <= 1'b0;
            cont_used        <= 14'd0;
            cont_ovf_drain   <= 1'b0;
            cont_scnt_valid  <= 1'b0;
            ring_fill        <= 14'd0;
            ring_nonempty    <= 1'b0;
            ring_ge_2048     <= 1'b0;
            last_wr_scnt_p1  <= 48'd0;
            snap_draining    <= 1'b0;
            snap_rem         <= 14'd0;
            snap_mode_lat    <= TAP_OFF;
            snap_pend_csr    <= 1'b0;
            rd_scnt          <= 48'd0;
            blk_active       <= 1'b0;
            blk_words_rem    <= 16'd0;
            blk_words_lat    <= 16'd0;
            fetch_d1         <= 1'b0;
            fetch_d2         <= 1'b0;
            data_out_r       <= 32'd0;
            data_valid_r     <= 1'b0;
            ev_iq_drop_pulse <= 1'b0;
        end else begin
            tap_mode_r       <= cfg_tap_mode;
            snap_trig_r      <= snap_trig_pulse;
            frame_trig_r     <= frame_trig_pulse;
            prev_mode        <= tap_mode_r;
            bram_rd_en       <= 1'b0;
            ev_iq_drop_pulse <= 1'b0;

            if (do_reset) begin
                wr_ptr          <= 13'd0;
                rd_ptr          <= 13'd0;
                bram_rd_addr    <= 13'd0;
                cont_used       <= 14'd0;
                cont_ovf_drain  <= 1'b0;
                cont_scnt_valid <= 1'b0;
                ring_fill       <= 14'd0;
                ring_nonempty   <= 1'b0;
                ring_ge_2048    <= 1'b0;
                last_wr_scnt_p1 <= 48'd0;
                snap_draining   <= 1'b0;
                snap_rem        <= 14'd0;
                snap_mode_lat   <= TAP_OFF;
                snap_pend_csr   <= 1'b0;
                rd_scnt         <= 48'd0;
                blk_active      <= 1'b0;
                blk_words_rem   <= 16'd0;
                blk_words_lat   <= 16'd0;
                fetch_d1        <= 1'b0;
                fetch_d2        <= 1'b0;
                data_valid_r    <= 1'b0;
            end else begin
                // Latch CSR snapshot trigger if ring currently has 0 samples
                if ((tap_mode_r == TAP_SNAPSHOT) && snap_trig_r && !snap_draining) begin
                    snap_pend_csr <= 1'b1;
                end

                // -------------------------------------------------------------
                // Write-side pointer & occupancy tracking
                // -------------------------------------------------------------
                if (tap_mode_r == TAP_CONTINUOUS) begin
                    if (cont_can_write) begin
                        wr_ptr <= wr_ptr + 13'd1;
                        if (!cont_scnt_valid) begin
                            rd_scnt         <= iq_scnt;
                            cont_scnt_valid <= 1'b1;
                        end
                    end
                    if (cont_overflow) begin
                        cont_ovf_drain   <= 1'b1;
                        ev_iq_drop_pulse <= 1'b1;
                    end

                    // Exact occupancy accounting (handles simultaneous write + read)
                    case ({cont_can_write, (blk_active && data_rd && data_valid_r)})
                        2'b10:   cont_used <= cont_used + 14'd1;
                        2'b01:   cont_used <= cont_used - 14'd1;
                        default: cont_used <= cont_used;
                    endcase

                    // Once overflow drain empties all complete blocks, resync timestamp cleanly
                    if (cont_ovf_drain && !blk_active && (cont_used == 14'd0)) begin
                        cont_ovf_drain  <= 1'b0;
                        cont_scnt_valid <= 1'b0;
                        wr_ptr          <= 13'd0;
                        rd_ptr          <= 13'd0;
                    end
                end else begin
                    // TAP_SNAPSHOT / TAP_ON_FRAME circular ring write
                    if (ring_can_write) begin
                        wr_ptr          <= wr_ptr + 13'd1;
                        last_wr_scnt_p1 <= iq_scnt + 48'd1;
                        ring_nonempty   <= 1'b1;
                        if (ring_fill == (ON_FRAME_SAMPLES - 14'd1)) begin
                            ring_ge_2048 <= 1'b1;
                        end
                        if (ring_fill < RING_DEPTH) begin
                            ring_fill <= ring_fill + 14'd1;
                        end
                    end

                    // Freeze ring on CSR snapshot trigger or decoded-frame trigger
                    if (want_snap_trig || want_frame_trig) begin
                        snap_pend_csr <= 1'b0;
                        snap_draining <= 1'b1;
                        snap_rem      <= snap_cap_len;
                        snap_mode_lat <= tap_mode_r;
                        rd_ptr        <= wr_ptr - snap_cap_len[12:0];
                        rd_scnt       <= last_wr_scnt_p1 - {34'd0, snap_cap_len};
                    end
                end

                // -------------------------------------------------------------
                // Read-side 2-stage registered BRAM prefetch (isolates M9K Tco from CRC-32)
                // -------------------------------------------------------------
                if (fetch_d1) begin
                    fetch_d1 <= 1'b0;
                    fetch_d2 <= 1'b1;
                end
                if (fetch_d2) begin
                    fetch_d2     <= 1'b0;
                    data_out_r   <= bram_q;
                    data_valid_r <= 1'b1;
                end

                if (!blk_active) begin
                    data_valid_r <= 1'b0;
                    if (blk_req && blk_ack) begin
                        blk_active    <= 1'b1;
                        blk_words_rem <= blk_num_words;
                        blk_words_lat <= blk_num_words;
                        bram_rd_addr  <= rd_ptr;
                        bram_rd_en    <= 1'b1;
                        rd_ptr        <= rd_ptr + 13'd1;
                        fetch_d1      <= 1'b1;
                    end
                end else if (data_rd && data_valid_r) begin
                    data_valid_r <= 1'b0;
                    if (blk_words_rem > 16'd1) begin
                        blk_words_rem <= blk_words_rem - 16'd1;
                        bram_rd_addr  <= rd_ptr;
                        bram_rd_en    <= 1'b1;
                        rd_ptr        <= rd_ptr + 13'd1;
                        fetch_d1      <= 1'b1;
                    end else begin
                        // Final word of active block consumed
                        blk_active    <= 1'b0;
                        blk_words_rem <= 16'd0;
                        rd_scnt       <= rd_scnt + {32'd0, blk_words_lat};
                        if (tap_mode_r == TAP_CONTINUOUS) begin
                            // Check if overflow drain just completed on this final read
                            if (cont_ovf_drain && (cont_used == 14'd1)) begin
                                cont_ovf_drain  <= 1'b0;
                                cont_scnt_valid <= 1'b0;
                                wr_ptr          <= 13'd0;
                                rd_ptr          <= 13'd0;
                            end
                        end else if (snap_draining) begin
                            if (snap_rem <= blk_words_lat[13:0]) begin
                                snap_rem      <= 14'd0;
                                snap_draining <= 1'b0;
                                ring_fill     <= 14'd0;
                                ring_nonempty <= 1'b0;
                                ring_ge_2048  <= 1'b0;
                            end else begin
                                snap_rem <= snap_rem - blk_words_lat[13:0];
                            end
                        end
                    end
                end
            end
        end
    end
endmodule
