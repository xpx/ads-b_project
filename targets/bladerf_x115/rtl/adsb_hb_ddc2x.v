// LMS6002D RF Ingress Conditioning & Zero-DSP 2x Half-Band DDC (16 Msps -> 8 Msps).
//
// Runs in lms_rx_clk domain (32 MHz for 16 Msps or 16 MHz for 8 Msps).
// Features:
//  - Mode 0 (raw_mode=1): Bypass all processing, emit raw sign-extended 12-bit SC16_Q11.
//  - Optional gated 1-pole pre-mix DC blocker (pre_dc_en=1) removing LMS6002D static DC
//    before +/-fs/4 mixing so DC never aliases to the +/-4 MHz half-band Nyquist edge.
//  - Runtime-selectable zero-DSP complex rotator (ddc_mix_mode):
//      2'b00: 0 Hz pass-through
//      2'b01: +fs/4 ([1, +j, -1, -j]) -> shifts -4.0 MHz (LO=1094 MHz) to 0 Hz
//      2'b10: -fs/4 ([1, -j, -1, +j]) -> shifts +4.0 MHz (LO=1086 MHz) to 0 Hz
//  - 15-tap symmetric half-band FIR 2x decimator (zero DSPs, CSD shift-adds):
//      h = [-11, 0, 52, 0, -162, 0, 633, 1024, 633, 0, -162, 0, 52, 0, -11] / 2048
//    (>55 dB stopband rejection, exact unit DC gain, symmetric saturation).
//  - Runtime bypass (ddc_enable=0) for direct 8 Msps mode.
//  - Configurable 12-bit -> 16-bit alignment (rf_lshift = 0..4, default 4 = Q1.15).
`timescale 1ns/1ps

module adsb_hb_ddc2x (
    input  wire        clk,
    input  wire        rst_n,

    // Raw 12-bit signed LMS6002D I/Q input
    input  wire [11:0] in_i,
    input  wire [11:0] in_q,
    input  wire        in_valid,

    // Synchronized control inputs (lms_rx_clk domain)
    input  wire        raw_mode,
    input  wire        ddc_enable,
    input  wire [1:0]  ddc_mix_mode,
    input  wire        pre_dc_en,
    input  wire [2:0]  rf_lshift,

    // 16-bit signed I/Q output (Q1.15 in ADS-B modes, sign-extended Q11 in raw_mode)
    output reg  [15:0] out_i,
    output reg  [15:0] out_q,
    output reg         out_valid
);
    // Symmetric signed 16-bit saturation [-32767, +32767]
    function [15:0] sat_s16_sym;
        input signed [20:0] val;
        begin
            if (val > 21'sd32767)
                sat_s16_sym = 16'h7FFF;
            else if (val < -21'sd32767)
                sat_s16_sym = 16'h8001;
            else
                sat_s16_sym = val[15:0];
        end
    endfunction

    // Symmetric signed 13-bit saturation [-2047, +2047] (keeps 12-bit dynamic range + safe negation)
    function signed [12:0] sat_s13_12b;
        input signed [14:0] val;
        begin
            if (val > 15'sd2047)
                sat_s13_12b = 13'sd2047;
            else if (val < -15'sd2047)
                sat_s13_12b = -13'sd2047;
            else
                sat_s13_12b = val[12:0];
        end
    endfunction

    // Left shift signed 16-bit value by rf_lshift (0..4) with symmetric saturation
    function [15:0] apply_lshift_sat;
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
            apply_lshift_sat = sat_s16_sym(shifted);
        end
    endfunction

    // =========================================================================
    // Stage 0: Optional Gated 1-Pole Pre-Mix DC Blocker (12-bit input, Q12.12 acc)
    // =========================================================================
    wire signed [12:0] in_i_s13 = {in_i[11], in_i};
    wire signed [12:0] in_q_s13 = {in_q[11], in_q};

    // 25-bit signed integrator: integer part in [23:12] (12-bit), frac in [11:0]
    reg signed [24:0] dc_acc_i;
    reg signed [24:0] dc_acc_q;

    wire signed [12:0] dc_est_i = dc_acc_i[24:12];
    wire signed [12:0] dc_est_q = dc_acc_q[24:12];

    wire signed [14:0] dc_sub_i = {{2{in_i_s13[12]}}, in_i_s13} - {{2{dc_est_i[12]}}, dc_est_i};
    wire signed [14:0] dc_sub_q = {{2{in_q_s13[12]}}, in_q_s13} - {{2{dc_est_q[12]}}, dc_est_q};

    wire [14:0] abs_sub_i = dc_sub_i[14] ? (~dc_sub_i + 15'd1) : dc_sub_i;
    wire [14:0] abs_sub_q = dc_sub_q[14] ? (~dc_sub_q + 15'd1) : dc_sub_q;
    wire [15:0] l1_mag    = {1'b0, abs_sub_i} + {1'b0, abs_sub_q};
    // Gate DC tracker on quiet noise samples (|I|+|Q| < 256 in 12-bit ADC LSBs)
    wire        dc_gate_ok = (l1_mag < 16'd256);

    reg signed [12:0] s0_i;
    reg signed [12:0] s0_q;
    reg               s0_valid;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dc_acc_i <= 25'sd0;
            dc_acc_q <= 25'sd0;
            s0_i     <= 13'sd0;
            s0_q     <= 13'sd0;
            s0_valid <= 1'b0;
        end else begin
            s0_valid <= in_valid;
            if (in_valid) begin
                if (pre_dc_en && !raw_mode) begin
                    s0_i <= sat_s13_12b(dc_sub_i);
                    s0_q <= sat_s13_12b(dc_sub_q);
                    if (dc_gate_ok) begin
                        dc_acc_i <= dc_acc_i + {{10{dc_sub_i[14]}}, dc_sub_i};
                        dc_acc_q <= dc_acc_q + {{10{dc_sub_q[14]}}, dc_sub_q};
                    end
                end else begin
                    s0_i <= in_i_s13;
                    s0_q <= in_q_s13;
                    if (raw_mode) begin
                        dc_acc_i <= 25'sd0;
                        dc_acc_q <= 25'sd0;
                    end
                end
            end
        end
    end

    // =========================================================================
    // Stage 1: Zero-DSP Complex Rotator (0 / +fs/4 / -fs/4)
    // =========================================================================
    reg  [1:0]        mix_phase;
    reg signed [12:0] s1_i;
    reg signed [12:0] s1_q;
    reg               s1_valid;

    wire signed [12:0] neg_s0_i = -s0_i;
    wire signed [12:0] neg_s0_q = -s0_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mix_phase <= 2'd0;
            s1_i      <= 13'sd0;
            s1_q      <= 13'sd0;
            s1_valid  <= 1'b0;
        end else begin
            s1_valid <= s0_valid;
            if (s0_valid) begin
                mix_phase <= mix_phase + 2'd1;
                if (raw_mode || ddc_mix_mode == 2'b00) begin
                    s1_i <= s0_i;
                    s1_q <= s0_q;
                end else if (ddc_mix_mode == 2'b01) begin
                    // +fs/4: multiply by [1, +j, -1, -j]
                    case (mix_phase)
                        2'd0: begin s1_i <= s0_i;     s1_q <= s0_q;     end
                        2'd1: begin s1_i <= neg_s0_q; s1_q <= s0_i;     end
                        2'd2: begin s1_i <= neg_s0_i; s1_q <= neg_s0_q; end
                        2'd3: begin s1_i <= s0_q;     s1_q <= neg_s0_i; end
                    endcase
                end else begin
                    // -fs/4 (2'b10 or 2'b11): multiply by [1, -j, -1, +j]
                    case (mix_phase)
                        2'd0: begin s1_i <= s0_i;     s1_q <= s0_q;     end
                        2'd1: begin s1_i <= s0_q;     s1_q <= neg_s0_i; end
                        2'd2: begin s1_i <= neg_s0_i; s1_q <= neg_s0_q; end
                        2'd3: begin s1_i <= neg_s0_q; s1_q <= s0_i;     end
                    endcase
                end
            end
        end
    end

    // =========================================================================
    // Stage 2: 15-Tap Symmetric Half-Band FIR Delay Line & 2x Decimation
    //   h = [-11, 0, 52, 0, -162, 0, 633, 1024, 633, 0, -162, 0, 52, 0, -11] / 2048
    // =========================================================================
    reg signed [12:0] dly_i [0:13];
    reg signed [12:0] dly_q [0:13];
    reg               decim_phase;
    reg               fir_s1_valid;
    integer           k;

    // Symmetric sums (14-bit signed)
    reg signed [13:0] sum0_i, sum2_i, sum4_i, sum6_i;
    reg signed [13:0] sum0_q, sum2_q, sum4_q, sum6_q;
    reg signed [12:0] center_i, center_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            decim_phase  <= 1'b0;
            fir_s1_valid <= 1'b0;
            sum0_i       <= 14'sd0; sum2_i <= 14'sd0; sum4_i <= 14'sd0; sum6_i <= 14'sd0;
            sum0_q       <= 14'sd0; sum2_q <= 14'sd0; sum4_q <= 14'sd0; sum6_q <= 14'sd0;
            center_i     <= 13'sd0; center_q <= 13'sd0;
            for (k = 0; k < 14; k = k + 1) begin
                dly_i[k] <= 13'sd0;
                dly_q[k] <= 13'sd0;
            end
        end else begin
            fir_s1_valid <= 1'b0;
            if (s1_valid) begin
                dly_i[0] <= s1_i;
                dly_q[0] <= s1_q;
                for (k = 1; k < 14; k = k + 1) begin
                    dly_i[k] <= dly_i[k-1];
                    dly_q[k] <= dly_q[k-1];
                end

                decim_phase <= ~decim_phase;
                if (ddc_enable && !raw_mode && decim_phase) begin
                    // Compute symmetric pairs using newly shifted sample s1 + existing dly[0..13]
                    // Tap mapping after shift: tap0=s1, tap2=dly[1], tap4=dly[3], tap6=dly[5],
                    // tap7=dly[6], tap8=dly[7], tap10=dly[9], tap12=dly[11], tap14=dly[13]
                    sum0_i   <= {s1_i[12], s1_i}       + {dly_i[13][12], dly_i[13]};
                    sum2_i   <= {dly_i[1][12], dly_i[1]} + {dly_i[11][12], dly_i[11]};
                    sum4_i   <= {dly_i[3][12], dly_i[3]} + {dly_i[9][12],  dly_i[9]};
                    sum6_i   <= {dly_i[5][12], dly_i[5]} + {dly_i[7][12],  dly_i[7]};
                    center_i <= dly_i[6];

                    sum0_q   <= {s1_q[12], s1_q}       + {dly_q[13][12], dly_q[13]};
                    sum2_q   <= {dly_q[1][12], dly_q[1]} + {dly_q[11][12], dly_q[11]};
                    sum4_q   <= {dly_q[3][12], dly_q[3]} + {dly_q[9][12],  dly_q[9]};
                    sum6_q   <= {dly_q[5][12], dly_q[5]} + {dly_q[7][12],  dly_q[7]};
                    center_q <= dly_q[6];

                    fir_s1_valid <= 1'b1;
                end
            end
        end
    end

    // Stage 2b: Zero-DSP CSD products (25-bit signed accumulators)
    function signed [24:0] hb_csd_accum;
        input signed [13:0] s0;
        input signed [13:0] s2;
        input signed [13:0] s4;
        input signed [13:0] s6;
        input signed [12:0] c7;
        reg signed [24:0] e0, e2, e4, e6, ec;
        reg signed [24:0] p0, p2, p4, p6, pc;
        begin
            e0 = {{11{s0[13]}}, s0};
            e2 = {{11{s2[13]}}, s2};
            e4 = {{11{s4[13]}}, s4};
            e6 = {{11{s6[13]}}, s6};
            ec = {{12{c7[12]}}, c7};

            // -11 = -(8 + 2 + 1)
            p0 = -((e0 <<< 3) + (e0 <<< 1) + e0);
            // +52 = 64 - 16 + 4
            p2 = (e2 <<< 6) - (e2 <<< 4) + (e2 <<< 2);
            // -162 = -(128 + 32 + 2)
            p4 = -((e4 <<< 7) + (e4 <<< 5) + (e4 <<< 1));
            // +633 = 512 + 128 - 8 + 1
            p6 = (e6 <<< 9) + (e6 <<< 7) - (e6 <<< 3) + e6;
            // +1024
            pc = ec <<< 10;

            hb_csd_accum = p0 + p2 + p4 + p6 + pc;
        end
    endfunction

    reg signed [24:0] fir_acc_i;
    reg signed [24:0] fir_acc_q;
    reg               fir_s2_valid;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fir_acc_i    <= 25'sd0;
            fir_acc_q    <= 25'sd0;
            fir_s2_valid <= 1'b0;
        end else begin
            fir_s2_valid <= fir_s1_valid;
            if (fir_s1_valid) begin
                fir_acc_i <= hb_csd_accum(sum0_i, sum2_i, sum4_i, sum6_i, center_i);
                fir_acc_q <= hb_csd_accum(sum0_q, sum2_q, sum4_q, sum6_q, center_q);
            end
        end
    end

    // Rounding + >>11 -> 16-bit signed (still at 12-bit scale before rf_lshift)
    wire signed [24:0] fir_rnd_i   = fir_acc_i + 25'sd1024;
    wire signed [24:0] fir_rnd_q   = fir_acc_q + 25'sd1024;
    wire signed [15:0] fir_out16_i = {{2{fir_rnd_i[24]}}, fir_rnd_i[24:11]};
    wire signed [15:0] fir_out16_q = {{2{fir_rnd_q[24]}}, fir_rnd_q[24:11]};
    /* verilator lint_off UNUSEDSIGNAL */
    wire _unused_fir_frac = &{1'b0, fir_rnd_i[10:0], fir_rnd_q[10:0]};
    /* verilator lint_on UNUSEDSIGNAL */

    wire signed [15:0] bypass_i    = {{3{s1_i[12]}}, s1_i};
    wire signed [15:0] bypass_q    = {{3{s1_q[12]}}, s1_q};

    // =========================================================================
    // Stage 3: Output Mux (Raw-IQ / Direct-8M / 2x-HB-DDC) + rf_lshift
    // =========================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_i     <= 16'd0;
            out_q     <= 16'd0;
            out_valid <= 1'b0;
        end else begin
            if (raw_mode) begin
                // Raw sign-extended 12-bit LMS6002D samples (exact Nuand SC16_Q11)
                out_valid <= in_valid;
                if (in_valid) begin
                    out_i <= {{4{in_i[11]}}, in_i};
                    out_q <= {{4{in_q[11]}}, in_q};
                end
            end else if (!ddc_enable) begin
                // Direct 8 Msps path (bypass HB FIR, keep optional pre-DC/mix + rf_lshift)
                out_valid <= s1_valid;
                if (s1_valid) begin
                    out_i <= apply_lshift_sat(bypass_i, rf_lshift);
                    out_q <= apply_lshift_sat(bypass_q, rf_lshift);
                end
            end else begin
                // 16 Msps -> 8 Msps 2x Half-Band DDC + rf_lshift
                out_valid <= fir_s2_valid;
                if (fir_s2_valid) begin
                    out_i <= apply_lshift_sat(fir_out16_i, rf_lshift);
                    out_q <= apply_lshift_sat(fir_out16_q, rf_lshift);
                end
            end
        end
    end
endmodule
