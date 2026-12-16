// Minimal Lattice ECP5 (LFE5U-85F-6BG381C, ULX3S-85F) 128 MHz portability canary shell.
// - Exact 25 MHz -> 128.000 MHz EHXPLLL (f_PFD=5 MHz, f_VCO=640 MHz, internal CLKOS feedback).
// - 2-FF async-assert / sync-deassert reset bridge gated by pll_locked & btn_pwrn.
// - Registered pin-frugal anti-trimming shims exercising 100% of IQ, Frame, and AXI4-Lite CSR I/O.
`timescale 1ns/1ps

module adsb_ulx3s_85f_top (
    input  wire       clk_25mhz,
    input  wire       btn_pwrn,
    input  wire [7:0] gp,
    input  wire [4:0] gn_in,
    output reg  [7:0] led,
    output reg  [2:0] gn_out
);
    // =========================================================================
    // 1. Exact 25 MHz -> 128.000 MHz Lattice ECP5 EHXPLLL
    //    CLKI_DIV=5 (f_PFD = 5.0 MHz), CLKFB_DIV=16, CLKOS_DIV=8 (f_VCO = 640.0 MHz),
    //    CLKOP_DIV=5 (f_aclk = 128.000 MHz exact).
    // =========================================================================
    wire aclk;
    wire pll_locked;

    (* FREQUENCY_PIN_CLKI="25" *)
    (* FREQUENCY_PIN_CLKOP="128" *)
    (* ICP_CURRENT="12" *)
    (* LPF_RESISTOR="8" *)
    (* MFG_ENABLE_FILTEROPAMP="1" *)
    (* MFG_GMCREF_SEL="2" *)
    EHXPLLL #(
        .PLLRST_ENA("DISABLED"),
        .INTFB_WAKE("DISABLED"),
        .STDBY_ENABLE("DISABLED"),
        .DPHASE_SOURCE("DISABLED"),
        .OUTDIVIDER_MUXA("DIVA"),
        .OUTDIVIDER_MUXB("DIVB"),
        .OUTDIVIDER_MUXC("DIVC"),
        .OUTDIVIDER_MUXD("DIVD"),
        .CLKI_DIV(5),
        .CLKOP_ENABLE("ENABLED"),
        .CLKOP_DIV(5),
        .CLKOP_CPHASE(2),
        .CLKOP_FPHASE(0),
        .CLKOS_ENABLE("ENABLED"),
        .CLKOS_DIV(8),
        .CLKOS_CPHASE(0),
        .CLKOS_FPHASE(0),
        .FEEDBK_PATH("INT_OS"),
        .CLKFB_DIV(16)
    ) u_pll (
        .RST(1'b0),
        .STDBY(1'b0),
        .CLKI(clk_25mhz),
        .CLKOP(aclk),
        .CLKFB(1'b0),
        .PHASESEL0(1'b0),
        .PHASESEL1(1'b0),
        .PHASEDIR(1'b1),
        .PHASESTEP(1'b1),
        .PHASELOADREG(1'b1),
        .PLLWAKESYNC(1'b0),
        .ENCLKOP(1'b0),
        .LOCK(pll_locked)
    );

    // =========================================================================
    // 2. 2-FF Async-Assert / Sync-Deassert Reset Bridge (aclk domain)
    //    Separate shell vs core reset register copies reduce reset fanout delay.
    // =========================================================================
    wire raw_rst_n = pll_locked & btn_pwrn;
    reg [2:0] rst_sync_n;
    (* keep = "true" *) reg shell_rst_p;
    (* keep = "true" *) reg core_rst_n;

    always @(posedge aclk or negedge raw_rst_n) begin
        if (!raw_rst_n) begin
            rst_sync_n  <= 3'b000;
            shell_rst_p <= 1'b1;
            core_rst_n  <= 1'b0;
        end else begin
            rst_sync_n  <= {rst_sync_n[1:0], 1'b1};
            core_rst_n  <= rst_sync_n[1];
            shell_rst_p <= ~rst_sync_n[2];
        end
    end

    // =========================================================================
    // 3. Double-Registered Pin Boundary Synchronization
    // =========================================================================
    reg [7:0] gp_d1, gp_d2;
    reg [4:0] gn_d1, gn_d2;

    always @(posedge aclk) begin
        gp_d1 <= gp;
        gp_d2 <= gp_d1;
        gn_d1 <= gn_in;
        gn_d2 <= gn_d1;
    end

    wire       iq_byte_valid = gn_d2[0];
    wire       egress_ready  = gn_d2[1];
    wire       csr_din       = gn_d2[2];
    wire       csr_shift_en  = gn_d2[3];
    wire       csr_exec      = gn_d2[4];

    // =========================================================================
    // 4. IQ Ingress 4-Byte Packer -> 32-bit AXI4-Stream s_axis_iq
    // =========================================================================
    reg  [1:0]  iq_byte_idx;
    reg  [23:0] iq_pack_lo;
    reg  [31:0] iq_tdata_r;
    reg         iq_tvalid_r;
    wire        iq_tready;

    always @(posedge aclk) begin
        if (shell_rst_p) begin
            iq_byte_idx <= 2'd0;
            iq_pack_lo  <= 24'd0;
            iq_tdata_r  <= 32'd0;
            iq_tvalid_r <= 1'b0;
        end else begin
            if (iq_tvalid_r && iq_tready) begin
                iq_tvalid_r <= 1'b0;
            end
            if (iq_byte_valid) begin
                case (iq_byte_idx)
                    2'd0: iq_pack_lo[7:0]   <= gp_d2;
                    2'd1: iq_pack_lo[15:8]  <= gp_d2;
                    2'd2: iq_pack_lo[23:16] <= gp_d2;
                    2'd3: begin
                        iq_tdata_r  <= {gp_d2, iq_pack_lo};
                        iq_tvalid_r <= 1'b1;
                    end
                endcase
                iq_byte_idx <= iq_byte_idx + 2'd1;
            end
        end
    end

    // =========================================================================
    // 5. Frame Egress 4-Byte Serializer <- 32-bit AXI4-Stream m_axis_frame
    // =========================================================================
    wire [31:0] frame_tdata;
    wire        frame_tvalid;
    wire        frame_tlast;

    reg  [31:0] out_shift;
    reg  [1:0]  out_cnt;
    reg         out_busy;
    reg         out_last_r;
    wire        frame_tready = !out_busy;

    always @(posedge aclk) begin
        if (shell_rst_p) begin
            out_shift  <= 32'd0;
            out_cnt    <= 2'd0;
            out_busy   <= 1'b0;
            out_last_r <= 1'b0;
            led        <= 8'd0;
            gn_out[1]  <= 1'b0;
            gn_out[2]  <= 1'b0;
        end else begin
            if (!out_busy) begin
                gn_out[1] <= 1'b0;
                gn_out[2] <= iq_tready;
                if (frame_tvalid) begin
                    out_shift  <= frame_tdata;
                    out_last_r <= frame_tlast;
                    out_cnt    <= 2'd0;
                    out_busy   <= 1'b1;
                end
            end else if (egress_ready) begin
                led       <= out_shift[7:0];
                out_shift <= {8'd0, out_shift[31:8]};
                gn_out[1] <= 1'b1;
                gn_out[2] <= (out_cnt == 2'd3) ? (out_last_r ^ iq_tready) : iq_tready;
                if (out_cnt == 2'd3) begin
                    out_busy <= 1'b0;
                end else begin
                    out_cnt <= out_cnt + 2'd1;
                end
            end
        end
    end

    // =========================================================================
    // 6. CSR Live-Keep Serial Shim (exercises 100% of s_axil_ctrl inputs/outputs)
    // =========================================================================
    reg  [56:0] csr_in_sr;
    reg  [40:0] csr_out_sr;

    wire [7:0]  axil_awaddr  = csr_in_sr[7:0];
    wire        axil_awvalid = csr_in_sr[8] & csr_exec;
    wire [31:0] axil_wdata   = csr_in_sr[40:9];
    wire [3:0]  axil_wstrb   = csr_in_sr[44:41];
    wire        axil_wvalid  = csr_in_sr[45] & csr_exec;
    wire        axil_bready  = csr_in_sr[46];
    wire [7:0]  axil_araddr  = csr_in_sr[54:47];
    wire        axil_arvalid = csr_in_sr[55] & csr_exec;
    wire        axil_rready  = csr_in_sr[56];

    wire        axil_awready;
    wire        axil_wready;
    wire [1:0]  axil_bresp;
    wire        axil_bvalid;
    wire        axil_arready;
    wire [31:0] axil_rdata;
    wire [1:0]  axil_rresp;
    wire        axil_rvalid;

    always @(posedge aclk) begin
        if (shell_rst_p) begin
            csr_in_sr  <= 57'd0;
            csr_out_sr <= 41'd0;
            gn_out[0]  <= 1'b0;
        end else begin
            if (csr_shift_en) begin
                csr_in_sr <= {csr_in_sr[55:0], csr_din};
            end
            if (csr_exec || axil_rvalid || axil_bvalid) begin
                csr_out_sr <= {
                    axil_rvalid,
                    axil_rresp,
                    axil_rdata,
                    axil_arready,
                    axil_bvalid,
                    axil_bresp,
                    axil_wready,
                    axil_awready
                };
            end else if (csr_shift_en) begin
                csr_out_sr <= {1'b0, csr_out_sr[40:1]};
            end
            gn_out[0] <= csr_out_sr[0];
        end
    end

    // =========================================================================
    // 7. Vendor-Agnostic SpinalHDL ADS-B Receiver Core (Stages 0-6a + CSR)
    // =========================================================================
    AdsbRxCore u_core (
        .aclk                (aclk),
        .aresetn             (core_rst_n),
        .s_axis_iq_tdata     (iq_tdata_r),
        .s_axis_iq_tvalid    (iq_tvalid_r),
        .s_axis_iq_tready    (iq_tready),
        .m_axis_frame_tdata  (frame_tdata),
        .m_axis_frame_tvalid (frame_tvalid),
        .m_axis_frame_tready (frame_tready),
        .m_axis_frame_tlast  (frame_tlast),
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
endmodule
