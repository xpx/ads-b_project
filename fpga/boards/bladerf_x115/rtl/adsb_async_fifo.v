// Parameterized Gray-coded Dual-Clock Asynchronous FIFO (Show-Ahead / FWFT).
// Vendor-agnostic Verilog-2005 with M9K / BRAM inference attributes and strict Verilator lint hygiene.
`timescale 1ns/1ps

module adsb_async_fifo #(
    parameter integer DATA_WIDTH = 32,
    parameter integer ADDR_WIDTH = 9
) (
    // Write clock domain
    input  wire                  wr_clk,
    input  wire                  wr_rst_n,
    input  wire                  wr_en,
    input  wire [DATA_WIDTH-1:0] wr_data,
    output reg                   wr_full,
    output reg  [ADDR_WIDTH:0]   wr_level,

    // Read clock domain (FWFT / Show-Ahead: rd_data valid whenever !rd_empty)
    input  wire                  rd_clk,
    input  wire                  rd_rst_n,
    input  wire                  rd_en,
    output reg  [DATA_WIDTH-1:0] rd_data,
    output reg                   rd_empty,
    output reg  [ADDR_WIDTH:0]   rd_level
);
    localparam integer DEPTH = (1 << ADDR_WIDTH);

    (* ram_style = "block", ramstyle = "no_rw_check, M9K", syn_ramstyle = "block_ram" *)
    reg [DATA_WIDTH-1:0] mem [0:DEPTH-1];

    // Binary and Gray pointers (extra MSB for full/empty wrap detection)
    reg  [ADDR_WIDTH:0] wr_bin;
    reg  [ADDR_WIDTH:0] wr_gray;
    reg  [ADDR_WIDTH:0] rd_bin;
    reg  [ADDR_WIDTH:0] rd_gray;

    // 2-FF Gray-code synchronizers
    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg  [ADDR_WIDTH:0] rd_gray_sync1;
    reg  [ADDR_WIDTH:0] rd_gray_sync2;

    (* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)
    reg  [ADDR_WIDTH:0] wr_gray_sync1;
    reg  [ADDR_WIDTH:0] wr_gray_sync2;

    function [ADDR_WIDTH:0] bin2gray;
        input [ADDR_WIDTH:0] b;
        begin
            bin2gray = (b >> 1) ^ b;
        end
    endfunction

    function [ADDR_WIDTH:0] gray2bin;
        input [ADDR_WIDTH:0] g;
        integer idx;
        reg [ADDR_WIDTH:0] b;
        begin
            b[ADDR_WIDTH] = g[ADDR_WIDTH];
            for (idx = ADDR_WIDTH - 1; idx >= 0; idx = idx - 1) begin
                b[idx] = b[idx + 1] ^ g[idx];
            end
            gray2bin = b;
        end
    endfunction

    // =========================================================================
    // Write Clock Domain (pre-computed +1 gray/full removes adder from wr_en path)
    // =========================================================================
    wire                  wr_accept     = wr_en && !wr_full;
    wire [ADDR_WIDTH:0]   wr_bin_plus1  = wr_bin + {{ADDR_WIDTH{1'b0}}, 1'b1};
    wire [ADDR_WIDTH:0]   wr_gray_plus1 = bin2gray(wr_bin_plus1);
    wire [ADDR_WIDTH:0]   rd_gray_full_cmp =
        {~rd_gray_sync2[ADDR_WIDTH:ADDR_WIDTH-1], rd_gray_sync2[ADDR_WIDTH-2:0]};
    wire                  wr_full_if_wr   = (wr_gray_plus1 == rd_gray_full_cmp);
    wire                  wr_full_if_hold = (wr_gray       == rd_gray_full_cmp);
    wire                  wr_full_next    = wr_accept ? wr_full_if_wr : wr_full_if_hold;

    wire [ADDR_WIDTH:0] rd_bin_in_wr = gray2bin(rd_gray_sync2);

    always @(posedge wr_clk) begin
        if (wr_accept) begin
            mem[wr_bin[ADDR_WIDTH-1:0]] <= wr_data;
        end
    end

    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            wr_bin        <= {(ADDR_WIDTH+1){1'b0}};
            wr_gray       <= {(ADDR_WIDTH+1){1'b0}};
            rd_gray_sync1 <= {(ADDR_WIDTH+1){1'b0}};
            rd_gray_sync2 <= {(ADDR_WIDTH+1){1'b0}};
            wr_full       <= 1'b0;
            wr_level      <= {(ADDR_WIDTH+1){1'b0}};
        end else begin
            if (wr_accept) begin
                wr_bin  <= wr_bin_plus1;
                wr_gray <= wr_gray_plus1;
            end
            rd_gray_sync1 <= rd_gray;
            rd_gray_sync2 <= rd_gray_sync1;
            wr_full       <= wr_full_next;
            wr_level      <= wr_bin - rd_bin_in_wr;
        end
    end

    // =========================================================================
    // Read Clock Domain (Show-Ahead / FWFT, pre-computed +1 gray/empty)
    // =========================================================================
    wire                  rd_accept      = rd_en && !rd_empty;
    wire [ADDR_WIDTH:0]   rd_bin_plus1   = rd_bin + {{ADDR_WIDTH{1'b0}}, 1'b1};
    wire [ADDR_WIDTH:0]   rd_gray_plus1  = bin2gray(rd_bin_plus1);
    wire                  rd_empty_if_rd   = (rd_gray_plus1 == wr_gray_sync2);
    wire                  rd_empty_if_hold = (rd_gray       == wr_gray_sync2);
    wire                  rd_empty_next    = rd_accept ? rd_empty_if_rd : rd_empty_if_hold;
    wire [ADDR_WIDTH-1:0] rd_mem_addr    = rd_accept ? rd_bin_plus1[ADDR_WIDTH-1:0] : rd_bin[ADDR_WIDTH-1:0];

    wire [ADDR_WIDTH:0] wr_bin_in_rd = gray2bin(wr_gray_sync2);

    // Reset-free synchronous RAM read so Quartus/Yosys/Vivado infer block RAM (M9K/DP16KD)
    always @(posedge rd_clk) begin
        rd_data <= mem[rd_mem_addr];
    end

    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            rd_bin        <= {(ADDR_WIDTH+1){1'b0}};
            rd_gray       <= {(ADDR_WIDTH+1){1'b0}};
            wr_gray_sync1 <= {(ADDR_WIDTH+1){1'b0}};
            wr_gray_sync2 <= {(ADDR_WIDTH+1){1'b0}};
            rd_empty      <= 1'b1;
            rd_level      <= {(ADDR_WIDTH+1){1'b0}};
        end else begin
            if (rd_accept) begin
                rd_bin  <= rd_bin_plus1;
                rd_gray <= rd_gray_plus1;
            end
            wr_gray_sync1 <= wr_gray;
            wr_gray_sync2 <= wr_gray_sync1;
            rd_empty      <= rd_empty_next;
            rd_level      <= wr_bin_in_rd - rd_bin;
        end
    end
endmodule
