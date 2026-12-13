// Vendor-agnostic synchronous True-Dual-Port ROM initialized from deterministic .hex file.
// Zero async resets; used for quarter-wave cos/sin parallel lookups (Pre-Twiddle & Stage 4 NCO).
`timescale 1ns/1ps

module rom_tdp_hex #(
    parameter integer ADDR_WIDTH = 9,
    parameter integer DATA_WIDTH = 18,
    parameter integer DEPTH      = (1 << ADDR_WIDTH),
    parameter         INIT_FILE  = ""
) (
    input  wire                  clk,
    input  wire                  en_a,
    input  wire [ADDR_WIDTH-1:0] addr_a,
    output reg  [DATA_WIDTH-1:0] dout_a,
    input  wire                  en_b,
    input  wire [ADDR_WIDTH-1:0] addr_b,
    output reg  [DATA_WIDTH-1:0] dout_b
);
    (* rom_style = "block", ram_style = "block", syn_romstyle = "block_ram" *)
    reg [DATA_WIDTH-1:0] rom [0:DEPTH-1];

    initial begin
        dout_a = {DATA_WIDTH{1'b0}};
        dout_b = {DATA_WIDTH{1'b0}};
        if (INIT_FILE != "") begin
            $readmemh(INIT_FILE, rom);
        end
    end

    always @(posedge clk) begin
        if (en_a) begin
            dout_a <= rom[addr_a];
        end
    end

    always @(posedge clk) begin
        if (en_b) begin
            dout_b <= rom[addr_b];
        end
    end
endmodule
