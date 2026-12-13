// Vendor-agnostic synchronous Single-Port ROM initialized from deterministic .hex file.
// Zero async resets; reset-free datapath for universal BRAM/EBR/M10K/LSRAM inference.
`timescale 1ns/1ps

module rom_sdp_hex #(
    parameter integer ADDR_WIDTH = 9,
    parameter integer DATA_WIDTH = 18,
    parameter integer DEPTH      = (1 << ADDR_WIDTH),
    parameter         INIT_FILE  = ""
) (
    input  wire                  clk,
    input  wire                  en,
    input  wire [ADDR_WIDTH-1:0] addr,
    output reg  [DATA_WIDTH-1:0] dout
);
    (* rom_style = "block", ram_style = "block", syn_romstyle = "block_ram" *)
    reg [DATA_WIDTH-1:0] rom [0:DEPTH-1];

    initial begin
        dout = {DATA_WIDTH{1'b0}};
        if (INIT_FILE != "") begin
            $readmemh(INIT_FILE, rom);
        end
    end

    always @(posedge clk) begin
        if (en) begin
            dout <= rom[addr];
        end
    end
endmodule
