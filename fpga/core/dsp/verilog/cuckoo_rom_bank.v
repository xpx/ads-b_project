// Vendor-agnostic 2-slot-bucket static Cuckoo ROM bank (2048 x 54-bit).
// Zero async resets; $readmemh loads deterministic cuckoo_t0.hex / cuckoo_t1.hex.
`timescale 1ns/1ps

module cuckoo_rom_bank #(
    parameter integer ADDR_WIDTH = 11,
    parameter integer DATA_WIDTH = 54,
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
