// Lint-only BlackBox stub for Lattice ECP5 EHXPLLL primitive.
// Included ONLY in the FuseSoC `lint` target — NEVER in `synth`.
`timescale 1ns/1ps

/* verilator lint_off DECLFILENAME */
/* verilator lint_off UNUSEDPARAM */
module EHXPLLL #(
    parameter         PLLRST_ENA      = "DISABLED",
    parameter         INTFB_WAKE      = "DISABLED",
    parameter         STDBY_ENABLE    = "DISABLED",
    parameter         DPHASE_SOURCE   = "DISABLED",
    parameter         OUTDIVIDER_MUXA = "DIVA",
    parameter         OUTDIVIDER_MUXB = "DIVB",
    parameter         OUTDIVIDER_MUXC = "DIVC",
    parameter         OUTDIVIDER_MUXD = "DIVD",
    parameter integer CLKI_DIV        = 1,
    parameter         CLKOP_ENABLE    = "ENABLED",
    parameter integer CLKOP_DIV       = 1,
    parameter integer CLKOP_CPHASE    = 0,
    parameter integer CLKOP_FPHASE    = 0,
    parameter         CLKOS_ENABLE    = "DISABLED",
    parameter integer CLKOS_DIV       = 1,
    parameter integer CLKOS_CPHASE    = 0,
    parameter integer CLKOS_FPHASE    = 0,
    parameter         FEEDBK_PATH     = "CLKOP",
    parameter integer CLKFB_DIV       = 1
) (
    input  wire RST,
    input  wire STDBY,
    input  wire CLKI,
    output wire CLKOP,
    input  wire CLKFB,
    input  wire PHASESEL0,
    input  wire PHASESEL1,
    input  wire PHASEDIR,
    input  wire PHASESTEP,
    input  wire PHASELOADREG,
    input  wire PLLWAKESYNC,
    input  wire ENCLKOP,
    output wire LOCK
);
    assign CLKOP = CLKI;
    assign LOCK  = ~(RST | STDBY | CLKFB | PHASESEL0 | PHASESEL1 | ENCLKOP | PLLWAKESYNC)
                   & (PHASEDIR & PHASESTEP & PHASELOADREG);
endmodule
/* verilator lint_on UNUSEDPARAM */
/* verilator lint_on DECLFILENAME */
