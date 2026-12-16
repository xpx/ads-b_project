-- Cyclone IV E ALTPLL generating exact 128.000000 MHz ADS-B fabric clock from 38.4 MHz VCTCXO.
-- N = 1 (f_PFD = 38.4 MHz), M = 20 (f_VCO = 768.0 MHz), C0 = 6 => f_c0 = 128.000000 MHz exact.
-- Simplified ratio clk0_multiply_by / clk0_divide_by = 10 / 3 (38.4 * 10 / 3 = 128.0 MHz).
library ieee;
    use ieee.std_logic_1164.all;

library altera_mf;
    use altera_mf.all;

entity adsb_pll is
    port (
        areset : in  std_logic := '0';
        inclk0 : in  std_logic := '0';
        c0     : out std_logic;
        locked : out std_logic
    );
end entity adsb_pll;

architecture syn of adsb_pll is

    signal sub_wire0    : std_logic;
    signal sub_wire1    : std_logic_vector(1 downto 0);
    signal sub_wire2_bv : bit_vector(0 downto 0);
    signal sub_wire2    : std_logic_vector(0 downto 0);
    signal sub_wire3    : std_logic_vector(4 downto 0);
    signal sub_wire4    : std_logic;
    signal sub_wire5    : std_logic;

    component altpll
        generic (
            bandwidth_type          : string;
            clk0_divide_by          : natural;
            clk0_duty_cycle         : natural;
            clk0_multiply_by        : natural;
            clk0_phase_shift        : string;
            compensate_clock        : string;
            inclk0_input_frequency  : natural;
            intended_device_family  : string;
            lpm_hint                : string;
            lpm_type                : string;
            operation_mode          : string;
            pll_type                : string;
            port_activeclock        : string;
            port_areset             : string;
            port_clkbad0            : string;
            port_clkbad1            : string;
            port_clkloss            : string;
            port_clkswitch          : string;
            port_configupdate       : string;
            port_fbin               : string;
            port_inclk0             : string;
            port_inclk1             : string;
            port_locked             : string;
            port_pfdena             : string;
            port_phasecounterselect : string;
            port_phasedone          : string;
            port_phasestep          : string;
            port_phaseupdown        : string;
            port_pllena             : string;
            port_scanaclr           : string;
            port_scanclk            : string;
            port_scanclkena         : string;
            port_scandata           : string;
            port_scandataout        : string;
            port_scandone           : string;
            port_scanread           : string;
            port_scanwrite          : string;
            port_clk0               : string;
            port_clk1               : string;
            port_clk2               : string;
            port_clk3               : string;
            port_clk4               : string;
            port_clk5               : string;
            port_clkena0            : string;
            port_clkena1            : string;
            port_clkena2            : string;
            port_clkena3            : string;
            port_clkena4            : string;
            port_clkena5            : string;
            port_extclk0            : string;
            port_extclk1            : string;
            port_extclk2            : string;
            port_extclk3            : string;
            self_reset_on_loss_lock : string;
            width_clock             : natural
        );
        port (
            areset : in  std_logic;
            inclk  : in  std_logic_vector(1 downto 0);
            clk    : out std_logic_vector(4 downto 0);
            locked : out std_logic
        );
    end component;

begin
    sub_wire2_bv(0 downto 0) <= "0";
    sub_wire2                <= to_stdlogicvector(sub_wire2_bv);
    sub_wire0                <= inclk0;
    sub_wire1                <= sub_wire2(0 downto 0) & sub_wire0;
    sub_wire4                <= sub_wire3(0);
    c0                       <= sub_wire4;
    locked                   <= sub_wire5;

    altpll_component : altpll
        generic map (
            bandwidth_type          => "AUTO",
            clk0_divide_by          => 3,
            clk0_duty_cycle         => 50,
            clk0_multiply_by        => 10,
            clk0_phase_shift        => "0",
            compensate_clock        => "CLK0",
            inclk0_input_frequency  => 26041,
            intended_device_family  => "Cyclone IV E",
            lpm_hint                => "CBX_MODULE_PREFIX=adsb_pll",
            lpm_type                => "altpll",
            operation_mode          => "NORMAL",
            pll_type                => "AUTO",
            port_activeclock        => "PORT_UNUSED",
            port_areset             => "PORT_USED",
            port_clkbad0            => "PORT_UNUSED",
            port_clkbad1            => "PORT_UNUSED",
            port_clkloss            => "PORT_UNUSED",
            port_clkswitch          => "PORT_UNUSED",
            port_configupdate       => "PORT_UNUSED",
            port_fbin               => "PORT_UNUSED",
            port_inclk0             => "PORT_USED",
            port_inclk1             => "PORT_UNUSED",
            port_locked             => "PORT_USED",
            port_pfdena             => "PORT_UNUSED",
            port_phasecounterselect => "PORT_UNUSED",
            port_phasedone          => "PORT_UNUSED",
            port_phasestep          => "PORT_UNUSED",
            port_phaseupdown        => "PORT_UNUSED",
            port_pllena             => "PORT_UNUSED",
            port_scanaclr           => "PORT_UNUSED",
            port_scanclk            => "PORT_UNUSED",
            port_scanclkena         => "PORT_UNUSED",
            port_scandata           => "PORT_UNUSED",
            port_scandataout        => "PORT_UNUSED",
            port_scandone           => "PORT_UNUSED",
            port_scanread           => "PORT_UNUSED",
            port_scanwrite          => "PORT_UNUSED",
            port_clk0               => "PORT_USED",
            port_clk1               => "PORT_UNUSED",
            port_clk2               => "PORT_UNUSED",
            port_clk3               => "PORT_UNUSED",
            port_clk4               => "PORT_UNUSED",
            port_clk5               => "PORT_UNUSED",
            port_clkena0            => "PORT_UNUSED",
            port_clkena1            => "PORT_UNUSED",
            port_clkena2            => "PORT_UNUSED",
            port_clkena3            => "PORT_UNUSED",
            port_clkena4            => "PORT_UNUSED",
            port_clkena5            => "PORT_UNUSED",
            port_extclk0            => "PORT_UNUSED",
            port_extclk1            => "PORT_UNUSED",
            port_extclk2            => "PORT_UNUSED",
            port_extclk3            => "PORT_UNUSED",
            self_reset_on_loss_lock => "ON",
            width_clock             => 5
        )
        port map (
            areset => areset,
            inclk  => sub_wire1,
            clk    => sub_wire3,
            locked => sub_wire5
        );

end architecture syn;
