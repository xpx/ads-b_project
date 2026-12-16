"""nextpnr-ecp5 --pre-pack pass: pack reset-free DO_REG and DSP A/B/M pipeline FFs.

Yosys synth_ecp5 maps DP16KD with REGMODE=NOREG (5.61 ns clk-to-q on ECP5 -6) and
MULT18X18D purely combinationally (REG_*=NONE, 3.93 ns comb), leaving the reset-free
pipeline registers in SdpBram/ROM wrappers and DspMul18 in fabric TRELLIS_FFs.

This target-specific ECP5 pre-pack pass performs the exact same hard-register
absorption that Lattice Radiant/Diamond, Vivado, and Quartus perform automatically:
  1. DP16KD port A / B: if every connected DOA/DOB pin drives a single reset-free,
     CE-free TRELLIS_FF on the same clock, absorb those FFs into REGMODE_A/B=OUTREG.
  2. MULT18X18D: if BOTH connected A and B input buses are driven by reset-free,
     CE-free TRELLIS_FFs (same clock), absorb both into REG_INPUTA/B_CLK=CLK0; if
     every connected P output pin drives a single reset-free, CE-free TRELLIS_FF
     (same clock), absorb into REG_OUTPUT_CLK=CLK0.

Only strictly equivalent (same clock, CEMUX=1/VCC, LSRMUX=0/GND, REGSET=RESET)
registers are absorbed.
"""


def _pget(params, key: str, default: str) -> str:
    return str(params[key]).strip() if key in params else default


def _is_const_net(net, want_one: bool) -> bool:
    if net is None:
        return not want_one
    name = str(net.name)
    if want_one:
        return name in ("$PACKER_VCC", "$PACKER_VCC_NET", "1") or (
            net.driver.cell is not None and str(net.driver.cell.type) == "VCC"
        )
    return name in ("$PACKER_GND", "$PACKER_GND_NET", "0") or (
        net.driver.cell is not None and str(net.driver.cell.type) == "GND"
    )


def _is_plain_ff(cell, clk_net) -> bool:
    """Return True iff cell is a reset-free, CE-free rising-edge TRELLIS_FF on clk_net."""
    if str(cell.type) != "TRELLIS_FF":
        return False
    if _pget(cell.params, "CLKMUX", "CLK") != "CLK":
        return False
    c_clk = cell.ports["CLK"].net if "CLK" in cell.ports else None
    if c_clk is None or c_clk.name != clk_net.name:
        return False
    cemux = _pget(cell.params, "CEMUX", "1")
    if cemux == "1":
        pass
    elif cemux == "CE":
        ce_net = cell.ports["CE"].net if "CE" in cell.ports else None
        if not _is_const_net(ce_net, want_one=True):
            return False
    else:
        return False
    lsrmux = _pget(cell.params, "LSRMUX", "LSR")
    if lsrmux == "0":
        pass
    elif lsrmux == "LSR":
        lsr_net = cell.ports["LSR"].net if "LSR" in cell.ports else None
        if not _is_const_net(lsr_net, want_one=False):
            return False
    else:
        return False
    return _pget(cell.params, "REGSET", "RESET") == "RESET"


def _get_const_net(ctx, want_one: bool):
    want_type = "VCC" if want_one else "GND"
    for _, cell in ctx.cells:
        if str(cell.type) == want_type:
            for p in cell.ports:
                if p.second.net is not None:
                    return p.second.net
    target = "$PACKER_VCC_NET" if want_one else "$PACKER_GND_NET"
    if target in ctx.nets:
        return ctx.nets[target]
    return None


def _ensure_input_port(ctx, cell, port_name: str, net):
    if port_name not in cell.ports:
        cell.addInput(port_name)
    elif cell.ports[port_name].net is not None:
        ctx.disconnectPort(cell.name, port_name)
    ctx.connectPort(net.name, cell.name, port_name)


def _disconnect_ff(ctx, ff_name: str):
    ff = ctx.cells[ff_name]
    for p in list(ff.ports):
        if p.second.net is not None:
            ctx.disconnectPort(ff_name, p.first)


def _pack_dp16kd_outreg(ctx, vcc_net, gnd_net):
    packed_ports = 0
    absorbed_ffs = 0

    dp_names = [name for name, cell in ctx.cells if str(cell.type) == "DP16KD"]
    for dp_name in dp_names:
        dp = ctx.cells[dp_name]
        for side in ("A", "B"):
            regmode_param = f"REGMODE_{side}"
            if _pget(dp.params, regmode_param, "NOREG") != "NOREG":
                continue
            clk_port = f"CLK{side}"
            if clk_port not in dp.ports or dp.ports[clk_port].net is None:
                continue
            clk_net = dp.ports[clk_port].net
            oce_port = f"OCE{side}"
            rst_port = f"RST{side}"
            oce_net = dp.ports[oce_port].net if oce_port in dp.ports else None
            rst_net = dp.ports[rst_port].net if rst_port in dp.ports else None
            # In NOREG mode, Yosys ties unused OCE/RST to constant 0 or 1 (e.g., OCEA=0 on 36-bit SDP).
            # Only reject if driven by a non-constant dynamic signal; otherwise tie OCE=VCC, RST=GND.
            if oce_net is not None and not (_is_const_net(oce_net, want_one=True) or _is_const_net(oce_net, want_one=False)):
                continue
            if rst_net is not None and not (_is_const_net(rst_net, want_one=False) or _is_const_net(rst_net, want_one=True)):
                continue

            prefix = f"DO{side}"
            connected_do = []
            for i in range(18):
                pname = f"{prefix}{i}"
                if pname in dp.ports and dp.ports[pname].net is not None:
                    net = dp.ports[pname].net
                    if len(net.users) > 0:
                        connected_do.append((pname, net))
            if not connected_do:
                continue

            matches = []
            ok = True
            for pname, net in connected_do:
                if len(net.users) != 1:
                    ok = False
                    break
                usr = net.users[0]
                if str(usr.port) != "DI" or not _is_plain_ff(usr.cell, clk_net):
                    ok = False
                    break
                q_net = usr.cell.ports["Q"].net if "Q" in usr.cell.ports else None
                if q_net is None:
                    ok = False
                    break
                matches.append((pname, usr.cell.name, q_net.name))
            if not ok:
                continue

            dp.setParam(regmode_param, "OUTREG")
            if vcc_net is not None and not _is_const_net(oce_net, want_one=True):
                _ensure_input_port(ctx, dp, oce_port, vcc_net)
            if gnd_net is not None and not _is_const_net(rst_net, want_one=False):
                _ensure_input_port(ctx, dp, rst_port, gnd_net)

            for pname, ff_name, q_net_name in matches:
                ctx.disconnectPort(dp_name, pname)
                _disconnect_ff(ctx, ff_name)
                ctx.connectPort(q_net_name, dp_name, pname)
                absorbed_ffs += 1
            packed_ports += 1

    return packed_ports, absorbed_ffs


def _check_mult_in_side(mul, side: str, clk_net):
    if _pget(mul.params, f"REG_INPUT{side}_CLK", "NONE") != "NONE":
        return False, []
    in_matches = []
    has_any_ff = False
    for i in range(18):
        pname = f"{side}{i}"
        if pname not in mul.ports or mul.ports[pname].net is None:
            continue
        net = mul.ports[pname].net
        if _is_const_net(net, want_one=True) or _is_const_net(net, want_one=False):
            continue
        drv = net.driver
        if drv.cell is None or str(drv.port) != "Q" or not _is_plain_ff(drv.cell, clk_net):
            return False, []
        di_net = drv.cell.ports["DI"].net if "DI" in drv.cell.ports else None
        if di_net is None:
            return False, []
        has_any_ff = True
        in_matches.append((pname, net.name, drv.cell.name, di_net.name))
    return has_any_ff, in_matches


def _pack_mult18x18d_regs(ctx, vcc_net, gnd_net):
    packed_in_ab = 0
    packed_out = 0
    absorbed_ffs = 0

    mul_names = [name for name, cell in ctx.cells if str(cell.type) == "MULT18X18D"]
    candidate_remove_ffs = set()

    for mul_name in mul_names:
        mul = ctx.cells[mul_name]
        clk_net = None
        for i in range(18):
            pname = f"A{i}"
            if pname in mul.ports and mul.ports[pname].net is not None:
                drv = mul.ports[pname].net.driver
                if drv.cell is not None and str(drv.cell.type) == "TRELLIS_FF":
                    clk_net = drv.cell.ports["CLK"].net
                    break
        if clk_net is None:
            for i in range(36):
                pname = f"P{i}"
                if pname in mul.ports and mul.ports[pname].net is not None:
                    net = mul.ports[pname].net
                    if len(net.users) == 1 and str(net.users[0].cell.type) == "TRELLIS_FF":
                        clk_net = net.users[0].cell.ports["CLK"].net
                        break
        if clk_net is None:
            continue

        used_clk0 = False

        # 1. Pack BOTH A and B input regs together (ECP5 timing requires matched input mode)
        ok_a, matches_a = _check_mult_in_side(mul, "A", clk_net)
        ok_b, matches_b = _check_mult_in_side(mul, "B", clk_net)
        if ok_a and ok_b:
            for side, in_matches in (("A", matches_a), ("B", matches_b)):
                mul.setParam(f"REG_INPUT{side}_CLK", "CLK0")
                mul.setParam(f"REG_INPUT{side}_CE", "CE0")
                mul.setParam(f"REG_INPUT{side}_RST", "RST0")
                for pname, old_q_name, ff_name, di_name in in_matches:
                    ctx.disconnectPort(mul_name, pname)
                    ctx.connectPort(di_name, mul_name, pname)
                    candidate_remove_ffs.add((ff_name, old_q_name))
            used_clk0 = True
            packed_in_ab += 1

        # 2. Pack output register P
        if _pget(mul.params, "REG_OUTPUT_CLK", "NONE") == "NONE":
            out_matches = []
            ok = True
            has_any_p = False
            for i in range(36):
                pname = f"P{i}"
                if pname not in mul.ports or mul.ports[pname].net is None:
                    continue
                net = mul.ports[pname].net
                if len(net.users) == 0:
                    continue
                has_any_p = True
                if len(net.users) != 1:
                    ok = False
                    break
                usr = net.users[0]
                if str(usr.port) != "DI" or not _is_plain_ff(usr.cell, clk_net):
                    ok = False
                    break
                q_net = usr.cell.ports["Q"].net if "Q" in usr.cell.ports else None
                if q_net is None:
                    ok = False
                    break
                out_matches.append((pname, usr.cell.name, q_net.name))
            if ok and has_any_p:
                mul.setParam("REG_OUTPUT_CLK", "CLK0")
                mul.setParam("REG_OUTPUT_CE", "CE0")
                mul.setParam("REG_OUTPUT_RST", "RST0")
                used_clk0 = True
                for pname, ff_name, q_name in out_matches:
                    ctx.disconnectPort(mul_name, pname)
                    _disconnect_ff(ctx, ff_name)
                    ctx.connectPort(q_name, mul_name, pname)
                    absorbed_ffs += 1
                packed_out += 1

        if used_clk0:
            mul.setParam("GSR", "DISABLED")
            _ensure_input_port(ctx, mul, "CLK0", clk_net)
            if vcc_net is not None:
                _ensure_input_port(ctx, mul, "CE0", vcc_net)
            if gnd_net is not None:
                _ensure_input_port(ctx, mul, "RST0", gnd_net)

    for ff_name, old_q_name in candidate_remove_ffs:
        if old_q_name in ctx.nets and len(ctx.nets[old_q_name].users) == 0:
            _disconnect_ff(ctx, ff_name)
            absorbed_ffs += 1

    return packed_in_ab, packed_out, absorbed_ffs


def _replicate_high_fanout(ctx, target_type: str, out_port: str, max_fanout: int = 48):
    """Clone high-fanout TRELLIS_FF / LUT4 drivers grouped by hierarchical sink name."""
    replicated_drivers = 0
    clones_added = 0

    cell_names = [name for name, cell in ctx.cells if str(cell.type) == target_type]
    for cname in cell_names:
        cell = ctx.cells[cname]
        if out_port not in cell.ports:
            continue
        net = cell.ports[out_port].net
        if net is None:
            continue
        # Never replicate clock nets or constant nets
        nname = str(net.name)
        if nname in ("aclk", "clk_25mhz", "$PACKER_VCC_NET", "$PACKER_GND_NET"):
            continue
        # Only replicate pure LUT4 (A/B/C/D/F) or TRELLIS_FF (CLK/DI/CE/LSR/Q)
        in_ports = []
        ok = True
        for p in cell.ports:
            pn = str(p.first)
            if pn == out_port:
                continue
            if target_type == "LUT4" and pn not in ("A", "B", "C", "D"):
                ok = False
                break
            if target_type == "TRELLIS_FF" and pn not in ("CLK", "DI", "CE", "LSR"):
                ok = False
                break
            if p.second.net is not None:
                in_ports.append((pn, p.second.net.name))
        if not ok or not in_ports:
            continue

        # Collect users sorted by hierarchical cell name so clones cluster naturally per stage/module
        users = [(u.cell.name, str(u.port)) for u in net.users]
        if len(users) <= max_fanout:
            continue
        users.sort()

        chunks = [users[i : i + max_fanout] for i in range(0, len(users), max_fanout)]
        if len(chunks) <= 1:
            continue

        # Copy parameters from original cell
        orig_params = [(str(k), str(v)) for k, v in cell.params]
        for idx, chunk in enumerate(chunks[1:], start=1):
            new_cname = f"{cname}$hfrep{idx}"
            new_nname = f"{nname}$hfrep{idx}"
            new_cell = ctx.createCell(new_cname, target_type)
            for k, v in orig_params:
                new_cell.setParam(k, v)
            new_cell.addOutput(out_port)
            for pn, in_net_name in in_ports:
                new_cell.addInput(pn)
                ctx.connectPort(in_net_name, new_cname, pn)
            ctx.createNet(new_nname)
            ctx.connectPort(new_nname, new_cname, out_port)
            for u_cname, u_port in chunk:
                ctx.disconnectPort(u_cname, u_port)
                ctx.connectPort(new_nname, u_cname, u_port)
            clones_added += 1
        replicated_drivers += 1

    return replicated_drivers, clones_added


_ctx = globals()["ctx"]
vcc_net = _get_const_net(_ctx, want_one=True)
gnd_net = _get_const_net(_ctx, want_one=False)
dp_ports, dp_ffs = _pack_dp16kd_outreg(_ctx, vcc_net, gnd_net)
mul_ab, mul_p, mul_ffs = _pack_mult18x18d_regs(_ctx, vcc_net, gnd_net)
lut_drv, lut_clones = _replicate_high_fanout(_ctx, "LUT4", "Z", max_fanout=64)
ff_drv, ff_clones = _replicate_high_fanout(_ctx, "TRELLIS_FF", "Q", max_fanout=64)
print(
    f"ecp5_pack_regs: DP16KD OUTREG packed {dp_ports} ports ({dp_ffs} FFs absorbed); "
    f"MULT18X18D packed AB={mul_ab}, P={mul_p} ({mul_ffs} FFs absorbed); "
    f"HF-rep LUT4={lut_drv}(+{lut_clones}), FF={ff_drv}(+{ff_clones})"
)
