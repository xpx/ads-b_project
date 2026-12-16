#!/usr/bin/env python3
"""Plot 4-panel live ADS-B coverage (distance/altitude, C/N0 FSPL, 360° polar, map) from CSV logs."""

from __future__ import annotations

import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

DEFAULT_RX_LAT = 57.0086
DEFAULT_RX_LON = 9.9350
DEFAULT_SECTOR_DEG = 1.0
R_EARTH_KM = 6371.0
R_EFF_KM = (4.0 / 3.0) * R_EARTH_KM
FT_PER_KM = 3280.839895013123
EB_N0_OFFSET_DB = 60.0  # 10 * log10(1e6 bit/s) for 1 Mbps Mode-S ES from C_avg/N0


def cpr_nl(lat: float) -> int:
    """Compute ICAO Annex 10 CPR NL(lat) longitude zone count."""
    if abs(lat) >= 87.0:
        return 1
    if abs(lat) == 0.0:
        return 59
    nz = 15.0
    a = 1.0 - math.cos(math.pi / (2.0 * nz))
    b = math.cos(math.radians(abs(lat))) ** 2
    val = 1.0 - a / b
    if val <= -1.0:
        return 1
    if val >= 1.0:
        return 59
    return int(math.floor(2.0 * math.pi / math.acos(val)))


def cpr_global_decode(
    lat_even: int,
    lon_even: int,
    t_even: float,
    lat_odd: int,
    lon_odd: int,
    t_odd: float,
) -> tuple[float, float] | None:
    """Globally decode airborne position from an even/odd CPR frame pair."""
    dlat0 = 360.0 / 60.0
    dlat1 = 360.0 / 59.0
    cpr_lat0 = lat_even / 131072.0
    cpr_lon0 = lon_even / 131072.0
    cpr_lat1 = lat_odd / 131072.0
    cpr_lon1 = lon_odd / 131072.0

    j = math.floor(59.0 * cpr_lat0 - 60.0 * cpr_lat1 + 0.5)
    rlat0 = dlat0 * ((j % 60) + cpr_lat0)
    rlat1 = dlat1 * ((j % 59) + cpr_lat1)
    if rlat0 >= 270.0:
        rlat0 -= 360.0
    if rlat1 >= 270.0:
        rlat1 -= 360.0

    nl0 = cpr_nl(rlat0)
    nl1 = cpr_nl(rlat1)
    if nl0 != nl1:
        return None

    if t_even >= t_odd:
        lat = rlat0
        ni = max(nl0, 1)
        dlon = 360.0 / ni
        m = math.floor(cpr_lon0 * (nl0 - 1) - cpr_lon1 * nl0 + 0.5)
        lon = dlon * ((m % ni) + cpr_lon0)
    else:
        lat = rlat1
        ni = max(nl1 - 1, 1)
        dlon = 360.0 / ni
        m = math.floor(cpr_lon0 * (nl1 - 1) - cpr_lon1 * nl1 + 0.5)
        lon = dlon * ((m % ni) + cpr_lon1)

    if lon >= 180.0:
        lon -= 360.0
    return lat, lon


def cpr_local_decode(
    lat_cpr: int,
    lon_cpr: int,
    is_odd: int,
    ref_lat: float,
    ref_lon: float,
) -> tuple[float, float]:
    """Locally decode airborne CPR position relative to a recent reference fix."""
    dlat = 360.0 / (59.0 if is_odd else 60.0)
    cpr_lat = lat_cpr / 131072.0
    cpr_lon = lon_cpr / 131072.0
    j = math.floor(ref_lat / dlat) + math.floor(0.5 + ((ref_lat % dlat) / dlat) - cpr_lat)
    lat = dlat * (j + cpr_lat)

    nl = cpr_nl(lat) - is_odd
    dlon = 360.0 / nl if nl > 0 else 360.0
    m = math.floor(ref_lon / dlon) + math.floor(0.5 + ((ref_lon % dlon) / dlon) - cpr_lon)
    lon = dlon * (m + cpr_lon)
    return lat, lon


def haversine_km_bearing(lat1: float, lon1: float, lat2: float, lon2: float) -> tuple[float, float]:
    """Return great-circle distance (km) and initial bearing (deg, 0=North clockwise)."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    dist = 2.0 * R_EARTH_KM * math.asin(min(1.0, math.sqrt(a)))
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    brg = (math.degrees(math.atan2(y, x)) + 360.0) % 360.0
    return dist, brg


def decode_airborne_pos_frame(payload_hex: str) -> tuple[int, int, int, int] | None:
    """Parse DF17/DF18 TC 9..18 barometric airborne position frame -> (alt_ft, is_odd, lat_cpr, lon_cpr)."""
    if len(payload_hex) != 28:
        return None
    try:
        b = bytes.fromhex(payload_hex)
    except ValueError:
        return None
    df = (b[0] >> 3) & 0x1F
    if df not in (17, 18):
        return None
    me = b[4:11]
    tc = (me[0] >> 3) & 0x1F
    if not (9 <= tc <= 18):
        return None
    alt_raw = (me[1] << 4) | (me[2] >> 4)
    if alt_raw == 0:
        return None
    q_bit = (alt_raw >> 4) & 1
    if q_bit != 1:
        return None
    n = ((alt_raw >> 5) << 4) | (alt_raw & 0x0F)
    alt_ft = n * 25 - 1000
    if alt_ft < -1000 or alt_ft > 60000:
        return None
    is_odd = (me[2] >> 2) & 1
    lat_cpr = ((me[2] & 0x03) << 15) | (me[3] << 7) | (me[4] >> 1)
    lon_cpr = ((me[4] & 0x01) << 16) | (me[5] << 8) | me[6]
    return alt_ft, is_odd, lat_cpr, lon_cpr


def load_positions(
    csv_paths: list[Path],
    rx_lat: float,
    rx_lon: float,
) -> tuple[list[dict[str, Any]], int]:
    """Read one or more adsb-bladerf CSV logs and decode validated airborne CPR positions."""
    rows: list[tuple[float, str, int, float, str]] = []
    icao_err0_counts: dict[str, int] = defaultdict(int)

    for path in sorted(csv_paths):
        with path.open("r", encoding="utf-8", errors="ignore") as f:
            reader = csv.DictReader(f)
            for row in reader:
                try:
                    unix_s = float(row["unix_s"])
                    icao = row["icao"].strip().lower()
                    err_bits = int(row["err_bits"])
                    cn0 = float(row["cn0_dbhz"])
                    payload = row["payload"].strip().lower()
                except (KeyError, ValueError, TypeError, AttributeError):
                    continue
                if len(payload) != 28 or len(icao) != 6:
                    continue
                if err_bits == 0:
                    icao_err0_counts[icao] += 1
                rows.append((unix_s, icao, err_bits, cn0, payload))

    rows.sort(key=lambda r: r[0])

    # Require at least one err=0 frame per ICAO to reject 2-bit-error false positives
    valid_icaos = {ic for ic, c0 in icao_err0_counts.items() if c0 >= 1}

    last_even: dict[str, tuple[float, int, int]] = {}
    last_odd: dict[str, tuple[float, int, int]] = {}
    last_pos: dict[str, tuple[float, float, float, int]] = {}
    positions: list[dict[str, Any]] = []
    aircraft_set: set[str] = set()

    for unix_s, icao, err_bits, cn0, payload in rows:
        if icao not in valid_icaos:
            continue
        parsed = decode_airborne_pos_frame(payload)
        if parsed is None:
            continue
        alt_ft, is_odd, lat_cpr, lon_cpr = parsed

        if is_odd == 0:
            last_even[icao] = (unix_s, lat_cpr, lon_cpr)
        else:
            last_odd[icao] = (unix_s, lat_cpr, lon_cpr)

        pos: tuple[float, float] | None = None
        if icao in last_even and icao in last_odd:
            te, le, loe = last_even[icao]
            to, lo, loo = last_odd[icao]
            if abs(te - to) <= 10.0:
                pos = cpr_global_decode(le, loe, te, lo, loo, to)

        if pos is None and icao in last_pos:
            tp, rlat, rlon, _ralt = last_pos[icao]
            if 0.0 <= (unix_s - tp) <= 60.0:
                pos = cpr_local_decode(lat_cpr, lon_cpr, is_odd, rlat, rlon)

        if pos is None:
            continue

        lat, lon = pos
        dist_km, brg_deg = haversine_km_bearing(rx_lat, rx_lon, lat, lon)
        if dist_km > 500.0:
            continue

        if icao in last_pos:
            tp, plat, plon, palt = last_pos[icao]
            dt = unix_s - tp
            if 0.0 <= dt <= 120.0:
                step_km, _ = haversine_km_bearing(plat, plon, lat, lon)
                max_step_km = max(15.0, dt * 0.45)
                if step_km > max_step_km:
                    continue
                if dt <= 10.0 and abs(alt_ft - palt) > 6000:
                    continue

        last_pos[icao] = (unix_s, lat, lon, alt_ft)
        aircraft_set.add(icao)
        positions.append(
            {
                "unix_s": unix_s,
                "icao": icao,
                "err_bits": err_bits,
                "cn0": cn0,
                "alt_ft": alt_ft,
                "lat": lat,
                "lon": lon,
                "dist_km": dist_km,
                "brg_deg": brg_deg,
            }
        )

    return positions, len(aircraft_set)


def make_plot(
    positions: list[dict[str, Any]],
    num_aircraft: int,
    out_path: Path,
    rx_lat: float = DEFAULT_RX_LAT,
    rx_lon: float = DEFAULT_RX_LON,
    sector_deg: float = DEFAULT_SECTOR_DEG,
    metric: str = "ebn0",
) -> Path:
    """Render and save the 4-panel range/altitude/signal/polar/map coverage figure."""
    if sector_deg <= 0 or 360.0 % sector_deg != 0:
        raise ValueError(f"sector_deg must evenly divide 360 (got {sector_deg})")
    if metric not in ("ebn0", "cn0"):
        raise ValueError(f"Unsupported metric {metric!r}; expected 'ebn0' or 'cn0'")

    sig_offset = EB_N0_OFFSET_DB if metric == "ebn0" else 0.0
    metric_name = "Eb/N0" if metric == "ebn0" else "C/N0"
    metric_unit = "dB" if metric == "ebn0" else "dB-Hz"
    metric_axis = f"{metric_name} ({metric_unit})"
    sim_knee = 66.4 - sig_offset
    fspl_ref = 110.0 - sig_offset

    dists = np.array([p["dist_km"] for p in positions], dtype=float)
    alts_kft = np.array([p["alt_ft"] / 1000.0 for p in positions], dtype=float)
    sigs = np.array([p["cn0"] - sig_offset for p in positions], dtype=float)
    errs = np.array([p["err_bits"] for p in positions], dtype=int)
    lats = np.array([p["lat"] for p in positions], dtype=float)
    lons = np.array([p["lon"] for p in positions], dtype=float)
    brgs = np.array([p["brg_deg"] for p in positions], dtype=float)

    max_km = float(np.max(dists))
    max_nm = max_km / 1.852
    x_max_km = max(300.0, math.ceil(max_km / 50.0) * 50.0)
    y_max_kft = max(45.0, math.ceil(float(np.max(alts_kft)) / 5.0) * 5.0)

    fig = plt.figure(figsize=(14.5, 9.6), dpi=150)
    fig.suptitle(
        f"bladeRF x115 Live RF Coverage — {len(positions):,} CPR positions across {num_aircraft} aircraft "
        f"(Rx: {rx_lat:.4f}°N, {rx_lon:.4f}°E | Max range: {max_km:.1f} km / {max_nm:.1f} NM)",
        fontsize=12.5,
        fontweight="bold",
        y=0.975,
    )

    gs = fig.add_gridspec(
        2, 2, left=0.055, right=0.96, top=0.92, bottom=0.065, wspace=0.24, hspace=0.30
    )

    # 1. Top-Left: Aircraft Distance vs. Altitude (Colored by Signal Metric)
    ax1 = fig.add_subplot(gs[0, 0])
    vmin_c = max(55.0 - sig_offset, float(np.percentile(sigs, 0.5)))
    vmax_c = min(98.0 - sig_offset, float(np.percentile(sigs, 99.8)))
    sc1 = ax1.scatter(
        dists,
        alts_kft,
        c=sigs,
        cmap="viridis",
        s=7,
        alpha=0.8,
        vmin=vmin_c,
        vmax=vmax_c,
        linewidths=0,
    )
    d_grid = np.linspace(0.0, x_max_km, 400)
    h0_kft = (d_grid**2 / (2.0 * R_EFF_KM)) * FT_PER_KM / 1000.0
    d_rx20 = math.sqrt(2.0 * R_EFF_KM * 0.020)
    h20_kft = np.where(
        d_grid > d_rx20,
        ((d_grid - d_rx20) ** 2 / (2.0 * R_EFF_KM)) * FT_PER_KM / 1000.0,
        0.0,
    )
    ax1.plot(d_grid, h0_kft, "r--", lw=1.3, label="4/3-Earth horizon (h_rx=0 m)")
    ax1.plot(d_grid, h20_kft, "r:", lw=1.3, label="4/3-Earth horizon (h_rx=20 m)")

    for el_deg, ls in ((10.0, ":"), (3.0, ":"), (1.0, "-.")):
        h_el = (
            (d_grid * math.tan(math.radians(el_deg)) + d_grid**2 / (2.0 * R_EFF_KM))
            * FT_PER_KM
            / 1000.0
        )
        ax1.plot(d_grid, h_el, color="gray", ls=ls, lw=0.9, alpha=0.65)
        if el_deg in (10.0, 3.0):
            idx = int(np.argmin(np.abs(h_el - (y_max_kft - 1.8))))
            ax1.text(
                d_grid[idx] - 3.0,
                y_max_kft - 2.0,
                f"{int(el_deg)}°",
                fontsize=8,
                color="gray",
                ha="right",
            )

    ax1.set_xlim(0, x_max_km)
    ax1.set_ylim(0, y_max_kft)
    ax1.set_xlabel("Great-Circle Distance (km)")
    ax1.set_ylabel("Barometric Altitude (×1,000 ft)")
    ax1.set_title(f"Aircraft Distance vs. Altitude (Colored by {metric_name})")
    ax1.grid(True, alpha=0.25)
    ax1.legend(loc="lower right", fontsize=8.5, framealpha=0.9)
    cb1 = fig.colorbar(sc1, ax=ax1, pad=0.02)
    cb1.set_label(metric_axis)

    # 2. Top-Right: Distance vs. Signal Metric (Free-Space Path Loss & Sensitivity Floor)
    ax2 = fig.add_subplot(gs[0, 1])
    for err_val, color, lbl, zord in (
        (2, "tab:red", "err=2", 2),
        (1, "tab:orange", "err=1", 3),
        (0, "tab:green", "err=0", 4),
    ):
        mask = errs == err_val
        if np.any(mask):
            ax2.scatter(
                dists[mask],
                sigs[mask],
                s=8,
                alpha=0.35,
                color=color,
                label=lbl,
                linewidths=0,
                zorder=zord,
            )

    d_fspl = np.linspace(5.0, x_max_km, 400)
    fspl_sig = fspl_ref - 20.0 * np.log10(d_fspl)
    ax2.plot(
        d_fspl,
        fspl_sig,
        "k--",
        lw=1.4,
        label=f"1/R² FSPL slope (ref {fspl_ref:.0f} {metric_unit}@1km)",
        zorder=5,
    )
    ax2.axhline(
        sim_knee,
        color="tab:blue",
        ls=":",
        lw=1.3,
        label=f"Sim 50% knee ({sim_knee:.1f} {metric_unit})",
        zorder=5,
    )
    ax2.set_xlim(0, x_max_km)
    ymin_c = min(58.0 - sig_offset, math.floor(float(np.min(sigs)) - 1.0))
    ymax_c = max(97.0 - sig_offset, math.ceil(float(np.max(sigs)) + 1.0))
    ax2.set_ylim(ymin_c, ymax_c)
    ax2.set_xlabel("Great-Circle Distance (km)")
    ax2.set_ylabel(metric_axis)
    ax2.set_title(f"Distance vs. {metric_name} (Free-Space Path Loss & Sensitivity Floor)")
    ax2.grid(True, alpha=0.25)
    leg2 = ax2.legend(loc="upper right", fontsize=8.5, framealpha=0.9)
    for lh in leg2.legend_handles[:3]:
        if lh is not None:
            lh.set_alpha(0.9)

    # 3. Bottom-Left: 360° Polar Coverage (km, colored by altitude)
    ax3 = fig.add_subplot(gs[1, 0], projection="polar")
    ax3.set_theta_zero_location("N")
    ax3.set_theta_direction(-1)
    ax3.set_thetagrids(
        [0, 45, 90, 135, 180, 225, 270, 315],
        labels=["N", "NE", "E", "SE", "S", "SW", "W", "NW"],
    )
    theta_rad = np.radians(brgs)
    alt_vmin, alt_vmax = 0.0, max(42.0, float(np.percentile(alts_kft, 99.9)))
    ax3.scatter(
        theta_rad,
        dists,
        c=alts_kft,
        cmap="plasma",
        s=6,
        alpha=0.75,
        vmin=alt_vmin,
        vmax=alt_vmax,
        linewidths=0,
    )

    n_sec = int(round(360.0 / sector_deg))
    sec_max = np.zeros(n_sec, dtype=float)
    sec_idx = (np.floor(brgs / sector_deg).astype(int)) % n_sec
    for i in range(n_sec):
        m = sec_idx == i
        if np.any(m):
            sec_max[i] = float(np.max(dists[m]))
    sec_angles = np.radians(np.arange(n_sec) * sector_deg + 0.5 * sector_deg)
    sec_angles_closed = np.append(sec_angles, sec_angles[0])
    sec_max_closed = np.append(sec_max, sec_max[0])
    sec_lbl = f"{int(sector_deg)}" if sector_deg.is_integer() else f"{sector_deg:g}"
    ax3.plot(
        sec_angles_closed,
        sec_max_closed,
        color="tab:red",
        lw=1.1 if n_sec >= 180 else 1.6,
        label=f"Max range ({sec_lbl}° sectors)",
    )
    ax3.fill(sec_angles_closed, sec_max_closed, color="tab:red", alpha=0.08)

    r_lim = max(285.0, math.ceil((max_km + 15.0) / 10.0) * 10.0)
    ax3.set_ylim(0, r_lim)
    ax3.set_yticks(np.arange(50, int(r_lim - 10), 50))
    ax3.set_title("360° Polar Coverage (km, colored by altitude)", pad=14)
    ax3.legend(loc="lower right", bbox_to_anchor=(1.25, -0.05), fontsize=8.5, framealpha=0.9)

    # 4. Bottom-Right: Decoded Aircraft Tracks & Range Rings
    ax4 = fig.add_subplot(gs[1, 1])
    sc4 = ax4.scatter(
        lons,
        lats,
        c=alts_kft,
        cmap="plasma",
        s=6,
        alpha=0.8,
        vmin=alt_vmin,
        vmax=alt_vmax,
        linewidths=0,
        zorder=3,
    )

    ring_angles = np.linspace(0.0, 2.0 * math.pi, 360)
    cos_rx = math.cos(math.radians(rx_lat))
    max_ring = int(x_max_km)
    for r_km in range(50, max_ring + 1, 50):
        dlat_deg = (r_km / R_EARTH_KM) * (180.0 / math.pi)
        dlon_deg = dlat_deg / cos_rx
        ax4.plot(
            rx_lon + dlon_deg * np.sin(ring_angles),
            rx_lat + dlat_deg * np.cos(ring_angles),
            color="gray",
            ls=":",
            lw=0.8,
            alpha=0.55,
            zorder=1,
        )
        ax4.text(
            rx_lon,
            rx_lat + dlat_deg,
            f"{r_km} km",
            fontsize=7,
            color="gray",
            ha="center",
            va="bottom",
            alpha=0.85,
        )

    ax4.scatter(
        [rx_lon],
        [rx_lat],
        marker="*",
        s=160,
        color="tab:red",
        edgecolors="black",
        linewidths=0.7,
        label=f"Receiver ({rx_lat:.2f}°N, {rx_lon:.2f}°E)",
        zorder=6,
    )

    span_km = max(315.0, max_km * 1.15)
    dlat_span = (span_km / R_EARTH_KM) * (180.0 / math.pi)
    dlon_span = dlat_span / cos_rx
    ax4.set_xlim(rx_lon - dlon_span, rx_lon + dlon_span)
    ax4.set_ylim(rx_lat - dlat_span, rx_lat + dlat_span)
    ax4.set_aspect(1.0 / cos_rx)
    ax4.set_xlabel("Longitude (°E)")
    ax4.set_ylabel("Latitude (°N)")
    ax4.set_title("Decoded Aircraft Tracks & Range Rings")
    ax4.grid(True, alpha=0.25)
    ax4.legend(loc="lower right", fontsize=8.5, framealpha=0.9)
    cb4 = fig.colorbar(sc4, ax=ax4, pad=0.02)
    cb4.set_label("Altitude (×1,000 ft)")

    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    return out_path


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Plot 4-panel ADS-B range/altitude/C/N0/polar/map coverage from adsb-bladerf CSV logs."
    )
    p.add_argument(
        "csvs",
        nargs="+",
        type=Path,
        help="One or more CSV log files written by `adsb-bladerf run/rf --csv`",
    )
    p.add_argument(
        "--out",
        type=Path,
        default=Path("logs/rf_adsb_all_range_alt.png"),
        help="Output PNG path (default: logs/rf_adsb_all_range_alt.png)",
    )
    p.add_argument(
        "--rx-lat",
        type=float,
        default=DEFAULT_RX_LAT,
        help=f"Receiver latitude in degrees North (default: {DEFAULT_RX_LAT})",
    )
    p.add_argument(
        "--rx-lon",
        type=float,
        default=DEFAULT_RX_LON,
        help=f"Receiver longitude in degrees East (default: {DEFAULT_RX_LON})",
    )
    p.add_argument(
        "--sector-deg",
        type=float,
        default=DEFAULT_SECTOR_DEG,
        help=f"Polar max-range azimuth sector width in degrees (default: {DEFAULT_SECTOR_DEG:g})",
    )
    p.add_argument(
        "--metric",
        choices=("ebn0", "cn0"),
        default="ebn0",
        help="Signal quality metric to plot: ebn0 (dB, default) or cn0 (dB-Hz)",
    )
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    positions, n_ac = load_positions(args.csvs, args.rx_lat, args.rx_lon)
    if not positions:
        raise SystemExit("No valid CPR positions decoded.")
    dists = [x["dist_km"] for x in positions]
    alts = [x["alt_ft"] for x in positions]
    print(
        f"Decoded {len(positions):,} CPR positions across {n_ac} aircraft "
        f"(max range: {max(dists):.1f} km / {max(dists) / 1.852:.1f} NM, "
        f"max alt: {max(alts):,} ft)"
    )
    make_plot(
        positions,
        n_ac,
        args.out,
        rx_lat=args.rx_lat,
        rx_lon=args.rx_lon,
        sector_deg=args.sector_deg,
        metric=args.metric,
    )
    print(f"Saved: {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
