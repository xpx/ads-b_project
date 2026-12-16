"""Stock libbladeRF ctypes driver + expansion_gpio CSR mailbox controller for bladeRF 1.0 x115."""

from __future__ import annotations

import ctypes
import ctypes.util
import gzip
import importlib.resources
import os
import shutil
import tempfile
from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path
from typing import Any, Protocol

SHELL_ID_MAGIC = 0x42524631       # "BRF1"
ADSB_CORE_BUILD_ID = 0x41445342   # "ADSB"
MAILBOX_MAGIC_BYTE = 0xAD

BUNDLED_BITSTREAM_NAME = "adsb_more1090x115.rbf.gz"
BITSTREAM_ENV_VAR = "ADSB_BLADERF_BITSTREAM"
DEFAULT_LOCAL_BITSTREAM_REL = Path("build/bladerf_x115/out/adsb_more1090x115.rbf")

# CSR Banks
BANK_CORE = 0x00
BANK_SHELL = 0x01

# Bank 0x00 (AdsbRxCore s_axil_ctrl) byte addresses
CORE_REG_CTRL = 0x00
CORE_REG_DC_CFG = 0x04
CORE_REG_BAND_CFG = 0x08
CORE_REG_DET_CFG = 0x0C
CORE_REG_SPUR_CFG = 0x10
CORE_REG_DEC_CFG = 0x14
CORE_REG_LO_OFFSET_Q1_31 = 0x18
CORE_REG_STATUS_FLAGS = 0x20
CORE_REG_CNT_TRIG_RX = 0x24
CORE_REG_CNT_TRIG_SERVED = 0x28
CORE_REG_CNT_DROP_FIFO = 0x2C
CORE_REG_CNT_DROP_STALE = 0x30
CORE_REG_CNT_RING_OVERRUN = 0x34
CORE_REG_CNT_FRAMES_OUT = 0x38
CORE_REG_CNT_FRAME_DROP = 0x3C
CORE_REG_SAMPLE_CNT_LO = 0x40
CORE_REG_SAMPLE_CNT_HI = 0x44
CORE_REG_NOISE_FLOOR_LO = 0x48
CORE_REG_NOISE_FLOOR_HI = 0x4C
CORE_REG_CAPS = 0x78
CORE_REG_BUILD_ID = 0x7C

# Bank 0x01 (bladeRF x115 Shell CSRs) byte addresses
SHELL_REG_ID = 0x00
SHELL_REG_CTRL = 0x04
SHELL_REG_SIGMF_PACE = 0x08
SHELL_REG_FLUSH_CFG = 0x0C
SHELL_REG_HB_PERIOD = 0x10
SHELL_REG_STATUS = 0x14
SHELL_REG_CNT_RF_SAMPLES = 0x18
SHELL_REG_CNT_SIGMF_SAMPLES = 0x1C
SHELL_REG_CNT_RF_OVF = 0x20
SHELL_REG_CNT_PKT_SENT = 0x24
SHELL_REG_CNT_PKT_DROP = 0x28
SHELL_REG_CNT_HB_SENT = 0x2C
SHELL_REG_CNT_IQ_BLK_SENT = 0x30
SHELL_REG_CNT_IQ_DROP = 0x34

# libbladeRF constants (bladerf1 / libbladeRF 2.x ABI)
BLADERF_CHANNEL_RX0 = 0x0
BLADERF_CHANNEL_TX0 = 0x1
BLADERF_RX_X1 = 0
BLADERF_TX_X1 = 1
BLADERF_FORMAT_SC16_Q11 = 0
BLADERF_GAIN_MGC = 2

# libusb per-transfer RX timeout passed to bladerf_sync_config().
# Must exceed num_xfers * heartbeat_period (~4 * 252 ms = 1,008 ms during quiet sky)
# with ample margin because libbladeRF permanently shuts down the async RX stream
# on the very first LIBUSB_TRANSFER_TIMED_OUT.
RX_STREAM_TIMEOUT_MS = 10_000


class RxMode(IntEnum):
    RAW_IQ_PASSTHROUGH = 0
    ADSB_RF_LIVE = 1
    ADSB_SIGMF_REPLAY = 2


class IqTapMode(IntEnum):
    OFF = 0
    CONTINUOUS = 1
    SNAPSHOT = 2
    ON_FRAME = 3


IQ_TAP_MODE_NAMES: dict[str, IqTapMode] = {
    "off": IqTapMode.OFF,
    "continuous": IqTapMode.CONTINUOUS,
    "snapshot": IqTapMode.SNAPSHOT,
    "on-frame": IqTapMode.ON_FRAME,
}


class DdcMixMode(IntEnum):
    ZERO_HZ = 0
    PLUS_FS_OVER_4 = 1   # Shifts -4.0 MHz (LO=1094.0 MHz) to 0 Hz
    MINUS_FS_OVER_4 = 2  # Shifts +4.0 MHz (LO=1086.0 MHz) to 0 Hz


@dataclass(frozen=True)
class LoProfile:
    """Coordinated LMS6002D + Shell DDC + AdsbRxCore CSR preset."""

    name: str
    lo_freq_hz: int
    adc_sample_rate_hz: int
    lms_bandwidth_hz: int
    ddc_enable: bool
    ddc_mix_mode: DdcMixMode
    pre_dc_en: bool
    core_lo_offset_hz: float
    core_enable_dc_blocker: bool
    core_enable_dc_notch: bool

    @property
    def core_lo_offset_bin(self) -> int:
        return int(round(self.core_lo_offset_hz / (8_000_000.0 / 1792.0)))

    @property
    def core_lo_offset_q1_31(self) -> int:
        return int(round((self.core_lo_offset_hz / 8_000_000.0) * (1 << 31)))


LO_PROFILES: dict[str, LoProfile] = {
    "+500k": LoProfile(
        name="+500k",
        lo_freq_hz=1_090_500_000,
        adc_sample_rate_hz=16_000_000,
        lms_bandwidth_hz=7_000_000,
        ddc_enable=True,
        ddc_mix_mode=DdcMixMode.ZERO_HZ,
        pre_dc_en=False,
        core_lo_offset_hz=500_000.0,
        core_enable_dc_blocker=True,
        core_enable_dc_notch=True,
    ),
    "+4m": LoProfile(
        name="+4m",
        lo_freq_hz=1_094_000_000,
        adc_sample_rate_hz=16_000_000,
        lms_bandwidth_hz=14_000_000,
        ddc_enable=True,
        ddc_mix_mode=DdcMixMode.PLUS_FS_OVER_4,
        pre_dc_en=True,
        core_lo_offset_hz=0.0,
        core_enable_dc_blocker=False,
        core_enable_dc_notch=False,
    ),
    "-4m": LoProfile(
        name="-4m",
        lo_freq_hz=1_086_000_000,
        adc_sample_rate_hz=16_000_000,
        lms_bandwidth_hz=14_000_000,
        ddc_enable=True,
        ddc_mix_mode=DdcMixMode.MINUS_FS_OVER_4,
        pre_dc_en=True,
        core_lo_offset_hz=0.0,
        core_enable_dc_blocker=False,
        core_enable_dc_notch=False,
    ),
    "direct8m": LoProfile(
        name="direct8m",
        lo_freq_hz=1_090_500_000,
        adc_sample_rate_hz=8_000_000,
        lms_bandwidth_hz=7_000_000,
        ddc_enable=False,
        ddc_mix_mode=DdcMixMode.ZERO_HZ,
        pre_dc_en=False,
        core_lo_offset_hz=500_000.0,
        core_enable_dc_blocker=True,
        core_enable_dc_notch=True,
    ),
}


class BladeRfError(RuntimeError):
    """Error raised when a libbladeRF call returns a non-zero status code."""


@contextmanager
def open_bitstream_file(path: Path) -> Iterator[Path]:
    """Yield a readable uncompressed .rbf path, transparently decompressing .gz files."""
    if not path.is_file():
        raise BladeRfError(f"FPGA bitstream file not found: {path}")
    if path.suffix.lower() != ".gz":
        yield path
        return
    tmp_path: Path | None = None
    try:
        with (
            gzip.open(path, "rb") as src,
            tempfile.NamedTemporaryFile(suffix=".rbf", delete=False) as dst,
        ):
            tmp_path = Path(dst.name)
            shutil.copyfileobj(src, dst)
        yield tmp_path
    finally:
        if tmp_path is not None:
            tmp_path.unlink(missing_ok=True)


@contextmanager
def resolve_default_bitstream(
    explicit_path: Path | None = None,
    *,
    local_build_path: Path | None = None,
) -> Iterator[tuple[Path, str]]:
    """Resolve the bladeRF x115 bitstream path in priority order.

    1. Explicit CLI ``--bitstream`` path
    2. ``ADSB_BLADERF_BITSTREAM`` environment variable
    3. Local Quartus build output ``build/bladerf_x115/out/adsb_more1090x115.rbf``
    4. Bundled package bitstream ``sw/bladerf_adsb/bitstreams/adsb_more1090x115.rbf.gz``
    """
    if explicit_path is not None:
        if not explicit_path.is_file():
            raise BladeRfError(f"Specified FPGA bitstream not found: {explicit_path}")
        yield explicit_path, str(explicit_path)
        return

    env_val = os.environ.get(BITSTREAM_ENV_VAR, "").strip()
    if env_val:
        env_path = Path(env_val)
        if not env_path.is_file():
            raise BladeRfError(
                f"FPGA bitstream from {BITSTREAM_ENV_VAR} not found: {env_path}"
            )
        yield env_path, f"{env_path} ({BITSTREAM_ENV_VAR})"
        return

    local_cand = (
        local_build_path
        if local_build_path is not None
        else Path(__file__).resolve().parents[2] / DEFAULT_LOCAL_BITSTREAM_REL
    )
    if local_cand.is_file():
        yield local_cand, str(local_cand)
        return

    try:
        res = importlib.resources.files("sw.bladerf_adsb.bitstreams").joinpath(
            BUNDLED_BITSTREAM_NAME
        )
    except ModuleNotFoundError as exc:
        raise BladeRfError(
            "No FPGA bitstream found (no local build output and bundled bitstreams package missing)."
        ) from exc

    if not res.is_file():
        raise BladeRfError(
            f"Bundled FPGA bitstream {BUNDLED_BITSTREAM_NAME!r} not found in package."
        )
    with importlib.resources.as_file(res) as bundled_path:
        yield bundled_path, f"bundled:{BUNDLED_BITSTREAM_NAME}"


class BladeRfBackend(Protocol):
    """Abstract libbladeRF interface (implemented by CtypesBladeRfBackend and test mocks)."""

    def open(self, device_spec: str | None = None) -> None: ...
    def close(self) -> None: ...
    def is_fpga_configured(self) -> bool: ...
    def load_fpga(self, rbf_path: Path) -> None: ...
    def set_frequency(self, channel: int, freq_hz: int) -> None: ...
    def set_sample_rate(self, channel: int, rate_hz: int) -> int: ...
    def set_bandwidth(self, channel: int, bw_hz: int) -> int: ...
    def set_gain_mode(self, channel: int, mode: int) -> None: ...
    def set_gain(self, channel: int, gain_db: int) -> None: ...
    def expansion_gpio_dir_read(self) -> int: ...
    def expansion_gpio_dir_write(self, val: int) -> None: ...
    def expansion_gpio_read(self) -> int: ...
    def expansion_gpio_write(self, val: int) -> None: ...
    def sync_config(
        self,
        layout: int,
        fmt: int,
        num_buffers: int,
        buffer_size: int,
        num_transfers: int,
        stream_timeout_ms: int,
    ) -> None: ...
    def enable_module(self, channel: int, enable: bool) -> None: ...
    def sync_rx(self, num_samples: int, timeout_ms: int = 1000) -> bytes: ...
    def sync_tx(self, samples_bytes: bytes, timeout_ms: int = 5000) -> None: ...
    def device_info(self) -> dict[str, Any]: ...


class CtypesBladeRfBackend:
    """Zero-compilation ctypes wrapper over stock system libbladeRF."""

    def __init__(self, lib_path: str | None = None) -> None:
        candidates: list[str] = []
        if lib_path:
            candidates.append(lib_path)
        env_lib = os.environ.get("BLADERF_LIB_PATH")
        if env_lib:
            candidates.append(env_lib)
        sys_lib = ctypes.util.find_library("bladeRF")
        if sys_lib:
            candidates.append(sys_lib)
        candidates.append("libbladeRF.so.2")
        local_built = (
            Path(__file__).resolve().parents[2]
            / "build"
            / "bladerf_x115"
            / "libbladerf_build"
            / "output"
            / "libbladeRF.so.2"
        )
        if local_built.is_file():
            candidates.append(str(local_built))

        last_exc: OSError | None = None
        self._lib = None
        self._resolved_lib = candidates[0]
        for cand in candidates:
            try:
                self._lib = ctypes.CDLL(cand)
                self._resolved_lib = cand
                break
            except OSError as exc:
                last_exc = exc
        if self._lib is None:
            raise BladeRfError(
                f"Could not load libbladeRF (tried {candidates!r}). "
                "Install libbladeRF or set BLADERF_LIB_PATH."
            ) from last_exc
        self._dev = ctypes.c_void_p(0)
        self._bind_prototypes()

    def _bind_prototypes(self) -> None:
        L = self._lib
        L.bladerf_strerror.argtypes = [ctypes.c_int]
        L.bladerf_strerror.restype = ctypes.c_char_p

        L.bladerf_open.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_char_p]
        L.bladerf_open.restype = ctypes.c_int

        L.bladerf_close.argtypes = [ctypes.c_void_p]
        L.bladerf_close.restype = None

        L.bladerf_load_fpga.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
        L.bladerf_load_fpga.restype = ctypes.c_int

        if hasattr(L, "bladerf_is_fpga_configured"):
            L.bladerf_is_fpga_configured.argtypes = [ctypes.c_void_p]
            L.bladerf_is_fpga_configured.restype = ctypes.c_int

        L.bladerf_set_frequency.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_uint64]
        L.bladerf_set_frequency.restype = ctypes.c_int

        L.bladerf_set_sample_rate.argtypes = [
            ctypes.c_void_p,
            ctypes.c_int,
            ctypes.c_uint,
            ctypes.POINTER(ctypes.c_uint),
        ]
        L.bladerf_set_sample_rate.restype = ctypes.c_int

        L.bladerf_set_bandwidth.argtypes = [
            ctypes.c_void_p,
            ctypes.c_int,
            ctypes.c_uint,
            ctypes.POINTER(ctypes.c_uint),
        ]
        L.bladerf_set_bandwidth.restype = ctypes.c_int

        L.bladerf_set_gain_mode.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
        L.bladerf_set_gain_mode.restype = ctypes.c_int

        L.bladerf_set_gain.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
        L.bladerf_set_gain.restype = ctypes.c_int

        L.bladerf_expansion_gpio_dir_read.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_uint32),
        ]
        L.bladerf_expansion_gpio_dir_read.restype = ctypes.c_int

        L.bladerf_expansion_gpio_dir_write.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        L.bladerf_expansion_gpio_dir_write.restype = ctypes.c_int

        L.bladerf_expansion_gpio_read.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_uint32),
        ]
        L.bladerf_expansion_gpio_read.restype = ctypes.c_int

        L.bladerf_expansion_gpio_write.argtypes = [ctypes.c_void_p, ctypes.c_uint32]
        L.bladerf_expansion_gpio_write.restype = ctypes.c_int

        L.bladerf_sync_config.argtypes = [
            ctypes.c_void_p,
            ctypes.c_int,
            ctypes.c_int,
            ctypes.c_uint,
            ctypes.c_uint,
            ctypes.c_uint,
            ctypes.c_uint,
        ]
        L.bladerf_sync_config.restype = ctypes.c_int

        L.bladerf_enable_module.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_bool]
        L.bladerf_enable_module.restype = ctypes.c_int

        L.bladerf_sync_rx.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_uint,
            ctypes.c_void_p,
            ctypes.c_uint,
        ]
        L.bladerf_sync_rx.restype = ctypes.c_int

        L.bladerf_sync_tx.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_uint,
            ctypes.c_void_p,
            ctypes.c_uint,
        ]
        L.bladerf_sync_tx.restype = ctypes.c_int

        if hasattr(L, "bladerf_get_serial"):
            L.bladerf_get_serial.argtypes = [ctypes.c_void_p, ctypes.c_char_p]
            L.bladerf_get_serial.restype = ctypes.c_int
        if hasattr(L, "bladerf_get_board_name"):
            L.bladerf_get_board_name.argtypes = [ctypes.c_void_p]
            L.bladerf_get_board_name.restype = ctypes.c_char_p
        if hasattr(L, "bladerf_get_fpga_size"):
            L.bladerf_get_fpga_size.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_int)]
            L.bladerf_get_fpga_size.restype = ctypes.c_int
        if hasattr(L, "bladerf_device_speed"):
            L.bladerf_device_speed.argtypes = [ctypes.c_void_p]
            L.bladerf_device_speed.restype = ctypes.c_int

    def _check(self, rc: int, fn: str) -> None:
        if rc != 0:
            msg = self._lib.bladerf_strerror(rc)
            decoded = msg.decode("utf-8", errors="replace") if msg else f"code {rc}"
            raise BladeRfError(f"{fn} failed ({rc}): {decoded}")

    def open(self, device_spec: str | None = None) -> None:
        spec_b = device_spec.encode("utf-8") if device_spec else None
        self._check(self._lib.bladerf_open(ctypes.byref(self._dev), spec_b), "bladerf_open")

    def close(self) -> None:
        if self._dev.value:
            self._lib.bladerf_close(self._dev)
            self._dev = ctypes.c_void_p(0)

    def is_fpga_configured(self) -> bool:
        if not hasattr(self._lib, "bladerf_is_fpga_configured"):
            return True
        rc = int(self._lib.bladerf_is_fpga_configured(self._dev))
        if rc < 0:
            self._check(rc, "bladerf_is_fpga_configured")
        return rc > 0

    def load_fpga(self, rbf_path: Path) -> None:
        with open_bitstream_file(rbf_path) as plain_rbf:
            self._check(
                self._lib.bladerf_load_fpga(self._dev, str(plain_rbf).encode("utf-8")),
                "bladerf_load_fpga",
            )

    def set_frequency(self, channel: int, freq_hz: int) -> None:
        self._check(
            self._lib.bladerf_set_frequency(self._dev, channel, int(freq_hz)),
            "bladerf_set_frequency",
        )

    def set_sample_rate(self, channel: int, rate_hz: int) -> int:
        actual = ctypes.c_uint(0)
        self._check(
            self._lib.bladerf_set_sample_rate(
                self._dev, channel, int(rate_hz), ctypes.byref(actual)
            ),
            "bladerf_set_sample_rate",
        )
        return int(actual.value)

    def set_bandwidth(self, channel: int, bw_hz: int) -> int:
        actual = ctypes.c_uint(0)
        self._check(
            self._lib.bladerf_set_bandwidth(
                self._dev, channel, int(bw_hz), ctypes.byref(actual)
            ),
            "bladerf_set_bandwidth",
        )
        return int(actual.value)

    def set_gain_mode(self, channel: int, mode: int) -> None:
        self._check(
            self._lib.bladerf_set_gain_mode(self._dev, channel, int(mode)),
            "bladerf_set_gain_mode",
        )

    def set_gain(self, channel: int, gain_db: int) -> None:
        self._check(
            self._lib.bladerf_set_gain(self._dev, channel, int(gain_db)),
            "bladerf_set_gain",
        )

    def expansion_gpio_dir_read(self) -> int:
        val = ctypes.c_uint32(0)
        self._check(
            self._lib.bladerf_expansion_gpio_dir_read(self._dev, ctypes.byref(val)),
            "bladerf_expansion_gpio_dir_read",
        )
        return int(val.value)

    def expansion_gpio_dir_write(self, val: int) -> None:
        self._check(
            self._lib.bladerf_expansion_gpio_dir_write(self._dev, int(val) & 0xFFFFFFFF),
            "bladerf_expansion_gpio_dir_write",
        )

    def expansion_gpio_read(self) -> int:
        val = ctypes.c_uint32(0)
        self._check(
            self._lib.bladerf_expansion_gpio_read(self._dev, ctypes.byref(val)),
            "bladerf_expansion_gpio_read",
        )
        return int(val.value)

    def expansion_gpio_write(self, val: int) -> None:
        self._check(
            self._lib.bladerf_expansion_gpio_write(self._dev, int(val) & 0xFFFFFFFF),
            "bladerf_expansion_gpio_write",
        )

    def sync_config(
        self,
        layout: int,
        fmt: int,
        num_buffers: int,
        buffer_size: int,
        num_transfers: int,
        stream_timeout_ms: int,
    ) -> None:
        self._check(
            self._lib.bladerf_sync_config(
                self._dev,
                int(layout),
                int(fmt),
                int(num_buffers),
                int(buffer_size),
                int(num_transfers),
                int(stream_timeout_ms),
            ),
            "bladerf_sync_config",
        )

    def enable_module(self, channel: int, enable: bool) -> None:
        self._check(
            self._lib.bladerf_enable_module(self._dev, int(channel), bool(enable)),
            "bladerf_enable_module",
        )

    def sync_rx(self, num_samples: int, timeout_ms: int = 1000) -> bytes:
        buf = ctypes.create_string_buffer(num_samples * 4)
        self._check(
            self._lib.bladerf_sync_rx(
                self._dev, buf, int(num_samples), None, int(timeout_ms)
            ),
            "bladerf_sync_rx",
        )
        return buf.raw

    def sync_tx(self, samples_bytes: bytes, timeout_ms: int = 5000) -> None:
        if len(samples_bytes) % 4 != 0:
            raise ValueError("samples_bytes length must be a multiple of 4 (ci16_le)")
        num_samples = len(samples_bytes) // 4
        buf = ctypes.create_string_buffer(samples_bytes, len(samples_bytes))
        self._check(
            self._lib.bladerf_sync_tx(
                self._dev, buf, int(num_samples), None, int(timeout_ms)
            ),
            "bladerf_sync_tx",
        )

    def device_info(self) -> dict[str, Any]:
        """Query physical bladeRF hardware identity directly from libbladeRF."""
        info: dict[str, Any] = {
            "backend": "libbladeRF",
            "library": self._resolved_lib,
        }
        if not self._dev.value:
            return info
        if hasattr(self._lib, "bladerf_get_board_name"):
            raw_name = self._lib.bladerf_get_board_name(self._dev)
            if raw_name:
                info["board_name"] = raw_name.decode("utf-8", errors="replace")
        if hasattr(self._lib, "bladerf_get_serial"):
            serial_buf = ctypes.create_string_buffer(64)
            if self._lib.bladerf_get_serial(self._dev, serial_buf) == 0:
                info["serial"] = serial_buf.value.decode("utf-8", errors="replace")
        if hasattr(self._lib, "bladerf_get_fpga_size"):
            fpga_size = ctypes.c_int(0)
            if self._lib.bladerf_get_fpga_size(self._dev, ctypes.byref(fpga_size)) == 0:
                info["fpga_size_kle"] = int(fpga_size.value)
        if hasattr(self._lib, "bladerf_device_speed"):
            spd = int(self._lib.bladerf_device_speed(self._dev))
            speed_names = {0: "UNKNOWN", 1: "HIGH_SPEED", 2: "SUPER_SPEED"}
            info["usb_speed"] = speed_names.get(spd, f"CODE_{spd}")
        return info


class AdsbBladeRfController:
    """High-level runtime controller over expansion_gpio CSR mailbox + LMS6002D RF presets."""

    def __init__(self, backend: BladeRfBackend) -> None:
        self.backend = backend
        self._toggle: int | None = None

    def _next_toggle(self) -> int:
        if self._toggle is None:
            # Read existing dir register so reconnecting never misses the first edge
            cur_dir = self.backend.expansion_gpio_dir_read()
            self._toggle = (cur_dir >> 22) & 1
        self._toggle ^= 1
        return self._toggle

    def _mailbox_cmd(self, is_write: bool, bank: int, byte_addr: int) -> int:
        tog = self._next_toggle()
        return (
            (MAILBOX_MAGIC_BYTE << 24)
            | ((1 if is_write else 0) << 23)
            | (tog << 22)
            | ((bank & 0xFF) << 8)
            | (byte_addr & 0xFC)
        )

    def csr_write(self, bank: int, byte_addr: int, value: int) -> None:
        self.backend.expansion_gpio_write(int(value) & 0xFFFFFFFF)
        self.backend.expansion_gpio_dir_write(self._mailbox_cmd(True, bank, byte_addr))

    def csr_read(self, bank: int, byte_addr: int) -> int:
        self.backend.expansion_gpio_dir_write(self._mailbox_cmd(False, bank, byte_addr))
        return self.backend.expansion_gpio_read() & 0xFFFFFFFF

    def verify_fpga_ids(self) -> dict[str, Any]:
        shell_id = self.csr_read(BANK_SHELL, SHELL_REG_ID)
        core_id = self.csr_read(BANK_CORE, CORE_REG_BUILD_ID)
        status = self.csr_read(BANK_SHELL, SHELL_REG_STATUS)
        if shell_id != SHELL_ID_MAGIC:
            raise BladeRfError(
                f"Unexpected SHELL_ID: 0x{shell_id:08X} (expected 0x{SHELL_ID_MAGIC:08X})"
            )
        if core_id != ADSB_CORE_BUILD_ID:
            raise BladeRfError(
                f"Unexpected AdsbRxCore BUILD_ID: 0x{core_id:08X} (expected 0x{ADSB_CORE_BUILD_ID:08X})"
            )
        return {
            "shell_id": f"0x{shell_id:08x}",
            "core_build_id": f"0x{core_id:08x}",
            "pll_locked": bool(status & 1),
            "active_mode": (status >> 2) & 0x3,
            "usb_speed_hs": bool((status >> 6) & 1),
        }

    def load_bitstream(
        self,
        bitstream: Path | None = None,
        *,
        local_build_path: Path | None = None,
    ) -> dict[str, Any]:
        """Resolve, load, and verify the bladeRF x115 ADS-B FPGA bitstream."""
        with (
            resolve_default_bitstream(bitstream, local_build_path=local_build_path) as (
                resolved_path,
                source_desc,
            ),
            open_bitstream_file(resolved_path) as plain_rbf,
        ):
            self.backend.load_fpga(plain_rbf)
        self._toggle = None
        ids = self.verify_fpga_ids()
        return {"loaded": True, "bitstream": source_desc, **ids}

    def ensure_fpga_loaded(
        self,
        *,
        bitstream: Path | None = None,
        auto_load: bool = True,
        force_reload: bool = False,
        local_build_path: Path | None = None,
    ) -> dict[str, Any]:
        """Verify the ADS-B FPGA image is loaded, auto-loading if unconfigured or mismatched."""
        if force_reload:
            return self.load_bitstream(bitstream, local_build_path=local_build_path)

        verify_err: BladeRfError | None = None
        configured = bool(self.backend.is_fpga_configured())
        if configured:
            try:
                ids = self.verify_fpga_ids()
                if ids.get("pll_locked", False):
                    return {"loaded": False, "bitstream": None, **ids}
                verify_err = BladeRfError("bladeRF FPGA 128 MHz PLL is not locked")
            except BladeRfError as exc:
                verify_err = exc

        if not auto_load:
            if verify_err is not None:
                raise verify_err
            raise BladeRfError(
                "bladeRF FPGA is not configured (omit --no-auto-load or run `adsb-bladerf load`)."
            )

        return self.load_bitstream(bitstream, local_build_path=local_build_path)

    def set_mode(
        self,
        mode: str | RxMode,
        *,
        ddc_enable: bool | None = None,
        ddc_mix_mode: DdcMixMode | None = None,
        pre_dc_en: bool | None = None,
        rf_lshift: int | None = None,
        sigmf_lshift: int | None = None,
        hb_enable: bool | None = None,
        force_reset: bool = True,
    ) -> None:
        if isinstance(mode, str):
            mode_map = {
                "raw": RxMode.RAW_IQ_PASSTHROUGH,
                "rf": RxMode.ADSB_RF_LIVE,
                "sigmf": RxMode.ADSB_SIGMF_REPLAY,
            }
            if mode.lower() not in mode_map:
                raise ValueError(f"Unknown mode {mode!r}; expected raw|rf|sigmf")
            rx_mode = mode_map[mode.lower()]
        else:
            rx_mode = RxMode(mode)

        ctrl = self.csr_read(BANK_SHELL, SHELL_REG_CTRL)
        ctrl = (ctrl & ~0x03) | (int(rx_mode) & 0x03)
        if ddc_enable is not None:
            ctrl = (ctrl & ~(1 << 2)) | ((1 if ddc_enable else 0) << 2)
        if hb_enable is not None:
            ctrl = (ctrl & ~(1 << 3)) | ((1 if hb_enable else 0) << 3)
        if force_reset:
            ctrl |= 1 << 5
        if ddc_mix_mode is not None:
            ctrl = (ctrl & ~(0x3 << 6)) | ((int(ddc_mix_mode) & 0x3) << 6)
        if rf_lshift is not None:
            ctrl = (ctrl & ~(0xF << 8)) | ((max(0, min(4, int(rf_lshift))) & 0xF) << 8)
        if sigmf_lshift is not None:
            ctrl = (ctrl & ~(0xF << 12)) | ((max(0, min(4, int(sigmf_lshift))) & 0xF) << 12)
        if pre_dc_en is not None:
            ctrl = (ctrl & ~(1 << 16)) | ((1 if pre_dc_en else 0) << 16)

        self.csr_write(BANK_SHELL, SHELL_REG_CTRL, ctrl)

    def configure_rf_profile(
        self,
        profile_name: str = "+500k",
        gain_db: int = 40,
        rf_lshift: int = 4,
    ) -> LoProfile:
        """Atomically configure LMS6002D RFIC + Shell DDC + AdsbRxCore CSRs for an LO profile."""
        if profile_name not in LO_PROFILES:
            raise ValueError(
                f"Unknown LO profile {profile_name!r}; choose from {sorted(LO_PROFILES)}"
            )
        prof = LO_PROFILES[profile_name]

        # 1. Program LMS6002D RF front-end (RX0 only; RF TX remains muted)
        self.backend.set_frequency(BLADERF_CHANNEL_RX0, prof.lo_freq_hz)
        self.backend.set_sample_rate(BLADERF_CHANNEL_RX0, prof.adc_sample_rate_hz)
        self.backend.set_bandwidth(BLADERF_CHANNEL_RX0, prof.lms_bandwidth_hz)
        self.backend.set_gain_mode(BLADERF_CHANNEL_RX0, BLADERF_GAIN_MGC)
        self.backend.set_gain(BLADERF_CHANNEL_RX0, gain_db)

        # 2. Program AdsbRxCore LO offset & DC blocker/notch settings
        core_ctrl = self.csr_read(BANK_CORE, CORE_REG_CTRL) & 0xFF
        core_ctrl = (core_ctrl & ~0x03) | (
            (1 if prof.core_enable_dc_blocker else 0)
            | ((1 if prof.core_enable_dc_notch else 0) << 1)
        )
        self.csr_write(BANK_CORE, CORE_REG_CTRL, core_ctrl)

        band_cfg = self.csr_read(BANK_CORE, CORE_REG_BAND_CFG)
        lo_bin_u12 = prof.core_lo_offset_bin & 0xFFF
        band_cfg = (band_cfg & ~0xFFF) | lo_bin_u12
        self.csr_write(BANK_CORE, CORE_REG_BAND_CFG, band_cfg)
        self.csr_write(BANK_CORE, CORE_REG_LO_OFFSET_Q1_31, prof.core_lo_offset_q1_31 & 0xFFFFFFFF)

        # 3. Switch shell into ADSB_RF_LIVE with matching DDC/mixer settings + clean reset
        self.set_mode(
            RxMode.ADSB_RF_LIVE,
            ddc_enable=prof.ddc_enable,
            ddc_mix_mode=prof.ddc_mix_mode,
            pre_dc_en=prof.pre_dc_en,
            rf_lshift=rf_lshift,
            force_reset=True,
        )
        return prof

    def configure_sigmf_mode(
        self,
        *,
        sigmf_lshift: int = 0,
        pace_div: int = 16,
        lo_offset_hz: float = 0.0,
        enable_dc_blocker: bool = True,
        enable_dc_notch: bool = True,
    ) -> None:
        """Configure FPGA shell and AdsbRxCore for exact 8.000 Msps USB 3.0 SigMF replay."""
        core_ctrl = self.csr_read(BANK_CORE, CORE_REG_CTRL) & 0xFF
        core_ctrl = (core_ctrl & ~0x03) | (
            (1 if enable_dc_blocker else 0) | ((1 if enable_dc_notch else 0) << 1)
        )
        self.csr_write(BANK_CORE, CORE_REG_CTRL, core_ctrl)

        lo_bin = int(round(lo_offset_hz / (8_000_000.0 / 1792.0))) & 0xFFF
        band_cfg = (self.csr_read(BANK_CORE, CORE_REG_BAND_CFG) & ~0xFFF) | lo_bin
        self.csr_write(BANK_CORE, CORE_REG_BAND_CFG, band_cfg)
        lo_q1_31 = int(round((lo_offset_hz / 8_000_000.0) * (1 << 31))) & 0xFFFFFFFF
        self.csr_write(BANK_CORE, CORE_REG_LO_OFFSET_Q1_31, lo_q1_31)

        self.csr_write(BANK_SHELL, SHELL_REG_SIGMF_PACE, pace_div)
        self.set_mode(
            RxMode.ADSB_SIGMF_REPLAY,
            sigmf_lshift=sigmf_lshift,
            force_reset=True,
        )

    def set_iq_tap_mode(self, mode: str | IqTapMode) -> IqTapMode:
        """Select runtime post-DDC IQ tap mode (off|continuous|snapshot|on-frame)."""
        if isinstance(mode, str):
            key = mode.strip().lower()
            if key not in IQ_TAP_MODE_NAMES:
                raise ValueError(
                    f"Unknown IQ tap mode {mode!r}; expected {sorted(IQ_TAP_MODE_NAMES)}"
                )
            tap_mode = IQ_TAP_MODE_NAMES[key]
        else:
            tap_mode = IqTapMode(mode)
        ctrl = self.csr_read(BANK_SHELL, SHELL_REG_CTRL)
        # Preserve all other config bits, clear W1P bits [5:4] and [19], update [18:17]
        ctrl = (ctrl & ~((0x3 << 4) | (0x7 << 17))) | ((int(tap_mode) & 0x3) << 17)
        self.csr_write(BANK_SHELL, SHELL_REG_CTRL, ctrl)
        return tap_mode

    def trigger_iq_snapshot(self) -> None:
        """Pulse CSR W1P bit 19 to freeze and drain an 8,192-sample (1.024 ms) IQ snapshot."""
        ctrl = self.csr_read(BANK_SHELL, SHELL_REG_CTRL)
        # Ensure tap mode is SNAPSHOT (2) and pulse bit 19 without pulsing reset/flush bits
        ctrl = (ctrl & ~((0x3 << 4) | (0x7 << 17))) | (int(IqTapMode.SNAPSHOT) << 17) | (1 << 19)
        self.csr_write(BANK_SHELL, SHELL_REG_CTRL, ctrl)

    def flush_dma_now(self) -> None:
        ctrl = self.csr_read(BANK_SHELL, SHELL_REG_CTRL)
        self.csr_write(BANK_SHELL, SHELL_REG_CTRL, (ctrl & ~(1 << 5) & ~(1 << 19)) | (1 << 4))

    def dump_status(self) -> dict[str, Any]:
        shell_status = self.csr_read(BANK_SHELL, SHELL_REG_STATUS)
        shell_ctrl = self.csr_read(BANK_SHELL, SHELL_REG_CTRL)
        nf_lo = self.csr_read(BANK_CORE, CORE_REG_NOISE_FLOOR_LO)
        nf_hi = self.csr_read(BANK_CORE, CORE_REG_NOISE_FLOOR_HI)
        sc_lo = self.csr_read(BANK_CORE, CORE_REG_SAMPLE_CNT_LO)
        sc_hi = self.csr_read(BANK_CORE, CORE_REG_SAMPLE_CNT_HI)
        return {
            "shell_id": f"0x{self.csr_read(BANK_SHELL, SHELL_REG_ID):08x}",
            "core_build_id": f"0x{self.csr_read(BANK_CORE, CORE_REG_BUILD_ID):08x}",
            "pll_locked": bool(shell_status & 1),
            "mode_switching": bool((shell_status >> 1) & 1),
            "active_mode": RxMode((shell_status >> 2) & 0x3).name,
            "sticky_rf_ovf": bool((shell_status >> 4) & 1),
            "sticky_pkt_drop": bool((shell_status >> 5) & 1),
            "usb_speed_hs": bool((shell_status >> 6) & 1),
            "fx3_rx_en": bool((shell_status >> 7) & 1),
            "ddc_enable": bool((shell_ctrl >> 2) & 1),
            "ddc_mix_mode": (shell_ctrl >> 6) & 0x3,
            "rf_lshift": (shell_ctrl >> 8) & 0xF,
            "sigmf_lshift": (shell_ctrl >> 12) & 0xF,
            "pre_dc_en": bool((shell_ctrl >> 16) & 1),
            "iq_tap_mode": IqTapMode((shell_ctrl >> 17) & 0x3).name,
            "cnt_rf_samples": self.csr_read(BANK_SHELL, SHELL_REG_CNT_RF_SAMPLES),
            "cnt_sigmf_samples": self.csr_read(BANK_SHELL, SHELL_REG_CNT_SIGMF_SAMPLES),
            "cnt_rf_ovf": self.csr_read(BANK_SHELL, SHELL_REG_CNT_RF_OVF),
            "cnt_pkt_sent": self.csr_read(BANK_SHELL, SHELL_REG_CNT_PKT_SENT),
            "cnt_pkt_drop": self.csr_read(BANK_SHELL, SHELL_REG_CNT_PKT_DROP),
            "cnt_hb_sent": self.csr_read(BANK_SHELL, SHELL_REG_CNT_HB_SENT),
            "cnt_iq_blk_sent": self.csr_read(BANK_SHELL, SHELL_REG_CNT_IQ_BLK_SENT),
            "cnt_iq_drop": self.csr_read(BANK_SHELL, SHELL_REG_CNT_IQ_DROP),
            "core_frames_out": self.csr_read(BANK_CORE, CORE_REG_CNT_FRAMES_OUT),
            "core_frame_drop": self.csr_read(BANK_CORE, CORE_REG_CNT_FRAME_DROP),
            "core_trig_rx": self.csr_read(BANK_CORE, CORE_REG_CNT_TRIG_RX),
            "core_trig_served": self.csr_read(BANK_CORE, CORE_REG_CNT_TRIG_SERVED),
            "core_sample_cnt": ((sc_hi & 0xFFFF) << 32) | sc_lo,
            "core_noise_floor_u36": ((nf_hi & 0xF) << 32) | nf_lo,
        }
