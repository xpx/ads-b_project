"""Bit-accurate Python/NumPy fixed-point golden model for the FPGA ADS-B receiver."""

from .config import CoreParams, ModelConfig, RuntimeCsr
from .cuckoo_rom import Cuckoo2SlotRom, crc24_compute_112, crc24_encode_88, get_cuckoo_rom
from .pipeline import AdsbRxGoldenModel, PipelineResult, PipelineTaps
from .stage6a_framing import DecodedFrame

__all__ = [
    "AdsbRxGoldenModel",
    "CoreParams",
    "Cuckoo2SlotRom",
    "DecodedFrame",
    "ModelConfig",
    "PipelineResult",
    "PipelineTaps",
    "RuntimeCsr",
    "crc24_compute_112",
    "crc24_encode_88",
    "get_cuckoo_rom",
]
