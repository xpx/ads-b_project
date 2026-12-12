"""Mode-S CRC-24 math, 2-slot-bucket static Cuckoo ROM (2x2048x54), and 1-bit Reverse ROM.

Follows doc/fpga_architecture.md §2 & doc/tool_flow.md §3.2:
- Mode-S CRC-24 generator polynomial G(x) = 0x1FFF409 (bit 0 = MSB transmitted bit, bit 111 = LSB).
- Precomputes all 112 1-bit syndromes + 6,216 2-bit syndromes = 6,328 unique syndromes.
- Bijective GF(2)^24 XOR permutations h0(S), h1(S) split into (addr: 11b, tag: 13b) so zero
  false tag collisions are mathematically possible.
- Packs all 6,328 syndromes into 2 tables x 2,048 buckets x 2 slots/bucket (27 bits/slot -> 54b/word,
  77.2% load factor, 6 BRAM36 / 12 EBR18 / 22 M10K).
- Exports deterministic 54-bit hex files (cuckoo_t0.hex, cuckoo_t1.hex) for Step 2 SpinalHDL BlackBox.
"""

from __future__ import annotations

from collections import deque
from pathlib import Path

# ICAO Annex 10 Mode-S CRC-24 generator polynomial (without x^24 term)
MODES_CRC_POLY: int = 0xFFF409
_MASK24: int = 0xFFFFFF
EMPTY_POS: int = 127  # 7-bit sentinel (valid bit positions are 0..111)
EMPTY_SLOT: int = (EMPTY_POS << 7) | EMPTY_POS  # tag=0, pos1=127, pos2=127


def crc24_lfsr_step(state: int, bit_in: int) -> int:
    """Single-bit Mode-S CRC-24 LFSR division step: ((x * state) mod G(x)) ^ bit_in."""
    msb = (state >> 23) & 1
    nxt = ((state << 1) & _MASK24) ^ (bit_in & 1)
    if msb:
        nxt ^= MODES_CRC_POLY
    return nxt


def crc24_compute_112(payload_112: int) -> int:
    """Compute 24-bit Mode-S CRC syndrome of a 112-bit integer (MSB = bit 111 = pos 0)."""
    state = 0
    for shift in range(111, -1, -1):
        state = crc24_lfsr_step(state, (payload_112 >> shift) & 1)
    return state


def crc24_encode_88(msg_88: int) -> int:
    """Append 24-bit Mode-S CRC parity to an 88-bit message, returning a valid 112-bit frame."""
    shifted = (msg_88 & ((1 << 88) - 1)) << 24
    rem = crc24_compute_112(shifted)
    return shifted | rem


def _build_single_bit_syndromes() -> tuple[tuple[int, ...], int]:
    """Precompute syn1[pos] = x^(111 - pos) mod G(x) for pos in 0..111, plus C112 = x^112 mod G(x)."""
    # pos = 111 -> x^0 = 1; step backwards to pos = 0 -> x^111
    syns = [0] * 112
    val = 1
    for pos in range(111, -1, -1):
        syns[pos] = val
        val = crc24_lfsr_step(val, 0)
    # After stepping pos=0 (x^111), `val` is exact x^112 mod G(x)!
    return tuple(syns), val


SINGLE_BIT_SYNDROMES, CRC24_C112 = _build_single_bit_syndromes()

# Reverse lookup dict for 1-bit syndromes (used by Dual-Lookup Soft Chase-2/3 mode)
ONE_BIT_SYNDROME_MAP: dict[int, int] = {s: pos for pos, s in enumerate(SINGLE_BIT_SYNDROMES)}


def _rotl24(x: int, r: int) -> int:
    return ((x << r) | (x >> (24 - r))) & _MASK24


def cuckoo_hash0(s: int) -> tuple[int, int]:
    """Bijective GF(2)^24 XOR-shift-rotate hash #0 -> (addr: 11b, tag: 13b)."""
    x = s & _MASK24
    x ^= x >> 11
    x ^= (x << 7) & _MASK24
    x = _rotl24(x, 5)
    x ^= x >> 13
    x ^= 0x5A3C91
    return x & 0x7FF, (x >> 11) & 0x1FFF


def cuckoo_hash1(s: int) -> tuple[int, int]:
    """Bijective GF(2)^24 XOR-shift-rotate hash #1 -> (addr: 11b, tag: 13b)."""
    x = s & _MASK24
    x = _rotl24(x, 11)
    x ^= x >> 9
    x ^= (x << 5) & _MASK24
    x = _rotl24(x, 7)
    x ^= x >> 12
    x ^= 0xA71E4D
    return x & 0x7FF, (x >> 11) & 0x1FFF


def pack_slot(tag: int, pos1: int, pos2: int) -> int:
    """Pack a 27-bit Cuckoo slot: [26:14]=tag(13b), [13:7]=pos1(7b), [6:0]=pos2(7b)."""
    return ((tag & 0x1FFF) << 14) | ((pos1 & 0x7F) << 7) | (pos2 & 0x7F)


def unpack_slot(slot27: int) -> tuple[int, int, int]:
    """Unpack 27-bit slot into (tag, pos1, pos2)."""
    return (slot27 >> 14) & 0x1FFF, (slot27 >> 7) & 0x7F, slot27 & 0x7F


class Cuckoo2SlotRom:
    """Static 2-table x 2048-bucket x 2-slot Cuckoo ROM holding all 6,328 1- & 2-bit syndromes."""

    NUM_BUCKETS = 2048
    SLOTS_PER_BUCKET = 2

    def __init__(self) -> None:
        # Each table is 2048 buckets x 2 slots of 27 bits
        self.t0: list[list[int]] = [[EMPTY_SLOT, EMPTY_SLOT] for _ in range(self.NUM_BUCKETS)]
        self.t1: list[list[int]] = [[EMPTY_SLOT, EMPTY_SLOT] for _ in range(self.NUM_BUCKETS)]
        self.num_entries: int = 0
        self._build()

    def _build(self) -> None:
        # Enumerate all 112 1-bit + 6,216 2-bit syndromes = 6,328 total
        entries: list[tuple[int, int, int]] = []
        seen: set[int] = set()
        for i in range(112):
            s = SINGLE_BIT_SYNDROMES[i]
            assert s not in seen and s != 0
            seen.add(s)
            entries.append((s, i, EMPTY_POS))
        for i in range(112):
            si = SINGLE_BIT_SYNDROMES[i]
            for j in range(i + 1, 112):
                s = si ^ SINGLE_BIT_SYNDROMES[j]
                assert s not in seen and s != 0
                seen.add(s)
                entries.append((s, i, j))
        assert len(entries) == 6328

        # Deterministic BFS shortest-augmenting-path Cuckoo insertion (optimal for static ROM)
        # shadow[table_id][addr] holds list of 2 slots: (syndrome, pos1, pos2) or None
        shadow: list[list[list[tuple[int, int, int] | None]]] = [
            [[None, None] for _ in range(self.NUM_BUCKETS)],
            [[None, None] for _ in range(self.NUM_BUCKETS)],
        ]

        def _addr_of(table_id: int, syn: int) -> int:
            return cuckoo_hash0(syn)[0] if table_id == 0 else cuckoo_hash1(syn)[0]

        for item in entries:
            s0 = item[0]
            a0 = _addr_of(0, s0)
            a1 = _addr_of(1, s0)

            # Fast path: free slot directly available in either bucket
            placed = False
            for tid, addr in ((0, a0), (1, a1)):
                b = shadow[tid][addr]
                if b[0] is None:
                    b[0] = item
                    placed = True
                    break
                if b[1] is None:
                    b[1] = item
                    placed = True
                    break
            if placed:
                continue

            # BFS over bipartite bucket graph to find shortest augmenting path to a free slot
            # Parent map: (tid, addr) -> (prev_tid, prev_addr, slot_idx_evicted) or None for roots
            parent: dict[tuple[int, int], tuple[int, int, int] | None] = {
                (0, a0): None,
                (1, a1): None,
            }
            q: deque[tuple[int, int]] = deque([(0, a0), (1, a1)])
            found: tuple[int, int, int] | None = None  # (tid, addr, free_slot_idx)

            while q and found is None:
                cur_tid, cur_addr = q.popleft()
                nxt_tid = cur_tid ^ 1
                bucket = shadow[cur_tid][cur_addr]
                for slot_idx in range(2):
                    occ = bucket[slot_idx]
                    assert occ is not None
                    nxt_addr = _addr_of(nxt_tid, occ[0])
                    node = (nxt_tid, nxt_addr)
                    if node in parent:
                        continue
                    parent[node] = (cur_tid, cur_addr, slot_idx)
                    nxt_b = shadow[nxt_tid][nxt_addr]
                    if nxt_b[0] is None:
                        found = (nxt_tid, nxt_addr, 0)
                        break
                    if nxt_b[1] is None:
                        found = (nxt_tid, nxt_addr, 1)
                        break
                    q.append(node)

            if found is None:
                raise RuntimeError("Cuckoo 2-slot table build failed to find augmenting path")

            # Backtrack along augmenting path, moving each evicted item forward into its new slot
            dst_tid, dst_addr, dst_slot = found
            while True:
                p_info = parent[(dst_tid, dst_addr)]
                if p_info is None:
                    shadow[dst_tid][dst_addr][dst_slot] = item
                    break
                src_tid, src_addr, src_slot = p_info
                shadow[dst_tid][dst_addr][dst_slot] = shadow[src_tid][src_addr][src_slot]
                dst_tid, dst_addr, dst_slot = src_tid, src_addr, src_slot

        # Pack shadow tables into exact 27-bit hardware slots
        for addr in range(self.NUM_BUCKETS):
            for slot_idx in range(2):
                e0 = shadow[0][addr][slot_idx]
                if e0 is not None:
                    _, tag0 = cuckoo_hash0(e0[0])
                    self.t0[addr][slot_idx] = pack_slot(tag0, e0[1], e0[2])
                e1 = shadow[1][addr][slot_idx]
                if e1 is not None:
                    _, tag1 = cuckoo_hash1(e1[0])
                    self.t1[addr][slot_idx] = pack_slot(tag1, e1[1], e1[2])

        self.num_entries = len(entries)

    def lookup(self, syndrome: int) -> tuple[int, int] | None:
        """1-cycle parallel lookup of 24-bit syndrome across T0 and T1 (4 slots total).

        Returns:
            None if syndrome not found (or syndrome == 0).
            (pos1, EMPTY_POS) for 1-bit error.
            (pos1, pos2) for 2-bit error.
        """
        s = syndrome & _MASK24
        if s == 0:
            return None

        a0, tag0 = cuckoo_hash0(s)
        for slot27 in self.t0[a0]:
            st, p1, p2 = unpack_slot(slot27)
            if p1 != EMPTY_POS and st == tag0:
                return p1, p2

        a1, tag1 = cuckoo_hash1(s)
        for slot27 in self.t1[a1]:
            st, p1, p2 = unpack_slot(slot27)
            if p1 != EMPTY_POS and st == tag1:
                return p1, p2

        return None

    def to_54bit_words(self, table_id: int) -> list[int]:
        """Return 2,048 packed 54-bit bucket words `(slot1 << 27) | slot0` for $readmemh."""
        tbl = self.t0 if table_id == 0 else self.t1
        return [(b[1] << 27) | b[0] for b in tbl]

    def export_hex(self, out_dir: Path) -> tuple[Path, Path]:
        """Write deterministic 54-bit hex files `cuckoo_t0.hex` and `cuckoo_t1.hex`."""
        out_dir.mkdir(parents=True, exist_ok=True)
        p0 = out_dir / "cuckoo_t0.hex"
        p1 = out_dir / "cuckoo_t1.hex"
        for path, tid in ((p0, 0), (p1, 1)):
            words = self.to_54bit_words(tid)
            # 54 bits = 14 hex digits (top 2 bits zero)
            path.write_text("\n".join(f"{w:014x}" for w in words) + "\n", encoding="ascii")
        return p0, p1


# Module-level cached singleton (deterministic, ~20 ms to build once)
_DEFAULT_CUCKOO_ROM: Cuckoo2SlotRom | None = None


def get_cuckoo_rom() -> Cuckoo2SlotRom:
    """Return cached singleton 2-slot Cuckoo ROM."""
    global _DEFAULT_CUCKOO_ROM
    if _DEFAULT_CUCKOO_ROM is None:
        _DEFAULT_CUCKOO_ROM = Cuckoo2SlotRom()
    return _DEFAULT_CUCKOO_ROM
