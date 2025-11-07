from __future__ import annotations

import re
import struct
from typing import Iterable


HEX_RE = re.compile(r"^[0-9a-fA-F]+$")


def bytes_to_hex(data: bytes | bytearray) -> str:
    return " ".join(f"{b:02X}" for b in data)


def _clean_token(token: str) -> str:
    t = token.strip().replace("_", "").replace("-", "")
    if t.lower().startswith("0x"):
        t = t[2:]
    return t


def parse_hex_string(s: str) -> bytes:
    """
    Parse a hex string like:
    - "AA 55 01"
    - "0xAA,0x55,0x01"
    - "AA55 0102"
    into raw bytes. Ignores commas and extra spaces.
    """
    if not s:
        return b""
    out = bytearray()
    # Split on whitespace or commas
    raw_tokens = re.split(r"[\s,]+", s.strip())
    tokens = [t for t in raw_tokens if t]
    for tok in tokens:
        t = _clean_token(tok)
        if not t:
            continue
        if not HEX_RE.match(t):
            raise ValueError(f"Invalid hex token: {tok}")
        if len(t) % 2 == 1:
            # e.g. "A" => treat as 0A?
            t = "0" + t
        for i in range(0, len(t), 2):
            out.append(int(t[i : i + 2], 16))
    return bytes(out)


def float_to_bytes(value: float, little_endian: bool = True) -> bytes:
    fmt = "<f" if little_endian else ">f"
    return struct.pack(fmt, float(value))


def clamp(value: float, min_value: float, max_value: float) -> float:
    return max(min_value, min(max_value, value))


def iter_chunks(it: Iterable[bytes | bytearray], max_len: int = 4096) -> Iterable[bytes]:
    for chunk in it:
        if not chunk:
            continue
        if len(chunk) <= max_len:
            yield bytes(chunk)
        else:
            start = 0
            while start < len(chunk):
                yield bytes(chunk[start : start + max_len])
                start += max_len

