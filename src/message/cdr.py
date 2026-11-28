"""Zero-dependency OMG XCDR1 Little-Endian wire codec for LingTu Zenoh messages."""

from __future__ import annotations

import struct

CDR_LE_HEADER = b"\x00\x01\x00\x00"


class CdrError(ValueError):
    """Raised when a CDR payload is malformed or truncated."""


class CdrWriter:
    """Little-endian XCDR1 writer matching Rust and C++ LingTu codecs."""

    __slots__ = ("_buf",)

    def __init__(self) -> None:
        self._buf = bytearray(CDR_LE_HEADER)

    def align(self, n: int) -> None:
        rem = (len(self._buf) - 4) % n
        if rem:
            self._buf.extend(b"\x00" * (n - rem))

    def write_bool(self, value: bool) -> None:
        self._buf.append(1 if value else 0)

    def write_u8(self, value: int) -> None:
        self._buf.append(value & 0xFF)

    def write_i32(self, value: int) -> None:
        self.align(4)
        self._buf.extend(struct.pack("<i", value))

    def write_u32(self, value: int) -> None:
        self.align(4)
        self._buf.extend(struct.pack("<I", value))

    def write_i64(self, value: int) -> None:
        self.align(8)
        self._buf.extend(struct.pack("<q", value))

    def write_u64(self, value: int) -> None:
        self.align(8)
        self._buf.extend(struct.pack("<Q", value))

    def write_f32(self, value: float) -> None:
        self.align(4)
        self._buf.extend(struct.pack("<f", value))

    def write_f64(self, value: float) -> None:
        self.align(8)
        self._buf.extend(struct.pack("<d", value))

    def write_str(self, value: str) -> None:
        raw = value.encode("utf-8")
        self.write_u32(len(raw) + 1)
        self._buf.extend(raw)
        self._buf.append(0)

    def write_bytes(self, value: bytes | bytearray | memoryview) -> None:
        self.write_u32(len(value))
        self._buf.extend(value)

    def write_scalar_seq(self, fmt_char: str, align_bytes: int, values: list | tuple) -> None:
        n = len(values)
        self.write_u32(n)
        if n:
            if align_bytes > 1:
                self.align(align_bytes)
            self._buf.extend(struct.pack(f"<{n}{fmt_char}", *values))

    def finish(self) -> bytes:
        return bytes(self._buf)


class CdrReader:
    """Little-endian XCDR1 reader matching Rust and C++ LingTu codecs."""

    __slots__ = ("_data", "_pos", "_len")

    def __init__(self, data: bytes | bytearray | memoryview) -> None:
        view = memoryview(data)
        if len(view) < 4:
            raise CdrError("cdr buffer shorter than 4-byte encapsulation header")
        if view[0] != 0x00 or view[1] != 0x01:
            raise CdrError("unsupported cdr encapsulation (expected CDR_LE 0x0001)")
        self._data = view
        self._pos = 4
        self._len = len(view)

    def remaining(self) -> int:
        return self._len - self._pos

    def align(self, n: int) -> None:
        rem = (self._pos - 4) % n
        if rem:
            pad = n - rem
            if pad > self.remaining():
                raise CdrError("cdr buffer truncated during alignment")
            self._pos += pad

    def _take(self, n: int) -> memoryview:
        if n > self.remaining():
            raise CdrError("cdr buffer truncated")
        end = self._pos + n
        chunk = self._data[self._pos : end]
        self._pos = end
        return chunk

    def read_bool(self) -> bool:
        return self.read_u8() != 0

    def read_u8(self) -> int:
        return self._take(1)[0]

    def read_i32(self) -> int:
        self.align(4)
        return struct.unpack("<i", self._take(4))[0]

    def read_u32(self) -> int:
        self.align(4)
        return struct.unpack("<I", self._take(4))[0]

    def read_i64(self) -> int:
        self.align(8)
        return struct.unpack("<q", self._take(8))[0]

    def read_u64(self) -> int:
        self.align(8)
        return struct.unpack("<Q", self._take(8))[0]

    def read_f32(self) -> float:
        self.align(4)
        return struct.unpack("<f", self._take(4))[0]

    def read_f64(self) -> float:
        self.align(8)
        return struct.unpack("<d", self._take(8))[0]

    def read_str(self) -> str:
        length = self.read_u32()
        if length == 0:
            return ""
        raw = bytes(self._take(length))
        if raw.endswith(b"\x00"):
            raw = raw[:-1]
        return raw.decode("utf-8")

    def read_bytes(self, max_len: int = 0) -> bytes:
        count = self.read_u32()
        if max_len and count > max_len:
            raise CdrError("cdr byte sequence exceeds IDL max bound")
        return bytes(self._take(count))

    def read_scalar_seq(
        self, fmt_char: str, elem_size: int, max_len: int = 0
    ) -> list:
        count = self.read_u32()
        if max_len and count > max_len:
            raise CdrError("cdr scalar sequence exceeds IDL max bound")
        if count == 0:
            return []
        if elem_size > 1:
            self.align(elem_size)
        raw = self._take(count * elem_size)
        return list(struct.unpack(f"<{count}{fmt_char}", raw))
