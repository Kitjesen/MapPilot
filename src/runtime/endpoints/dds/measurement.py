"""Decode C-ABI reader LTM1 bytes into Host messages, without Python DDS."""

from __future__ import annotations

import json
import struct
from math import isfinite
from typing import Any

from runtime.msgs.measurement import AcousticMeasurement, MeasurementIdentity, SemanticMeasurement, ThermalMeasurement
from runtime.msgs.numpy_compat import np

_HEADER = struct.Struct("<4sHH6I4Q5H2x")
_MAX_PAYLOAD_BYTES = 32 * 1024 * 1024
_MAX_METADATA_BYTES = 1024 * 1024


def _finite_float(token: str) -> float:
    value = float(token)
    if not isfinite(value):
        raise ValueError("LTM1 metadata must contain finite JSON numbers")
    return value


def _reject_nonfinite(token: str) -> Any:
    raise ValueError(f"LTM1 metadata contains non-finite JSON constant: {token}")


def measurement_from_record(
    payload: bytes,
    *,
    received_at_s: float,
    expected_product_session_id: str,
    expected_session_id: str,
) -> ThermalMeasurement | AcousticMeasurement | SemanticMeasurement:
    """Decode the inner LTM1 payload, not the reader-owned LTU1 envelope."""
    if not isinstance(payload, bytes) or not _HEADER.size <= len(payload) <= _MAX_PAYLOAD_BYTES:
        raise ValueError("LTM1 payload must be bytes within 76-byte/32 MiB limits")
    fields = _HEADER.unpack_from(payload)
    magic, version, kind, header_bytes, metadata_bytes, rows, columns, fs, flags = fields[:9]
    if magic != b"LTM1" or version != 1 or kind not in (1, 2, 3):
        raise ValueError("invalid LTM1 magic, version or modality")
    if not 0 < metadata_bytes <= _MAX_METADATA_BYTES:
        raise ValueError("LTM1 metadata must be within 1-byte/1 MiB limits")
    if not rows or not columns or (fs <= 0 if kind == 2 else fs != 0):
        raise ValueError("invalid LTM1 shape or sample rate")
    if flags > (1 if kind == 2 else 0) or payload[74:76] != b"\0\0":
        raise ValueError("unsupported LTM1 flags or reserved bytes")
    if fields[11] > 0xFFFFFFFF or fields[12] // 1_000_000_000 > 0x7FFFFFFF:
        raise ValueError("LTM1 sequence/time exceeds native LTU1/IDL range")
    lengths = fields[13:18]
    if any(not 0 < length <= 255 for length in lengths) or header_bytes != 76 + sum(lengths):
        raise ValueError("LTM1 header/identifier length mismatch")
    count = rows * columns
    stride = 9 if kind == 3 or flags else 5
    if count > _MAX_PAYLOAD_BYTES // stride or header_bytes + metadata_bytes + count * stride != len(payload):
        raise ValueError("LTM1 payload length/shape mismatch")
    cursor = _HEADER.size
    identifiers = []
    for length in lengths:
        identifier = payload[cursor : cursor + length].decode("utf-8")
        if not identifier or identifier != identifier.strip() or "\0" in identifier:
            raise ValueError("LTM1 identifier must be trimmed nonempty UTF-8 without NUL")
        identifiers.append(identifier)
        cursor += length
    identity = MeasurementIdentity(
        product_session_id=identifiers[0],
        session_id=identifiers[1],
        instance_id=identifiers[2],
        sensor_id=identifiers[3],
        frame_id=identifiers[4],
        model_generation=fields[9],
        reset_generation=fields[10],
        sequence=fields[11],
        sim_time_ns=fields[12],
    )
    if not expected_product_session_id or identity.product_session_id != expected_product_session_id:
        raise ValueError("measurement product session mismatch")
    if not expected_session_id or identity.session_id != expected_session_id:
        raise ValueError("measurement source session mismatch")
    metadata = json.loads(
        payload[header_bytes : header_bytes + metadata_bytes].decode("utf-8"),
        parse_float=_finite_float,
        parse_constant=_reject_nonfinite,
    )
    if not isinstance(metadata, dict):
        raise ValueError("measurement metadata must be a JSON object")
    cursor = header_bytes + metadata_bytes
    dtype = "<u4" if kind == 3 else "<f4"
    values = np.frombuffer(payload, dtype=dtype, count=count, offset=cursor).reshape(rows, columns)
    raw_mask = np.frombuffer(payload, dtype="u1", count=count, offset=cursor + count * 4).reshape(rows, columns)
    mask = raw_mask != 0
    mask.setflags(write=False)
    if kind == 3:
        instances = np.frombuffer(payload, dtype="<u4", count=count, offset=cursor + count * 5).reshape(rows, columns)
        return SemanticMeasurement(identity, values, instances, mask, metadata, received_at_s)
    if kind == 2:
        voltage = (
            np.frombuffer(payload, dtype="<f4", count=count, offset=cursor + count * 5).reshape(rows, columns)
            if flags
            else None
        )
        return AcousticMeasurement(identity, values, mask, fs, voltage, metadata, received_at_s)
    return ThermalMeasurement(identity, values, mask, metadata, received_at_s)
