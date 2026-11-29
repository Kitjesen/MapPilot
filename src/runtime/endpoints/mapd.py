"""Small local client for the native ``mapd`` query socket.

DDS remains the real-time map data plane.  This client is only for bounded,
same-host request/reply operations and for receiving an already validated map
artifact file descriptor from ``mapd`` on Linux. Windows uses the same JSON
query protocol over Winsock AF_UNIX; descriptor passing remains Linux-only.
"""

from __future__ import annotations

import array
import json
import os
import socket
import stat
import struct
import uuid
from collections.abc import Callable, Iterator, Mapping
from dataclasses import dataclass, field
from typing import Any, BinaryIO

DEFAULT_SOCKET_PATH = "/run/lingtu-mapd/mapd.sock"
SOCKET_PATH_ENV = "LINGTU_MAPD_QUERY_SOCKET"
SESSION_ROOT_ENV = "LINGTU_SESSION_ROOT"
MAPD_QUERY_ZENOH_KEY = "rt/maps/query"
TRANSPORT_ENV = "LINGTU_MAPD_TRANSPORT"
DOMAIN_ENV = "LINGTU_DDS_DOMAIN"

_MAGIC_REQUEST = b"LTMP"
_MAGIC_RESPONSE = b"LTMR"
_VERSION = 2
_HAS_FD = 1
_MAX_REQUEST_ID_BYTES = 128
_MAX_REQUEST_BYTES = 1024 * 1024
# Match native mapd/protocol.hpp: bounded JSON previews can contain 80k XYZ points.
_MAX_RESPONSE_BYTES = 4 * 1024 * 1024
_MAX_TIMEOUT_S = 600.0
_MAX_DEADLINE_MS = int(_MAX_TIMEOUT_S * 1000.0)
_REQUEST_HEADER = struct.Struct("!4sBBHIHI")
_RESPONSE_HEADER = struct.Struct("!4sBBHII")
_SCM_RIGHTS = getattr(socket, "SCM_RIGHTS", 1)

_PING = 1
_SERVICE = 2
_OPEN_ARTIFACT = 5


class MapClientError(RuntimeError):
    """A stable failure returned by, or while contacting, native ``mapd``."""

    def __init__(
        self,
        reason_code: str,
        message: str,
        *,
        response: Mapping[str, Any] | None = None,
    ) -> None:
        super().__init__(message)
        self.reason_code = reason_code
        self.response = dict(response or {})


class _WindowsUnixSocket(socket.socket):
    """Use Winsock's AF_UNIX address when CPython does not expose it."""

    def __init__(self) -> None:
        super().__init__(1, socket.SOCK_STREAM)

    def connect(self, address: str) -> None:
        import ctypes
        import select

        path = os.fsencode(address)
        if len(path) >= 108:
            raise OSError("mapd query socket path is too long")
        winsock = ctypes.WinDLL("ws2_32.dll")
        winsock.connect.argtypes = [ctypes.c_size_t, ctypes.c_void_p, ctypes.c_int]
        winsock.connect.restype = ctypes.c_int
        winsock.WSAGetLastError.restype = ctypes.c_int
        native_address = ctypes.create_string_buffer(struct.pack("H108s", 1, path))
        if winsock.connect(self.fileno(), native_address, 110) == 0:
            return
        error = winsock.WSAGetLastError()
        if error != 10035:  # WSAEWOULDBLOCK: settimeout uses a nonblocking socket.
            raise OSError(error, "mapd Unix socket connect failed")
        _, writable, exceptional = select.select([], [self], [self], self.gettimeout())
        if not writable and not exceptional:
            raise TimeoutError("mapd Unix socket connect timed out")
        error = self.getsockopt(socket.SOL_SOCKET, socket.SO_ERROR)
        if error:
            raise OSError(error, "mapd Unix socket connect failed")


@dataclass
class ArtifactHandle:
    """One regular-file descriptor returned by ``mapd``."""

    metadata: dict[str, Any]
    size_bytes: int
    media_type: str = "application/octet-stream"
    filename: str = "map.pcd"
    _descriptor: int = field(default=-1, repr=False)

    def __enter__(self) -> ArtifactHandle:
        return self

    def __exit__(self, _exc_type, _exc, _traceback) -> None:
        self.close()

    def __del__(self) -> None:
        self.close()

    def close(self) -> None:
        """Close the artifact unless ownership has moved to an iterator."""

        descriptor = self._descriptor
        self._descriptor = -1
        if descriptor >= 0:
            try:
                os.close(descriptor)
            except OSError:
                pass

    def iter_bytes(self, *, chunk_size: int = 1024 * 1024) -> Iterator[bytes]:
        """Transfer descriptor ownership when the bounded iterator starts reading."""

        if chunk_size <= 0:
            raise ValueError("chunk_size must be positive")
        if self._descriptor < 0:
            raise MapClientError("artifact_closed", "artifact file descriptor is closed")

        return _ArtifactChunks(self, chunk_size)


class _ArtifactChunks(Iterator[bytes]):
    """Close an abandoned download even when its first read never starts."""

    def __init__(self, artifact: ArtifactHandle, chunk_size: int) -> None:
        self._artifact: ArtifactHandle | None = artifact
        self._file: BinaryIO | None = None
        self._chunk_size = chunk_size

    def __next__(self) -> bytes:
        if self._artifact is None and self._file is None:
            raise StopIteration
        try:
            if self._artifact is not None:
                descriptor = self._artifact._descriptor
                if descriptor < 0:
                    raise MapClientError("artifact_closed", "artifact file descriptor is closed")
                self._file = os.fdopen(descriptor, "rb", closefd=True)
                self._artifact._descriptor = -1
                self._artifact = None
            assert self._file is not None
            block = self._file.read(self._chunk_size)
        except Exception:
            self.close()
            raise
        if not block:
            self.close()
            raise StopIteration
        return block

    def close(self) -> None:
        if self._artifact is not None:
            self._artifact.close()
            self._artifact = None
        if self._file is not None:
            self._file.close()
            self._file = None

    def __del__(self) -> None:
        self.close()


class MapClient:
    """Stateless client for ``mapd`` queries (Zenoh Queryable/Get + UDS fallback)."""

    def __init__(
        self,
        socket_path: str | os.PathLike[str] | None = None,
        *,
        timeout_s: float = 1.0,
        connector: Callable[[], Any] | None = None,
        transport: str | None = None,
        domain_id: int | None = None,
    ) -> None:
        self._explicit_socket = socket_path is not None
        configured = socket_path or os.environ.get(SOCKET_PATH_ENV)
        if not configured:
            session_root = os.environ.get(SESSION_ROOT_ENV)
            configured = os.path.join(session_root, "mapd.sock") if session_root else DEFAULT_SOCKET_PATH
        self.socket_path = os.fspath(configured)
        self.timeout_s = max(0.001, min(_MAX_TIMEOUT_S, float(timeout_s)))
        self._has_custom_connector = connector is not None
        self._connector = connector or self._new_socket
        raw_transport = (transport or os.environ.get(TRANSPORT_ENV) or "auto").strip().lower()
        self.transport = raw_transport if raw_transport in ("auto", "zenoh", "unix") else "auto"
        if domain_id is not None:
            self.domain_id = int(domain_id)
        else:
            raw_domain = (
                os.environ.get("LINGTU_DDS_DOMAIN_ID")
                or os.environ.get(DOMAIN_ENV)
                or os.environ.get("CYCLONEDDS_DOMAIN_ID")
                or "0"
            ).strip()
            self.domain_id = int(raw_domain) if raw_domain.lstrip("-").isdigit() else 0

    @staticmethod
    def _new_socket():
        if os.name == "nt" and not hasattr(socket, "AF_UNIX"):
            return _WindowsUnixSocket()
        return socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)

    def ping(self) -> dict[str, Any]:
        """Check that the native query endpoint is responding."""

        response, _ = self._request(_PING, {})
        return response

    def service(self, action: str, **arguments: Any) -> dict[str, Any]:
        """Run one bounded map-management operation in the owning ``mapd``."""

        action_value = str(action or "").strip()
        if not action_value:
            raise ValueError("action must be a non-empty string")
        body: dict[str, Any] = {"action": action_value}
        body.update(arguments)
        try:
            response, _ = self._request(_SERVICE, body)
            return response
        except MapClientError as exc:
            # Domain failures preserve the historical service API: callers get
            # the native result object. Transport/protocol failures have no
            # response body and still raise.
            if exc.response:
                return dict(exc.response)
            raise

    def open_artifact(self, map_id: str, capability: str) -> ArtifactHandle:
        """Receive one validated, read-only map artifact descriptor."""

        return self._open_artifact({"map_id": str(map_id), "capability": str(capability)})

    def open_save_source(self, job_id: str) -> ArtifactHandle:
        """Receive the original PCD archived by a map-save operation."""

        return self._open_artifact({"job_id": str(job_id)})

    def _open_artifact(self, arguments: Mapping[str, Any]) -> ArtifactHandle:
        if not self._has_custom_connector and (
            self.transport == "zenoh"
            or (self.transport == "auto" and not os.path.exists(self.socket_path))
        ):
            deadline_ms = max(1, min(_MAX_DEADLINE_MS, int(self.timeout_s * 1000.0)))
            payload = {"action": "open_artifact"}
            payload.update(arguments)
            response = self._request_zenoh(_SERVICE, payload, deadline_ms)
            artifact = response.get("artifact")
            artifact_metadata = dict(artifact) if isinstance(artifact, Mapping) else {}
            path = str(artifact_metadata.get("path") or "").strip()
            if not path:
                raise MapClientError(
                    "artifact_path_missing",
                    "mapd did not return a validated artifact path",
                    response=response,
                )
            flags = os.O_RDONLY | getattr(os, "O_BINARY", 0)
            try:
                descriptor = os.open(path, flags)
            except OSError as exc:
                raise MapClientError(
                    "artifact_open_failed",
                    f"unable to open mapd artifact: {exc}",
                    response=response,
                ) from exc
            try:
                os.set_inheritable(descriptor, False)
                file_stat = os.fstat(descriptor)
                if not stat.S_ISREG(file_stat.st_mode):
                    raise MapClientError(
                        "artifact_not_regular",
                        "mapd artifact is not a regular file",
                        response=response,
                    )
            except Exception:
                try:
                    os.close(descriptor)
                except OSError:
                    pass
                raise
            media_type = str(
                artifact_metadata.get("media_type")
                or artifact_metadata.get("mime")
                or "application/octet-stream"
            ).strip()
            filename = str(artifact_metadata.get("filename") or os.path.basename(path) or "map.pcd").strip()
            return ArtifactHandle(
                metadata=response,
                size_bytes=int(file_stat.st_size),
                media_type=media_type,
                filename=os.path.basename(filename),
                _descriptor=descriptor,
            )

        response, descriptors = self._request(
            _OPEN_ARTIFACT,
            arguments,
            expect_fd=True,
        )
        if len(descriptors) != 1:
            _close_descriptors(descriptors)
            raise MapClientError(
                "artifact_fd_missing",
                "mapd did not return exactly one artifact file descriptor",
                response=response,
            )
        descriptor = descriptors[0]
        try:
            os.set_inheritable(descriptor, False)
            file_stat = os.fstat(descriptor)
            if not stat.S_ISREG(file_stat.st_mode):
                raise MapClientError(
                    "artifact_not_regular",
                    "mapd artifact file descriptor is not a regular file",
                    response=response,
                )
        except Exception:
            try:
                os.close(descriptor)
            except OSError:
                pass
            raise

        artifact = response.get("artifact")
        artifact_metadata = dict(artifact) if isinstance(artifact, Mapping) else {}
        media_type = str(
            artifact_metadata.get("media_type") or artifact_metadata.get("mime") or "application/octet-stream"
        ).strip()
        filename = str(artifact_metadata.get("filename") or "map.pcd").strip() or "map.pcd"
        return ArtifactHandle(
            metadata=response,
            size_bytes=int(file_stat.st_size),
            media_type=media_type,
            filename=os.path.basename(filename),
            _descriptor=descriptor,
        )

    def _request(
        self,
        opcode: int,
        arguments: Mapping[str, Any],
        *,
        expect_fd: bool = False,
    ) -> tuple[dict[str, Any], list[int]]:
        request_id = str(uuid.uuid4()).encode("ascii")
        if len(request_id) > _MAX_REQUEST_ID_BYTES:
            raise ValueError("request_id exceeds the wire limit")
        try:
            body = json.dumps(dict(arguments), separators=(",", ":"), ensure_ascii=False).encode("utf-8")
        except (TypeError, ValueError) as exc:
            raise TypeError("mapd request arguments must be JSON serializable") from exc
        if len(body) > _MAX_REQUEST_BYTES:
            raise ValueError("mapd request exceeds the size limit")
        deadline_ms = max(1, min(_MAX_DEADLINE_MS, int(self.timeout_s * 1000.0)))
        if not expect_fd and not self._has_custom_connector:
            zenoh_only = self.transport == "zenoh"
            prefer_zenoh = self.transport == "auto" and not os.path.exists(self.socket_path)
            if zenoh_only or prefer_zenoh:
                return self._request_zenoh(opcode, arguments, deadline_ms), []

        frame = (
            _REQUEST_HEADER.pack(
                _MAGIC_REQUEST,
                _VERSION,
                opcode,
                0,
                deadline_ms,
                len(request_id),
                len(body),
            )
            + request_id
            + body
        )

        try:
            transport = self._connector()
            with transport:
                transport.settimeout(self.timeout_s)
                transport.connect(self.socket_path)
                transport.sendall(frame)
                if expect_fd:
                    raw_header, descriptors = _receive_header_with_descriptors(transport)
                else:
                    raw_header = _receive_exact(transport, _RESPONSE_HEADER.size)
                    descriptors = []
                response = self._decode_response(transport, raw_header, descriptors, expect_fd)
                return response, descriptors
        except MapClientError:
            raise
        except (OSError, TimeoutError) as exc:
            if not expect_fd and not self._has_custom_connector and self.transport == "auto":
                try:
                    return self._request_zenoh(opcode, arguments, deadline_ms), []
                except MapClientError:
                    pass
            raise MapClientError(
                "mapd_unavailable",
                f"mapd query endpoint unavailable: {exc}",
            ) from exc

    def _request_zenoh(
        self,
        opcode: int,
        arguments: Mapping[str, Any],
        deadline_ms: int,
    ) -> dict[str, Any]:
        from transport.zenoh_client import (
            ZenohBusError,
            ZenohBusUnavailableError,
            shared_querier,
            shared_session,
        )

        payload: dict[str, Any] = {"action": "ping"} if opcode == _PING else dict(arguments)
        try:
            session = shared_session(self.domain_id)
            if hasattr(session._lib, "lt_zbus_querier_create"):
                decoded = shared_querier(
                    self.domain_id, MAPD_QUERY_ZENOH_KEY, timeout_ms=deadline_ms
                ).get_json(payload)
            else:
                decoded = session.get_json(MAPD_QUERY_ZENOH_KEY, payload, timeout_ms=deadline_ms)
        except (ZenohBusUnavailableError, ZenohBusError, json.JSONDecodeError) as exc:
            raise MapClientError(
                "mapd_unavailable",
                f"mapd Zenoh query unavailable: {exc}",
            ) from exc
        if decoded is None:
            raise MapClientError(
                "mapd_unavailable",
                f"mapd Zenoh query timed out on {MAPD_QUERY_ZENOH_KEY}",
            )
        if decoded.get("success") is False:
            raise MapClientError(
                str(decoded.get("reason_code") or "mapd_query_failed"),
                str(decoded.get("message") or "mapd query failed"),
                response=decoded,
            )
        return decoded

    @staticmethod
    def _decode_response(
        transport: Any,
        raw_header: bytes,
        descriptors: list[int],
        expect_fd: bool,
    ) -> dict[str, Any]:
        try:
            magic, version, status_code, flags, body_size, binary_size = _RESPONSE_HEADER.unpack(raw_header)
            if magic != _MAGIC_RESPONSE or version != _VERSION:
                raise MapClientError("invalid_response", "invalid mapd response header")
            if flags & ~_HAS_FD:
                raise MapClientError("invalid_response", "unsupported mapd response flags")
            if body_size > _MAX_RESPONSE_BYTES:
                raise MapClientError("response_too_large", "mapd response exceeds the size limit")
            if binary_size:
                raise MapClientError("invalid_response", "inline binary mapd responses are not supported")
            body = _receive_exact(transport, body_size)
            try:
                decoded = json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError) as exc:
                raise MapClientError("invalid_response", "mapd returned invalid JSON") from exc
            if not isinstance(decoded, dict):
                raise MapClientError("invalid_response", "mapd response must be a JSON object")

            has_fd = bool(flags & _HAS_FD)
            if has_fd != bool(descriptors):
                raise MapClientError(
                    "invalid_response",
                    "mapd artifact file descriptor flag does not match the response",
                    response=decoded,
                )
            if has_fd and not expect_fd:
                raise MapClientError(
                    "unexpected_artifact_fd",
                    "mapd returned an unexpected artifact file descriptor",
                    response=decoded,
                )
            if status_code != 0:
                raise MapClientError(
                    str(decoded.get("reason_code") or "mapd_query_failed"),
                    str(decoded.get("message") or "mapd query failed"),
                    response=decoded,
                )
            return decoded
        except Exception:
            _close_descriptors(descriptors)
            descriptors.clear()
            raise


def _receive_exact(transport: Any, size: int) -> bytes:
    chunks = bytearray()
    while len(chunks) < size:
        block = transport.recv(size - len(chunks))
        if not block:
            raise MapClientError("connection_closed", "mapd closed the connection early")
        chunks.extend(block)
    return bytes(chunks)


def _receive_header_with_descriptors(transport: Any) -> tuple[bytes, list[int]]:
    recvmsg = getattr(transport, "recvmsg", None)
    if not callable(recvmsg):
        raise MapClientError(
            "fd_passing_unsupported",
            "this platform cannot receive a map artifact file descriptor",
        )
    descriptor_bytes = array.array("i").itemsize
    ancillary_size = socket.CMSG_SPACE(descriptor_bytes * 2) if hasattr(socket, "CMSG_SPACE") else descriptor_bytes * 8
    header, ancillary, message_flags, _address = recvmsg(
        _RESPONSE_HEADER.size,
        ancillary_size,
    )
    descriptors: list[int] = []
    try:
        for level, kind, payload in ancillary:
            if level != socket.SOL_SOCKET or kind != _SCM_RIGHTS:
                continue
            usable_size = len(payload) - (len(payload) % descriptor_bytes)
            values = array.array("i")
            values.frombytes(payload[:usable_size])
            descriptors.extend(int(value) for value in values)
        if message_flags & getattr(socket, "MSG_CTRUNC", 0):
            raise MapClientError(
                "invalid_response",
                "mapd descriptor response was truncated",
            )
        if len(header) < _RESPONSE_HEADER.size:
            header += _receive_exact(transport, _RESPONSE_HEADER.size - len(header))
        if len(descriptors) > 1:
            raise MapClientError(
                "invalid_response",
                "mapd returned more than one artifact file descriptor",
            )
        return header, descriptors
    except Exception:
        _close_descriptors(descriptors)
        raise


def _close_descriptors(descriptors: list[int]) -> None:
    for descriptor in descriptors:
        try:
            os.close(descriptor)
        except OSError:
            pass


__all__ = [
    "DEFAULT_SOCKET_PATH",
    "SOCKET_PATH_ENV",
    "ArtifactHandle",
    "MapClient",
    "MapClientError",
]
