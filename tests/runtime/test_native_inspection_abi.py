import ctypes
import re
from pathlib import Path

import pytest

from nav.adapters.native import inspection_store as native_inspection


class _FakeFunction:
    def __init__(self, result=None):
        self.result = result
        self.argtypes = None
        self.restype = None
        self.calls = []

    def __call__(self, *args):
        self.calls.append(args)
        return self.result


class _FakeInspectionLibrary:
    def __init__(self, *, abi_version=None, include_abi=True):
        if include_abi:
            self.lingtu_inspection_store_abi_version = _FakeFunction(abi_version)
        self.lingtu_inspection_store_create = _FakeFunction(1)
        self.lingtu_inspection_store_destroy = _FakeFunction(None)
        self.lingtu_inspection_store_put = _FakeFunction(0)
        self.lingtu_inspection_store_delete = _FakeFunction(0)
        self.lingtu_inspection_store_get_json = _FakeFunction(None)
        self.lingtu_inspection_store_list_json = _FakeFunction(None)
        self.lingtu_inspection_store_status_json = _FakeFunction(None)
        self.lingtu_inspection_store_last_error = _FakeFunction(b"fake error")
        self.lingtu_inspection_string_free = _FakeFunction(None)


def test_native_inspection_store_checks_abi_before_store_symbols(monkeypatch, tmp_path) -> None:
    library = _FakeInspectionLibrary(abi_version=native_inspection.NATIVE_INSPECTION_STORE_ABI_VERSION)
    monkeypatch.setattr(native_inspection, "_load_library", lambda: library)

    store = native_inspection.NativeInspectionStore(tmp_path)
    store.close()

    assert library.lingtu_inspection_store_abi_version.calls == [()]
    assert library.lingtu_inspection_store_create.calls == [(str(tmp_path).encode("utf-8"),)]


def test_native_inspection_store_fails_when_abi_metadata_missing(monkeypatch, tmp_path) -> None:
    library = _FakeInspectionLibrary(include_abi=False)
    monkeypatch.setattr(native_inspection, "_load_library", lambda: library)

    with pytest.raises(native_inspection.InspectionNativeError) as exc:
        native_inspection.NativeInspectionStore(tmp_path)

    assert "native inspection store ABI metadata is missing" in str(exc.value)
    assert library.lingtu_inspection_store_create.calls == []


def test_native_inspection_store_fails_when_abi_version_mismatches(monkeypatch, tmp_path) -> None:
    library = _FakeInspectionLibrary(abi_version=native_inspection.NATIVE_INSPECTION_STORE_ABI_VERSION + 1)
    monkeypatch.setattr(native_inspection, "_load_library", lambda: library)

    with pytest.raises(native_inspection.InspectionNativeError) as exc:
        native_inspection.NativeInspectionStore(tmp_path)

    assert "native inspection store ABI version mismatch" in str(exc.value)
    assert library.lingtu_inspection_store_create.calls == []


def test_native_inspection_c_api_exports_store_abi_version() -> None:
    source = Path("src/kernels/nav/inspection_core/src/store_c_api.rs").read_text(encoding="utf-8")

    assert (
        f"const INSPECTION_STORE_ABI_VERSION: u32 = {native_inspection.NATIVE_INSPECTION_STORE_ABI_VERSION};"
        in source
    )
    assert 'pub extern "C" fn lingtu_inspection_store_abi_version() -> u32' in source


def test_native_inspection_put_marshals_loop_interval(monkeypatch, tmp_path) -> None:
    library = _FakeInspectionLibrary(abi_version=native_inspection.NATIVE_INSPECTION_STORE_ABI_VERSION)
    monkeypatch.setattr(native_inspection, "_load_library", lambda: library)
    captured = {}

    def put(_handle, pointer):
        route = ctypes.cast(pointer, ctypes.POINTER(native_inspection._Route)).contents
        captured["loop_interval_s"] = route.loop_interval_s
        captured["loop_count"] = route.loop_count
        return 0

    library.lingtu_inspection_store_put = put
    monkeypatch.setattr(native_inspection.NativeInspectionStore, "get", lambda *_args: captured)
    with native_inspection.NativeInspectionStore(tmp_path) as store:
        result = store.put({"id": "route-a", "map_id": "map-a", "loop_count": 2,
                            "loop_interval_s": 42.125, "points": [{"id": "point-a"}]})
    assert result == {"loop_interval_s": 42.125, "loop_count": 2}


@pytest.mark.parametrize("interval", [-1.0, float("nan"), float("inf")])
def test_route_schema_rejects_unusable_loop_interval(interval) -> None:
    from gateway.schemas import InspectionRouteRequest

    with pytest.raises(ValueError):
        InspectionRouteRequest(id="route-a", map_id="map-a", revision=1,
                               loop_interval_s=interval,
                               points=[{"id": "point-a", "x": 0.0, "y": 0.0}])


def test_route_schema_defaults_old_routes_to_no_wait() -> None:
    from gateway.schemas import InspectionRouteRecord, InspectionRouteRequest

    request = InspectionRouteRequest(id="route-a", map_id="map-a", revision=1,
                                     points=[{"id": "point-a", "x": 0.0, "y": 0.0}])
    assert request.loop_interval_s == 0.0
    assert InspectionRouteRecord(id="route-a").loop_interval_s == 0.0


def _rust_function_body(source: str, function_name: str) -> str:
    signature = source.index(f"fn {function_name}(")
    opening_brace = source.index("{", signature)
    depth = 0
    for offset, character in enumerate(source[opening_brace:], start=opening_brace):
        if character == "{":
            depth += 1
        elif character == "}":
            depth -= 1
            if depth == 0:
                return source[opening_brace + 1 : offset]
    raise AssertionError(f"unterminated Rust function body: {function_name}")


def test_every_native_inspection_c_export_has_a_catch_all_exception_boundary() -> None:
    source = Path("src/kernels/nav/inspection_core/src/store_c_api.rs").read_text(encoding="utf-8")
    assert not Path("src/kernels/nav/inspection_core/src/ffi.rs").exists()
    exports = set(
        re.findall(r'extern\s+"C"\s+fn\s+(lingtu_inspection_[a-z0-9_]+)\s*\(', source)
    )
    infallible_getters = {
        "lingtu_inspection_store_abi_version",
        "lingtu_inspection_store_last_error",
    }

    assert exports >= {
        "lingtu_inspection_store_abi_version",
        "lingtu_inspection_store_create",
        "lingtu_inspection_store_destroy",
        "lingtu_inspection_store_put",
        "lingtu_inspection_store_delete",
        "lingtu_inspection_store_get_json",
        "lingtu_inspection_store_list_json",
        "lingtu_inspection_store_status_json",
        "lingtu_inspection_store_last_error",
        "lingtu_inspection_string_free",
    }
    assert "catch_unwind(" in _rust_function_body(source, "with_handle<T>")
    assert "with_handle(" in _rust_function_body(source, "with_store_i32")
    assert "with_handle(" in _rust_function_body(source, "with_store_json")
    for export in sorted(exports):
        body = _rust_function_body(source, export)
        if export in infallible_getters:
            for forbidden in ("unwrap", "expect", "panic!", "assert"):
                assert forbidden not in body, f"{export} can panic across the C ABI"
        else:
            has_boundary = any(
                token in body for token in ("catch_unwind(", "with_handle(", "with_store_i32(", "with_store_json(")
            )
            assert has_boundary, f"{export} is missing its Rust C ABI panic boundary"
