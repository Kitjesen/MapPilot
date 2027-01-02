# LingTu native Product build shortcuts

.PHONY: help build build-rust build-fast build-web package-web build-debug test test-python test-native clean install health format lint py-lint py-format py-fix mapping navigation sync-version docker-build docker-run docker-stop docs check

.DEFAULT_GOAL := help

PYTHON ?= python3
PYTEST_ARGS ?= -n auto --dist=load
BUILD_TYPE ?= Release
PROFILE ?= standard
LINGTU_CAMERA_DRIVER ?= orbbec_native

ifeq ($(OS),)
ifeq ($(shell uname -s 2>/dev/null),Linux)
_LINGTU_RUSTFLAGS := $(shell bash scripts/build/rust_env.sh --print-rustflags)
ifneq ($(_LINGTU_RUSTFLAGS),)
export RUSTFLAGS := $(_LINGTU_RUSTFLAGS)
endif
_LINGTU_RUSTC_WRAPPER := $(shell bash scripts/build/rust_env.sh --print-wrapper)
ifneq ($(_LINGTU_RUSTC_WRAPPER),)
export RUSTC_WRAPPER := $(_LINGTU_RUSTC_WRAPPER)
endif
endif
endif

help:
	@echo "LingTu — available targets"
	@echo ""
	@echo "  Build:"
	@echo "    make build       - build the native field Product ($(BUILD_TYPE))"
	@echo "    make build-fast  - build binaries without C++ tests/LTO (fast deploy)"
	@echo "    make build-debug - build the native field Product in Debug mode"
	@echo "    make build-web   - build the independent operator UI"
	@echo "    make package-web - build and archive the operator UI under dist/"
	@echo ""
	@echo "  Test:"
	@echo "    make test        - run Python and native Rust workspace tests"
	@echo "    make test-python - run the configured pytest suite"
	@echo "    make test-native - run native Rust workspace tests via Cargo"
	@echo ""
	@echo "  Ops:"
	@echo "    make install     - install the canonical native field services"
	@echo "    make mapping     - bring up the stack and switch to map mode"
	@echo "    make navigation MAP=<name> - bring up the stack and switch to nav with a saved map"
	@echo "    make health      - run the system health check"
	@echo "    make clean       - remove local build artifacts"
	@echo ""
	@echo "  Code quality:"
	@echo "    make format      - format C++ sources"
	@echo "    make lint        - run Python lint checks"
	@echo ""

CARGO_PREBUILT_PROFILE := $(if $(filter Debug debug,$(BUILD_TYPE)),debug,release)
CARGO_SKIP_ENV := LINGTU_SKIP_CARGO_BUILD=1 LINGTU_PREBUILT_CARGO_PROFILE="$(CARGO_PREBUILT_PROFILE)"

build-rust:
	@bash -c ' \
	  set -euo pipefail; \
	  source scripts/build/cargo_fast.sh; \
	  lingtu_cargo_fast_env; \
	  if ! command -v cargo >/dev/null 2>&1; then \
	    echo "ERROR: cargo is required to build the native Rust workspace." >&2; \
	    exit 2; \
	  fi; \
	  echo "Pre-building unified Rust workspace into $${CARGO_TARGET_DIR} ($(CARGO_PREBUILT_PROFILE))..."; \
	  pkgs=(-p lingtu_pointcloud_codec -p lingtu_vision_core -p lingtu_zenoh_bus \
	        -p lingtu_inspection_core_rs -p lingtu_nav_client -p lingtu_nav_rt \
	        -p lingtu_traversability_rt -p lingtu_explore_rt -p lingtu_operator_keyboard \
	        -p lingtu_map_core_rs -p lingtu_maps_rt -p lingtu_recording_cli \
	        -p lingtu_gnss_dds -p lingtu_livox_lidar -p lingtu_motion_core_rs \
	        -p lingtu_slam_rt -p lingtu_map_opt_core -p lingtu_camera_rt -p lingtu_gateway); \
	  case "$$(uname -s)" in \
	    MINGW*|MSYS*|CYGWIN*|Windows_NT) \
	      bins=(--bins) ;; \
	    *) \
	      bins=(--bin lingtu_dds_probe --bin slamd --bin slamctl \
	            --bin navd --bin lingtu_traversability_dds --bin lingtu_explore_dds \
	            --bin lingtu_nav_control --bin lingtu_operator_keyboard \
	            --bin mapd --bin prune --bin lingtu_recorder --bin lingtu_gnss_dds \
	            --bin livox_sdk2_stream --bin lingtu_driver \
	            --bin lingtu_camera_dds --bin lingtu_gateway) ;; \
	  esac; \
	  if [ "$${LINGTU_SKIP_CAMERA_VIDEO:-0}" != "1" ]; then \
	    pkgs+=(-p lingtu_whep); \
	    if [ "$${bins[0]}" != "--bins" ]; then bins+=(--bin lingtu_whep --bin lingtu_video_enc --bin lingtu_camera_webrtc); fi; \
	  fi; \
	  cargo build $(if $(filter Debug debug,$(BUILD_TYPE)),,--release) \
	    "$${LINGTU_CARGO_COMMON_ARGS[@]}" "$${pkgs[@]}" --lib "$${bins[@]}" \
	'

build:
	@echo "Building native field Product ($(BUILD_TYPE))..."
	@$(MAKE) build-rust BUILD_TYPE="$(BUILD_TYPE)"
	@CMAKE_BUILD_TYPE="$(BUILD_TYPE)" $(CARGO_SKIP_ENV) LINGTU_LIVOX_SDK2_STREAM_BUILD_DDS=ON bash scripts/build/build_livox_sdk2_stream.sh
	@CMAKE_BUILD_TYPE="$(BUILD_TYPE)" $(CARGO_SKIP_ENV) LINGTU_PREBUILT_CARGO_BINS=all LINGTU_SLAM_BUILD_DDS_RUNTIME=ON bash scripts/build/build_slam_core.sh
	@if [ -f scripts/build/build_mapd.sh ]; then CMAKE_BUILD_TYPE="$(BUILD_TYPE)" $(CARGO_SKIP_ENV) LINGTU_PREBUILT_CARGO_BINS=all bash scripts/build/build_mapd.sh; fi
	@if [ -f scripts/build/build_map_opt.sh ]; then CMAKE_BUILD_TYPE="$(BUILD_TYPE)" $(CARGO_SKIP_ENV) bash scripts/build/build_map_opt.sh; fi
	@CMAKE_BUILD_TYPE="$(BUILD_TYPE)" $(CARGO_SKIP_ENV) bash scripts/build/build_dds_probe.sh
	@CMAKE_BUILD_TYPE="$(BUILD_TYPE)" $(CARGO_SKIP_ENV) bash scripts/build/build_gateway_rt.sh
	@case "$(LINGTU_CAMERA_DRIVER)" in \
	  orbbec_native) \
	    if [ ! -d build/deps/orbbec-sdk/include/libobsensor ]; then bash scripts/build/fetch_orbbec_sdk.sh; fi; \
	    CMAKE_BUILD_TYPE="$(BUILD_TYPE)" bash scripts/build/build_orbbec_native.sh ;; \
	  realsense_native) CMAKE_BUILD_TYPE="$(BUILD_TYPE)" bash scripts/build/build_realsense_native.sh ;; \
	  *) echo "Unsupported camera driver: $(LINGTU_CAMERA_DRIVER)" >&2; exit 2 ;; \
	esac
	@CMAKE_BUILD_TYPE="$(BUILD_TYPE)" $(CARGO_SKIP_ENV) bash scripts/build/build_camera_dds.sh
	@if [ "$${LINGTU_SKIP_CAMERA_VIDEO:-0}" != "1" ]; then CMAKE_BUILD_TYPE="$(BUILD_TYPE)" $(CARGO_SKIP_ENV) bash scripts/build/build_camera_video.sh; fi
	@CMAKE_BUILD_TYPE="$(BUILD_TYPE)" $(CARGO_SKIP_ENV) bash scripts/build/build_gnss_dds.sh
	@CMAKE_BUILD_TYPE="$(BUILD_TYPE)" $(CARGO_SKIP_ENV) LINGTU_PREBUILT_CARGO_BINS=all bash scripts/build/build_nav_endpoint.sh
	@CMAKE_BUILD_TYPE="$(BUILD_TYPE)" $(if $(filter go2,$(LINGTU_DRIVER_BACKEND)),,$(CARGO_SKIP_ENV)) bash scripts/build/build_driver.sh
	@CMAKE_BUILD_TYPE="$(BUILD_TYPE)" $(CARGO_SKIP_ENV) LINGTU_PREBUILT_CARGO_BINS=all LINGTU_RECORDING_BUILD_DDS=ON bash scripts/build/build_native_recording.sh
	@$(CARGO_SKIP_ENV) bash scripts/build/build_python_kernels.sh
	@echo "Native field Product build complete."

build-web:
	@npm --prefix web ci --silent
	@npm --prefix web run build

package-web:
	@npm --prefix web ci --silent
	@LINGTU_RELEASE_COMPRESS=1 npm --prefix web run build
	@mkdir -p dist
	@tar -czf "dist/lingtu-$$(cat VERSION)-web.tar.gz" -C web/dist .

build-fast:
	@CARGO_PROFILE_RELEASE_LTO="$${CARGO_PROFILE_RELEASE_LTO:-false}" LINGTU_SKIP_TESTS=1 LINGTU_ENABLE_IPO=OFF $(MAKE) build

build-debug:
	@$(MAKE) build BUILD_TYPE=Debug

test: test-python test-native

test-python:
	@$(PYTHON) -m pytest $(PYTEST_ARGS)

test-native:
	@CARGO_TARGET_DIR="$${CARGO_TARGET_DIR:-$(CURDIR)/build/cargo-target}" cargo test

clean:
	@echo "Cleaning local build artifacts..."
	@rm -rf build/ install/ log/
	@echo "Done."

install:
	@echo "Installing canonical native field services..."
	@bash scripts/deploy/thunder/install_services.sh field-cpp
	@echo "Done."

health:
	@$(PYTHON) -m lingtu.control status --json

format:
	@echo "Formatting C++ sources..."
	@find src -type f \( -name "*.cpp" -o -name "*.hpp" \) -print0 | xargs -0 clang-format -i
	@echo "Done."

lint: py-lint

py-lint:
	@ruff check src/ tests/ docs/ tools/calibration/ tools/validate/ tools/sdk/ scripts/deploy/prepare_runtime.py

py-format:
	@ruff format src/ tests/

py-fix:
	@ruff check --fix src/ tests/

mapping:
	@$(PYTHON) -m lingtu.control up --profile "$(PROFILE)" --json
	@$(PYTHON) -m lingtu.control mode map --json

navigation:
	$(if $(strip $(MAP)),,$(error MAP is required; use: make navigation MAP=<saved-map>))
	@$(PYTHON) -m lingtu.control up --profile "$(PROFILE)" --json
	@$(PYTHON) -m lingtu.control mode nav --map "$(MAP)" --json

sync-version:
	@bash scripts/deploy/sync_versions.sh

docker-build:
	@docker build -f docker/Dockerfile -t lingtu:latest .

docker-run:
	@docker compose -f docker/docker-compose.dev.yml up -d dev

docker-stop:
	@docker compose -f docker/docker-compose.dev.yml stop dev

docs:
	@echo "LingTu documentation indexes:"
	@echo "  docs/README.md"
	@echo "  docs/architecture.md"
	@echo "  config/system/README.md"
	@echo "  src/lingtu/README.md"

check: build test lint health
