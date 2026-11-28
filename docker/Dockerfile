# =============================================================================
# LingTu native multi-stage image
#
# Targets:
#   build   - compile and test the native DDS field binaries
#   runtime - Python Host/Gateway plus the compiled native artifacts
#   test    - runtime image with the project's development test extra
# =============================================================================

ARG UBUNTU_VERSION=22.04
ARG UV_VERSION=0.10.12

FROM ghcr.io/astral-sh/uv:${UV_VERSION} AS uv

FROM ubuntu:${UBUNTU_VERSION} AS build

ARG DEBIAN_FRONTEND=noninteractive
ENV LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    UV_PROJECT_ENVIRONMENT=/opt/lingtu-venv \
    UV_PYTHON_DOWNLOADS=never \
    PATH=/opt/lingtu-venv/bin:${PATH}

COPY --from=uv /uv /usr/local/bin/uv

RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    ca-certificates \
    cmake \
    curl \
    libeigen3-dev \
    libgrpc++-dev \
    libgtest-dev \
    liboctomap-dev \
    libopencv-dev \
    libpcl-dev \
    libprotobuf-dev \
    libtbb-dev \
    libyaml-cpp-dev \
    ninja-build \
    pkg-config \
    protobuf-compiler \
    protobuf-compiler-grpc \
    python3 \
    python3-dev \
    python3-pip \
    && rm -rf /var/lib/apt/lists/*

ENV RUSTUP_HOME=/usr/local/rustup \
    CARGO_HOME=/usr/local/cargo
RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs \
    | sh -s -- -y --no-modify-path --profile minimal --default-toolchain stable
ENV PATH=/usr/local/cargo/bin:${PATH}

WORKDIR /app
COPY . .

RUN python3 -c "import sys; assert sys.version_info[:2] == (3, 10), sys.version" \
    && uv sync --locked --python /usr/bin/python3 --no-editable --extra dev --no-cache

ENV CMAKE_BUILD_TYPE=Release \
    LINGTU_BUILD_JOBS=4 \
    LINGTU_NAV_CPP_BUILD_TESTS=ON \
    LINGTU_NAV_ENDPOINT_RUN_TESTS=ON \
    LINGTU_SLAM_BUILD_DDS_RUNTIME=ON \
    LINGTU_SLAM_BUILD_TESTS=ON

ENV LINGTU_GTSAM_PREFIX=/opt/gtsam \
    CMAKE_PREFIX_PATH=/opt/gtsam
RUN bash scripts/build/prepare_gtsam.sh
RUN make build PYTHON=python3

FROM ubuntu:${UBUNTU_VERSION} AS runtime

ARG DEBIAN_FRONTEND=noninteractive
ENV LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    UV_PROJECT_ENVIRONMENT=/opt/lingtu-venv \
    UV_PYTHON_DOWNLOADS=never \
    PATH=/opt/lingtu-venv/bin:${PATH}

COPY --from=uv /uv /usr/local/bin/uv

# Development packages are intentionally installed here as a portable way to
# provide every shared library needed by the native artifacts on Ubuntu 22.04.
RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    curl \
    libgrpc++-dev \
    liboctomap-dev \
    libpcl-dev \
    libprotobuf-dev \
    libyaml-cpp-dev \
    python3 \
    python3-pip \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app
COPY . .
COPY --from=build /app/build /app/build
COPY --from=build /opt/gtsam/lib /opt/gtsam/lib

RUN python3 -c "import sys; assert sys.version_info[:2] == (3, 10), sys.version" \
    && uv sync --locked --python /usr/bin/python3 --no-editable --extra gateway --no-cache

ENV PYTHONPATH=/app/src:/app \
    PATH=/app/build/nav_endpoint:/app/build/slam_core:/app/build/maps:/app/build/dds_probe:/app/build/driver:/app/build/livox_sdk2_stream:${PATH} \
    LD_LIBRARY_PATH=/opt/gtsam/lib:/app/build/nav_endpoint:/app/build/slam_core:/app/build/maps:/app/build/driver:/app/build/livox_sdk2_stream:/usr/local/lib

FROM runtime AS test

RUN uv sync --locked --python /usr/bin/python3 --no-editable --extra gateway --extra dev --no-cache

CMD ["python3", "-m", "pytest", "tests/runtime/", "-q", "-x"]
