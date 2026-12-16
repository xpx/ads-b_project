# Pinned multi-vendor FPGA toolchain & verification container:
# - YosysHQ OSS CAD Suite (yosys, nextpnr-ecp5, ecppack, ecppll, verilator)
# - JDK 21 + pre-warmed ./millw & Coursier SpinalHDL cache
# - Python 3.12 + uv virtualenv (/opt/venv) with FuseSoC, Edalize, cocotb, pytest, ruff
FROM ghcr.io/astral-sh/uv:0.13.8 AS uv_bin

FROM ubuntu:24.04

ARG DEBIAN_FRONTEND=noninteractive
ARG OSS_CAD_TAG=2026-12-12
ARG OSS_CAD_DATE=20261212

# 1. System toolchain & JDK 21
RUN apt-get update && apt-get install -y --no-install-recommends \
    openjdk-21-jdk-headless \
    build-essential \
    g++ \
    make \
    git \
    curl \
    ca-certificates \
    xz-utils \
    python3 \
    python3-dev \
    python3-venv \
    && rm -rf /var/lib/apt/lists/*

# 2. Pinned YosysHQ OSS CAD Suite (/opt/oss-cad-suite)
RUN mkdir -p /opt && \
    curl -fsSL "https://github.com/YosysHQ/oss-cad-suite-build/releases/download/${OSS_CAD_TAG}/oss-cad-suite-linux-x64-${OSS_CAD_DATE}.tgz" \
    | tar -xz -C /opt && \
    test -x /opt/oss-cad-suite/bin/yosys && \
    test -x /opt/oss-cad-suite/bin/nextpnr-ecp5 && \
    test -x /opt/oss-cad-suite/bin/ecppack && \
    test -x /opt/oss-cad-suite/bin/ecppll && \
    test -x /opt/oss-cad-suite/bin/verilator

# 3. Pinned uv & locked Python environment (/opt/venv)
COPY --from=uv_bin /uv /uvx /usr/local/bin/

ENV UV_PROJECT_ENVIRONMENT=/opt/venv \
    UV_LINK_MODE=copy \
    UV_PYTHON_DOWNLOADS=never \
    COURSIER_CACHE=/opt/cache/coursier \
    XDG_CACHE_HOME=/opt/cache \
    PATH="/opt/venv/bin:/opt/oss-cad-suite/bin:${PATH}"

WORKDIR /tmp/py-setup
COPY pyproject.toml uv.lock ./
RUN uv sync --frozen --no-install-project --python /usr/bin/python3 && \
    rm -rf /tmp/py-setup

# Verify Verilator >= 5.0 and core OSS CAD + Python CLI tools
RUN verilator --version | grep -Eq 'Verilator [5-9]\.' && \
    yosys -V && \
    nextpnr-ecp5 --version && \
    ecppack --version && \
    ecppll -h >/dev/null && \
    fusesoc --version

# 4. Pre-warm ./millw launcher + Coursier cache (Scala 2.13.15 + SpinalHDL 1.15.1 + ScalaTest)
WORKDIR /tmp/mill-warm
COPY fpga/core/build.mill fpga/core/.mill-version fpga/core/millw ./
RUN mkdir -p dsp core test /opt/cache/coursier /opt/cache/mill && \
    chmod +x ./millw && \
    ./millw --no-server adsb.compileClasspath && \
    ./millw --no-server adsb.test.compileClasspath && \
    rm -rf /tmp/mill-warm && \
    chmod -R a+rwX /opt/cache /opt/venv

ENV PYTHONPATH=/work \
    HOME=/tmp

WORKDIR /work
CMD ["bash"]
