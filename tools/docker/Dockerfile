# Linux environment for the simulated tests: twister, CMake and a host GCC, on the host's own
# architecture.
FROM ubuntu:24.04

ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
	gcc g++ make cmake ninja-build device-tree-compiler git file python3 python3-venv \
	&& rm -rf /var/lib/apt/lists/*

# Python modules the Zephyr build scripts and twister import (subset of
# zephyr/scripts/requirements-*.txt).
RUN python3 -m venv /opt/venv && /opt/venv/bin/pip install --no-cache-dir \
	west pyelftools PyYAML pykwalify jsonschema packaging anytree tabulate intelhex psutil \
	semver colorama ply pytest junitparser python-dotenv natsort pyserial requests
ENV PATH=/opt/venv/bin:$PATH

# The west workspace is mounted at /work.
ENV ZEPHYR_BASE=/work/zephyr \
	ZEPHYR_TOOLCHAIN_VARIANT=host \
	ZEPHYR_EXTRA_MODULES="/work/zwave;/work/modules/bsim_hw_models/rail_hw_models" \
	BSIM_COMPONENTS_PATH=/work/tools/bsim/components \
	BSIM_OUT_PATH=/out/bsim
WORKDIR /work
