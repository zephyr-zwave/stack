# x86-64 Linux environment for the simulated tests: twister, CMake and a host GCC, which builds the
# 32-bit programs of BabbleSim. 26.04 is the first LTS whose Node.js is new enough for zwave-js.
FROM --platform=linux/amd64 ubuntu:26.04

ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
	gcc g++ gcc-multilib g++-multilib make cmake ninja-build \
	device-tree-compiler git file python3 python3-venv \
	nodejs npm \
	&& rm -rf /var/lib/apt/lists/*

# Python modules the Zephyr build scripts and twister import (subset of
# zephyr/scripts/requirements-*.txt).
RUN python3 -m venv /opt/venv && /opt/venv/bin/pip install --no-cache-dir \
	west pyelftools PyYAML pykwalify jsonschema packaging anytree tabulate intelhex psutil \
	semver colorama ply pytest junitparser python-dotenv natsort pyserial requests
ENV PATH=/opt/venv/bin:$PATH

# zwave-js, the host of the Serial API test, and its simulated clock. The link in the root folder
# is for Node.js, which looks for modules in every parent folder of a script.
RUN npm install --prefix /opt/zwjs --no-audit --no-fund \
	zwave-js@15.34.1 @sinonjs/fake-timers@15.5.0 && ln -s /opt/zwjs/node_modules /node_modules

# The west workspace is mounted at /work.
ENV ZEPHYR_BASE=/work/zephyr \
	ZEPHYR_TOOLCHAIN_VARIANT=host \
	ZEPHYR_EXTRA_MODULES="/work/zwave;/work/modules/bsim_hw_models/rail_hw_models" \
	BSIM_COMPONENTS_PATH=/work/tools/bsim/components \
	BSIM_OUT_PATH=/out/bsim
WORKDIR /work
