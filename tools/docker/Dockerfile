# x86-64 Linux environment for the simulated tests: twister, CMake and a host GCC, which builds the
# 32-bit programs of BabbleSim. Not 26.04: its tar does not work where x86-64 is emulated.
FROM --platform=linux/amd64 ubuntu:24.04

ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
	gcc g++ gcc-multilib g++-multilib make cmake ninja-build \
	device-tree-compiler git file python3 python3-venv \
	npm \
	&& rm -rf /var/lib/apt/lists/*

# Python modules the Zephyr build scripts and twister import (subset of
# zephyr/scripts/requirements-*.txt).
RUN python3 -m venv /opt/venv && /opt/venv/bin/pip install --no-cache-dir \
	west pyelftools PyYAML pykwalify jsonschema packaging anytree tabulate intelhex psutil \
	semver colorama ply pytest junitparser python-dotenv natsort pyserial requests
ENV PATH=/opt/venv/bin:$PATH

# zwave-js, the host of the Serial API test, and its simulated clock. The link in the root folder
# is for Node.js, which looks for modules in every parent folder of a script. zwave-js needs a newer
# Node.js than Ubuntu's.
RUN npm install --prefix /opt/zwjs --no-audit --no-fund \
	node-linux-x64@22.22.1 zwave-js@15.34.1 @sinonjs/fake-timers@15.5.0 && \
	ln -s /opt/zwjs/node_modules /node_modules && \
	ln -s /opt/zwjs/node_modules/node-linux-x64/bin/node /usr/local/bin/node

# The west workspace is mounted at /work; its owner need not be this container's user.
RUN git config --system --add safe.directory '*'
ENV ZEPHYR_BASE=/work/zephyr \
	ZEPHYR_TOOLCHAIN_VARIANT=host \
	ZEPHYR_EXTRA_MODULES="/work/zwave;/work/modules/bsim_hw_models/rail_hw_models" \
	BSIM_COMPONENTS_PATH=/work/tools/bsim/components \
	BSIM_OUT_PATH=/out/bsim
WORKDIR /work
