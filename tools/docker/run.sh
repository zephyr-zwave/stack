#!/bin/sh
# Run a command in the x86-64 Linux test container, e.g.:
#   zwave/tools/docker/run.sh west twister -p efr32zg23_bsim --fixture bsim_multi_test -T zwave/tests
# The west workspace (parent of zwave/) is mounted at /work; build output goes to a volume.
set -e
here=$(cd "$(dirname "$0")" && pwd)
ws=$(cd "$here/../../.." && pwd)

docker build -q --platform linux/amd64 -t zwave-bsim "$here" >/dev/null
exec docker run --rm --platform linux/amd64 \
	-v "$ws":/work -v zwave-bsim-out:/out \
	zwave-bsim sh -c "$*"
