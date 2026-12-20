#!/bin/sh
# Run a command in the Linux test container, e.g.:
#   zwave/tools/docker/run.sh west twister -p native_sim/native/64 -T zwave/tests
# The west workspace (parent of zwave/) is mounted at /work; build output goes to a volume.
set -e
here=$(cd "$(dirname "$0")" && pwd)
ws=$(cd "$here/../../.." && pwd)

docker build -q -t zwave-native "$here" >/dev/null
exec docker run --rm -v "$ws":/work -v zwave-native-out:/out zwave-native sh -c "$*"
