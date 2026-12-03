#!/usr/bin/env bash
set -e
cd "$(dirname "$0")/.."
NIC=${1:?Usage: bash scripts/probe.sh NIC}
[[ "$NIC" != lo && -d "/sys/class/net/$NIC" ]] || exit 2
SDKLIB="$PWD/vendor/unitree_sdk2/thirdparty/lib/$(uname -m)"
exec env -u CYCLONEDDS_URI LD_LIBRARY_PATH="$SDKLIB" ./build/g1_probe "$NIC"
