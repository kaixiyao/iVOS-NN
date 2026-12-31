#!/usr/bin/env bash
set -eo pipefail
if (( $# )); then echo "usage: ./run_host.sh" >&2; exit 1; fi
source /tools/Xilinx/Vitis/2024.2/settings64.sh
source /opt/xilinx/xrt/setup.sh
set -u
export LIBRARY_PATH=/usr/lib/x86_64-linux-gnu
ulimit -s unlimited

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"
XCLBIN_PATH="$SCRIPT_DIR/../hlsKernel/output/map_hw_kernel.xclbin"
test -s "$XCLBIN_PATH"
make all > build.log 2>&1
if fuser /dev/dri/renderD128 /dev/dri/card0 >/dev/null 2>&1; then
    echo "FPGA device is busy" >&2
    exit 1
fi
printf 'Y\n' | xbutil reset -d 0000:02:00.1 -t user > reset.log 2>&1
rg -q 'Successfully reset Device' reset.log
./build_temp/host.exe "$XCLBIN_PATH" | tee run.log
