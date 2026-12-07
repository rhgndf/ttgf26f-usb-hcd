#!/bin/bash
# Rough area estimate: synthesize src/*.v with yosys against the gf180mcu
# 7-track standard cells' typical-corner liberty from the ciel PDK and print
# the total cell area in um^2. The SRAM macro is a black box: its area
# (301.30 x 224.93 um) is not included.
# Uses yosys from the LibreLane docker image (same version as the harden flow).
#
# Usage: scripts/area.sh            # whole design
#        scripts/area.sh usb_sie    # single module (must still read all sources)
set -e
REPO="$(cd "$(dirname "$0")/.." && pwd)"
PDK_VER=54435919abffb937387ec956209f9cf5fd2dfbee
PDK_ROOT="${PDK_ROOT:-$HOME/.ciel}"
LIB="$PDK_ROOT/ciel/gf180mcu/versions/$PDK_VER/gf180mcuD/libs.ref/gf180mcu_fd_sc_mcu7t5v0/lib/gf180mcu_fd_sc_mcu7t5v0__tt_025C_3v30.lib"
SRAM="$REPO/macro/gf180mcu_ocd_ip_sram__sram256x8m8wm1/gf180mcu_ocd_ip_sram__sram256x8m8wm1__blackbox_pp.v"
TOP="${1:-$(grep -E '^\s*top_module' "$REPO/info.yaml" | sed 's/.*"\(.*\)".*/\1/')}"
IMAGE=ghcr.io/librelane/librelane:3.0.14

docker run --rm -i -v "$REPO/src":/src -v "$LIB":/liberty.lib:ro \
    -v "$SRAM":/sram.v:ro "$IMAGE" \
    yosys -Q -T -p "
        read_verilog -lib /sram.v;
        read_verilog /src/*.v;
        synth -top $TOP -flatten;
        dfflibmap -liberty /liberty.lib;
        abc -liberty /liberty.lib;
        stat -liberty /liberty.lib;
    " 2>&1 | grep -v "^$" | tail -40
