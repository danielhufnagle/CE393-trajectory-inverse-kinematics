#!/usr/bin/env bash
# Runs the HGC tests with Xcelium (default) or Icarus Verilog 13+:
#   bash src/tb/run_hgc.sh [block|integration|all]
#   SIM=icarus bash src/tb/run_hgc.sh [block|integration|all]
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
SIM=${SIM:-xcelium}

run_test() {
    local top=$1 sources=$2 test_id=$3
    local work="src/tb/build/$SIM/$top"
    mkdir -p "$work"

    case $SIM in
    xcelium)
        if ! xrun -64bit -sv -timescale 1ns/1ps -access +rw +incdir+src/tb \
            -f "$sources" "src/tb/$top.sv" -top "$top" "+test=$test_id" \
            "+trace=$work/$test_id.trace" -xmlibdirname "$work/xcelium.d" \
            -l "$work/$test_id.log" >"$work/$test_id.console" 2>&1; then
            tail -n 40 "$work/$test_id.console"
            return 1
        fi
        ;;
    icarus)
        # The "sorry: constant selects" and "unique/unique0" notes are informational.
        if ! iverilog -g2012 -I src/tb -s "$top" -o "$work/sim.vvp" \
            -f "$sources" "src/tb/$top.sv" >"$work/$test_id.console" 2>&1; then
            grep -v 'sorry:' "$work/$test_id.console" | tail -n 40
            return 1
        fi
        vvp -n "$work/sim.vvp" "+test=$test_id" "+trace=$work/$test_id.trace" \
            >"$work/$test_id.log" 2>&1 || true
        ;;
    *)
        echo "unknown SIM=$SIM (xcelium or icarus)" >&2
        exit 2
        ;;
    esac
    if ! grep -Fx "SV $test_id PASS" "$work/$test_id.log"; then
        tail -n 20 "$work/$test_id.log"
        return 1
    fi
}

# Michael's APB and ZGS tests use an IK stub.
run_block() {
    run_test tb_hgc_block src/tb/hgc_block.f B-01
    run_test tb_hgc_block src/tb/hgc_block.f B-02
}

# The group test builds with Daniel's real IK.
run_integration() {
    run_test tb_hgc_integration src/rtl/hgc.f I-03
}

case ${1:-all} in
block) run_block ;;
integration) run_integration ;;
all)
    run_block
    run_integration
    ;;
*)
    echo 'Run [SIM=icarus] bash src/tb/run_hgc.sh [block|integration|all]' >&2
    exit 2
    ;;
esac
