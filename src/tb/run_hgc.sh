#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."

run_test() {
  local top=$1 sources=$2 test_id=$3
  local work="src/tb/build/$top"
  mkdir -p "$work"

  if ! xrun -64bit -sv -timescale 1ns/1ps -access +rw +incdir+src/tb \
      -f "$sources" "src/tb/$top.sv" -top "$top" "+test=$test_id" \
      "+trace=$work/$test_id.trace" -xmlibdirname "$work/xcelium.d" \
      -l "$work/$test_id.log" >"$work/$test_id.console" 2>&1; then
    tail -n 40 "$work/$test_id.console"
    return 1
  fi
  grep -Fx "SV $test_id PASS" "$work/$test_id.log"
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
  all) run_block; run_integration ;;
  *) echo 'Run bash src/tb/run_hgc.sh [block|integration|all]' >&2; exit 2 ;;
esac
