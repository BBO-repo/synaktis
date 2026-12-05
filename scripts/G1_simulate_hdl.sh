#!/usr/bin/env bash
# G1 of the guide in one go: compiles and simulates every HDL source, in the guide's order, from an empty
# build/sim, then prints one line per step and a summary. The full output of each step is kept in
# build/sim/logs/<step>.log.
#
# Usage, from the synaktis folder, in a terminal where the Vivado environment is loaded (E2), with the
# Python environment (E4) and the external sources (F1) ready:
#   scripts/G1_simulate_hdl.sh            clears build/sim, then runs every step
#   scripts/G1_simulate_hdl.sh --keep     keeps build/sim (faster: the work library is reused)
# Exit code: 0 if every step passes, 1 otherwise.
set -u -o pipefail
cd "$(dirname "$0")/.."

SIM=build/sim
LOGS=$SIM/logs
PY=.venv/bin/python
ADI=external/adi-hdl/library

# Prerequisites
missing=0
for tool in xvhdl xvlog xelab xsim; do
    command -v "$tool" > /dev/null || { echo "missing: $tool (load the Vivado environment, guide E2)"; missing=1; }
done
[ -x "$PY" ] || { echo "missing: $PY (guide E4)"; missing=1; }
[ -f "$ADI/util_rfifo/util_rfifo.v" ] || { echo "missing: $ADI (guide F1)"; missing=1; }
[ "$missing" = 0 ] || exit 1

if [ "${1:-}" != "--keep" ]; then
    rm -rf "$SIM"
fi
mkdir -p "$LOGS"

# Helpers: compile VHDL files of hdl/, elaborate and run a testbench, generate vectors
compile() {
    local files=()
    for f in "$@"; do files+=("../../hdl/$f"); done
    (cd "$SIM" && xvhdl --2008 "${files[@]}")
}
simulate() {
    (cd "$SIM" && xelab "work.$1" -s "$1" && xsim "$1" -R)
}
wrapper() {
    (cd "$SIM" && xvlog "../../hdl/$1.v" && xelab "work.$1" -s "$1")
}
vectors() {
    "$PY" pc/fixed_point_models.py "$1" -o "$SIM"
}

# step NAME EXPECTED COMMAND...: runs COMMAND, logged; passes if it succeeds, if every pattern of
# EXPECTED (separated by ';') is found in the log, and if the log has no ERROR, Failure or FAIL line
n_pass=0
n_fail=0
failed=()
step() {
    local name=$1 expected=$2 log=$LOGS/$1.log start=$SECONDS ok=1
    shift 2
    "$@" > "$log" 2>&1 || ok=0
    IFS=';' read -ra patterns <<< "$expected"
    for p in "${patterns[@]}"; do
        grep -qE -- "$p" "$log" || ok=0
    done
    grep -qE '^ERROR|Failure:|^FAIL$' "$log" && ok=0
    if [ "$ok" = 1 ]; then
        n_pass=$((n_pass + 1))
        local info
        info=$(grep -oE 'RESULT: PASS.*' "$log" | tail -1)
        [ -n "$info" ] || info=$(grep -oE 'Built simulation snapshot.*' "$log" | tail -1)
        [ -n "$info" ] || info="compiled"
        printf '  PASS  %-22s %4ds  %s\n' "$name" $((SECONDS - start)) "$info"
    else
        n_fail=$((n_fail + 1))
        failed+=("$name")
        printf '  FAIL  %-22s %4ds  see %s\n' "$name" $((SECONDS - start)) "$log"
    fi
}

echo "G1: simulate the HDL sources (logs in $LOGS)"

# Compile only: packages, and blocks without a testbench of their own
step fixed_point_pkg    "Analyzing VHDL" compile fixed_point_pkg.vhd
step sine_table_pkg     "Analyzing VHDL" compile sine_table_pkg.vhd
step half_band_coef_pkg "Analyzing VHDL" compile half_band_coef_pkg.vhd
step polyphase_coef_pkg "Analyzing VHDL" compile polyphase_coef_pkg.vhd
step fir16_pkg          "Analyzing VHDL" compile fir16_pkg.vhd
step fir16_shared       "Analyzing VHDL" compile fir16_shared.vhd
step half_band          "Analyzing VHDL" compile half_band.vhd

# Blocks compared with the Python model (vectors generated first)
for block in complex_mult nco chirp additive_pilot waveform_table polyphase_delay fir_equalizer decimator; do
    run_block() { vectors "$1" && compile "$1.vhd" "tb_$1.vhd" && simulate "tb_$1"; }
    step "$block" "RESULT: PASS block=$block" run_block "$block"
done

# Self-checking testbenches, and block design wrappers
run_safety() { compile safety.vhd tb_safety.vhd && simulate tb_safety; }
step safety      "RESULT: PASS block=safety" run_safety
step safety_bd   "Built simulation snapshot safety_bd" wrapper safety_bd
run_timebase() { compile timebase.vhd tb_timebase.vhd && simulate tb_timebase; }
step timebase    "RESULT: PASS block=timebase" run_timebase
step timebase_bd "Built simulation snapshot timebase_bd" wrapper timebase_bd

# RX beam: testbench, then the Python model of the whole chain
run_rx_bf() { compile rx_bf.vhd tb_rx_bf.vhd && simulate tb_rx_bf && "$PY" pc/rx_bf_model.py "$SIM"; }
step rx_bf       "RESULT: PASS block=rx_bf;^PASS$" run_rx_bf
step rx_bf_bd    "Built simulation snapshot rx_bf_bd" wrapper rx_bf_bd

# TX waveform engine: ADI DAC FIFO, testbench, Python model, delay and equalizer check
run_wte() {
    (cd "$SIM" && xvlog "../../$ADI/common/ad_mem.v" "../../$ADI/util_rfifo/util_rfifo.v") \
        && compile wte.vhd tb_wte.vhd && simulate tb_wte \
        && "$PY" pc/wte_model.py "$SIM" && "$PY" pc/wte_delay_check.py "$SIM"
}
step wte         "RESULT: PASS block=wte;^PASS$" run_wte
step wte_bd      "Built simulation snapshot wte_bd" wrapper wte_bd

echo "G1: $n_pass passed, $n_fail failed${failed[*]:+ (${failed[*]})}"
[ "$n_fail" = 0 ]
