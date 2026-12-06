#!/usr/bin/env bash
# G1 of the guide (docs/guide.html, "Simulate the HDL sources") as a script: the same commands, in the same
# order, with the same comments. Each command is wrapped in { ... } 2>&1 | tee build/sim/logs/<step>.log,
# then checked against the guide's "Expected" line (expect); a summary is printed at the end.
# Generated from the guide: change G1 in the guide first, then this script.
#
# Usage, from the repository folder, in a terminal where the Vivado environment is loaded (E2), with the
# Python environment (E4) and the external sources (F1) ready:
#   scripts/G1_simulate_hdl.sh            full output of every command, then the summary
#   scripts/G1_simulate_hdl.sh --quiet    only one PASS / FAIL line per step, then the summary
# For a clean run, remove build/sim first (rm -rf build/sim). Exit code: 0 if every step passes, 1 otherwise.
set -u -o pipefail
cd "$(dirname "$0")/.."

# --quiet: the commands' output only goes to the logs; the PASS / FAIL lines and the summary go to fd 3
exec 3>&1
QUIET=0
if [ "${1:-}" = "--quiet" ]; then
    QUIET=1
    exec 1> /dev/null
fi

n_pass=0
n_fail=0
failed=()

# step NAME: start of a step, its output goes to build/sim/logs/NAME.log
step() {
    STEP=$1
    OUT=build/sim/logs/$1.log
    mkdir -p build/sim/logs
    echo
    echo "==================== $1"
}

# expect [PATTERN...]: the step passes if the command succeeded, if its output has no ERROR, Failure or FAIL
# line, and if every PATTERN (from the guide's Expected line) is found in it
expect() {
    local status=${PIPESTATUS[0]} ok=1
    [ "$status" = 0 ] || ok=0
    grep -qE '^ERROR|Failure:|^FAIL$' "$OUT" && ok=0
    for p in "$@"; do
        grep -qE -- "$p" "$OUT" || { ok=0; echo ">>> missing: $p" >&3; }
    done
    if [ "$ok" = 1 ]; then
        n_pass=$((n_pass + 1))
        printf '>>> %-25s PASS\n' "$STEP:" >&3
    else
        n_fail=$((n_fail + 1))
        failed+=("$STEP")
        printf '>>> %-25s FAIL (see %s)\n' "$STEP:" "$OUT" >&3
    fi
}

mkdir -p build/sim

# Run the simulation inside build/sim and come back to the repository folder automatically

# Compile only: packages, and blocks without a testbench of their own;
# they are checked by the testbenches of the blocks that use them

# Arithmetic conventions (widths, rounding, saturation), checked by every block testbench
step dsp_fixed_point_pkg
{
(cd build/sim && xvhdl --2008 ../../hdl/src/dsp_fixed_point_pkg.vhd)
} 2>&1 | tee "$OUT"
expect
# Sine table, checked by the NCO and chirp testbenches
step tx_sine_table_pkg
{
(cd build/sim && xvhdl --2008 ../../hdl/src/tx_sine_table_pkg.vhd)
} 2>&1 | tee "$OUT"
expect
# Half-band filter coefficients, checked by the decimator testbench
step rx_half_band_coef_pkg
{
(cd build/sim && xvhdl --2008 ../../hdl/src/rx_half_band_coef_pkg.vhd)
} 2>&1 | tee "$OUT"
expect
# Polyphase fractional-delay filter coefficients, checked by the polyphase delay testbench
step dsp_polyphase_coef_pkg
{
(cd build/sim && xvhdl --2008 ../../hdl/src/dsp_polyphase_coef_pkg.vhd)
} 2>&1 | tee "$OUT"
expect
# Types and accumulator width of the 16-tap FIR, checked by the polyphase delay testbench
step dsp_fir16_pkg
{
(cd build/sim && xvhdl --2008 ../../hdl/src/dsp_fir16_pkg.vhd)
} 2>&1 | tee "$OUT"
expect
# Shared 16-tap FIR (block without a testbench of its own), checked by the polyphase delay testbench
step dsp_fir16_shared
{
(cd build/sim && xvhdl --2008 ../../hdl/src/dsp_fir16_shared.vhd)
} 2>&1 | tee "$OUT"
expect
# Half-band filter stage (block without a testbench of its own), checked by the decimator testbench
step rx_half_band
{
(cd build/sim && xvhdl --2008 ../../hdl/src/rx_half_band.vhd)
} 2>&1 | tee "$OUT"
expect

# Complex multiplier: generate input and expected values in Python, then run the VHDL testbench against them
step dsp_complex_mult
{
(.venv/bin/python pc/fixed_point_models.py dsp_complex_mult -o build/sim \
  && cd build/sim \
  && xvhdl --2008 ../../hdl/src/dsp_complex_mult.vhd ../../hdl/testbench/tb_dsp_complex_mult.vhd \
  && xelab work.tb_dsp_complex_mult -s tb_dsp_complex_mult \
  && xsim tb_dsp_complex_mult -R)
} 2>&1 | tee "$OUT"
expect 'RESULT: PASS block=dsp_complex_mult n=100625 err_max=0 latency=10'
# Expected: Note: RESULT: PASS block=dsp_complex_mult n=100625 err_max=0 latency=10
# (the xelab warning about LIBRARY_PATH is harmless)

# NCO: generate phase increments and expected cosine/sine in Python, then run the VHDL testbench against them
step tx_nco
{
(.venv/bin/python pc/fixed_point_models.py tx_nco -o build/sim \
  && cd build/sim \
  && xvhdl --2008 ../../hdl/src/tx_nco.vhd ../../hdl/testbench/tb_tx_nco.vhd \
  && xelab work.tb_tx_nco -s tb_tx_nco \
  && xsim tb_tx_nco -R)
} 2>&1 | tee "$OUT"
expect 'RESULT: PASS block=tx_nco n=102107 err_max=0 latency=4'
# Expected: Note: RESULT: PASS block=tx_nco n=102107 err_max=0 latency=4

# Chirp: generate chirp settings and expected I/Q chirp samples in Python, then run the VHDL testbench against them
step tx_chirp
{
(.venv/bin/python pc/fixed_point_models.py tx_chirp -o build/sim \
  && cd build/sim \
  && xvhdl --2008 ../../hdl/src/tx_chirp.vhd ../../hdl/testbench/tb_tx_chirp.vhd \
  && xelab work.tb_tx_chirp -s tb_tx_chirp \
  && xsim tb_tx_chirp -R)
} 2>&1 | tee "$OUT"
expect 'RESULT: PASS block=tx_chirp n=120005 err_max=0 latency=4'
# Expected: Note: RESULT: PASS block=tx_chirp n=120005 err_max=0 latency=4

# Additive pilot: generate signal, pilot and gain values and the expected sums in Python, then run the VHDL testbench against them
step tx_additive_pilot
{
(.venv/bin/python pc/fixed_point_models.py tx_additive_pilot -o build/sim \
  && cd build/sim \
  && xvhdl --2008 ../../hdl/src/tx_additive_pilot.vhd ../../hdl/testbench/tb_tx_additive_pilot.vhd \
  && xelab work.tb_tx_additive_pilot -s tb_tx_additive_pilot \
  && xsim tb_tx_additive_pilot -R)
} 2>&1 | tee "$OUT"
expect 'RESULT: PASS block=tx_additive_pilot n=100243 err_max=0 latency=6'
# Expected: Note: RESULT: PASS block=tx_additive_pilot n=100243 err_max=0 latency=6

# Waveform table: generate random writes and reads and the expected read values in Python, then run the VHDL testbench against them
step tx_waveform_table
{
(.venv/bin/python pc/fixed_point_models.py tx_waveform_table -o build/sim \
  && cd build/sim \
  && xvhdl --2008 ../../hdl/src/tx_waveform_table.vhd ../../hdl/testbench/tb_tx_waveform_table.vhd \
  && xelab work.tb_tx_waveform_table -s tb_tx_waveform_table \
  && xsim tb_tx_waveform_table -R)
} 2>&1 | tee "$OUT"
expect 'RESULT: PASS block=tx_waveform_table n=100006 err_max=0 latency=8'
# Expected: Note: RESULT: PASS block=tx_waveform_table n=100006 err_max=0 latency=8

# Polyphase delay: generate phases, impulses, DC and noise and the expected delayed samples in Python, then run the VHDL testbench against them
step dsp_polyphase_delay
{
(.venv/bin/python pc/fixed_point_models.py dsp_polyphase_delay -o build/sim \
  && cd build/sim \
  && xvhdl --2008 ../../hdl/src/dsp_polyphase_delay.vhd ../../hdl/testbench/tb_dsp_polyphase_delay.vhd \
  && xelab work.tb_dsp_polyphase_delay -s tb_dsp_polyphase_delay \
  && xsim tb_dsp_polyphase_delay -R)
} 2>&1 | tee "$OUT"
expect 'RESULT: PASS block=dsp_polyphase_delay n=102248 err_max=0 latency=16'
# Expected: Note: RESULT: PASS block=dsp_polyphase_delay n=102248 err_max=0 latency=16

# FIR equalizer: generate coefficient loads and samples and the expected filtered samples in Python, then run the VHDL testbench against them
step dsp_fir_equalizer
{
(.venv/bin/python pc/fixed_point_models.py dsp_fir_equalizer -o build/sim \
  && cd build/sim \
  && xvhdl --2008 ../../hdl/src/dsp_fir_equalizer.vhd ../../hdl/testbench/tb_dsp_fir_equalizer.vhd \
  && xelab work.tb_dsp_fir_equalizer -s tb_dsp_fir_equalizer \
  && xsim tb_dsp_fir_equalizer -R)
} 2>&1 | tee "$OUT"
expect 'RESULT: PASS block=dsp_fir_equalizer n=105066 err_max=0 latency=16'
# Expected: Note: RESULT: PASS block=dsp_fir_equalizer n=105066 err_max=0 latency=16

# Decimator: generate samples and resets and the expected x1, x2 and x4 outputs in Python, then run the VHDL testbench against them
step rx_decimator
{
(.venv/bin/python pc/fixed_point_models.py rx_decimator -o build/sim \
  && cd build/sim \
  && xvhdl --2008 ../../hdl/src/rx_decimator.vhd ../../hdl/testbench/tb_rx_decimator.vhd \
  && xelab work.tb_rx_decimator -s tb_rx_decimator \
  && xsim tb_rx_decimator -R)
} 2>&1 | tee "$OUT"
expect 'RESULT: PASS block=rx_decimator n=100399 n_x2=50029 n_x4=24844 skipped_x2=1 skipped_x4=0 err_max=0 latency=32'
# Expected: Note: RESULT: PASS block=rx_decimator n=100399 n_x2=50029 n_x4=24844 skipped_x2=1 skipped_x4=0 err_max=0 latency=32
# (skipped_x2=1: the first x2 output is overwritten at start-up, before the first x1 output)

# Safety: self-checking testbench (l_clk loss at 3 frequencies, input filter, interlock, emergency stop), no vectors
step sys_safety
{
(cd build/sim \
  && xvhdl --2008 ../../hdl/src/sys_safety.vhd ../../hdl/testbench/tb_sys_safety.vhd \
  && xelab work.tb_sys_safety -s tb_sys_safety \
  && xsim tb_sys_safety -R)
} 2>&1 | tee "$OUT"
expect 'RESULT: PASS block=sys_safety'
# Expected: l_clk loss declared in about 5 us at each period (limit 10 us), causes set in 540 ns after
# the 500 ns filter, safe level in 30 ns without filter, then: Note: RESULT: PASS block=sys_safety

# Safety block design wrapper (Verilog): compile and elaborate, which checks that every port matches the VHDL entity
step sys_safety_bd
{
(cd build/sim && xvlog ../../hdl/src/sys_safety_bd.v && xelab work.sys_safety_bd -s sys_safety_bd)
} 2>&1 | tee "$OUT"
expect 'Built simulation snapshot sys_safety_bd'
# Expected: Built simulation snapshot sys_safety_bd

# Timebase: self-checking testbench (identity, counter, PPS and period, event log, evt_in, MCS gate, bridge without l_clk), no vectors
step sys_timebase
{
(cd build/sim \
  && xvhdl --2008 ../../hdl/src/sys_timebase.vhd ../../hdl/testbench/tb_sys_timebase.vhd \
  && xelab work.tb_sys_timebase -s tb_sys_timebase \
  && xsim tb_sys_timebase -R)
} 2>&1 | tee "$OUT"
expect 'RESULT: PASS block=sys_timebase'
# Expected: Note: RESULT: PASS block=sys_timebase

# Timebase block design wrapper (Verilog): compile and elaborate, which checks that every port matches the VHDL entity
step sys_timebase_bd
{
(cd build/sim && xvlog ../../hdl/src/sys_timebase_bd.v && xelab work.sys_timebase_bd -s sys_timebase_bd)
} 2>&1 | tee "$OUT"
expect 'Built simulation snapshot sys_timebase_bd'
# Expected: Built simulation snapshot sys_timebase_bd

# RX beam (rx_bf): the VHDL testbench writes its inputs, register writes and outputs to build/sim,
# then the Python model recomputes the whole chain from the inputs and compares element by element
step rx_bf
{
(cd build/sim \
  && xvhdl --2008 ../../hdl/src/rx_bf.vhd ../../hdl/testbench/tb_rx_bf.vhd \
  && xelab work.tb_rx_bf -s tb_rx_bf \
  && xsim tb_rx_bf -R) \
  && .venv/bin/python pc/rx_bf_model.py build/sim
} 2>&1 | tee "$OUT"
expect 'RESULT: PASS block=rx_bf A=11560 B=10124' 'windows opened: 15' '^PASS$'
# Expected: Note: RESULT: PASS block=rx_bf A=11560 B=10124
# then, from the model: differences 0 on every line, windows opened: 15, PASS

# RX beam block design wrapper (Verilog): compile and elaborate, which checks that every port matches the VHDL entity
step rx_bf_bd
{
(cd build/sim && xvlog ../../hdl/src/rx_bf_bd.v && xelab work.rx_bf_bd -s rx_bf_bd)
} 2>&1 | tee "$OUT"
expect 'Built simulation snapshot rx_bf_bd'
# Expected: Built simulation snapshot rx_bf_bd

# TX Waveform & Timing Engine (tx_wte): the VHDL testbench (with the ADI DAC FIFO util_rfifo from external/adi-hdl)
# writes its scenario and outputs to build/sim; the Python model checks the bursts sample by sample,
# then wte_delay_check.py measures the programmed delays and the test equalizer
step tx_wte
{
(cd build/sim \
  && xvlog ../../external/adi-hdl/library/common/ad_mem.v ../../external/adi-hdl/library/util_rfifo/util_rfifo.v \
  && xvhdl --2008 ../../hdl/src/tx_wte.vhd ../../hdl/testbench/tb_tx_wte.vhd \
  && xelab work.tb_tx_wte -s tb_tx_wte \
  && xsim tb_tx_wte -R) \
  && .venv/bin/python pc/wte_model.py build/sim \
  && .venv/bin/python pc/wte_delay_check.py build/sim
} 2>&1 | tee "$OUT"
expect 'RESULT: PASS block=tx_wte' '12 bursts, 1045 samples sent [(]expected 1045[)]; TX errors 0, RF errors 0, guard differences 0' 'deviation from the model 0[.]0060 dB, 0[.]0571 deg' '^PASS$'
# Expected: Notes for delays, evt_in delta=1, duty cycle, interlock (safe level in about 21 ns) and l_clk loss
# (safe level in about 5 us), then: Note: RESULT: PASS block=tx_wte
# then, from the model: 12 bursts, 1045 samples sent (expected 1045), TX errors 0, RF errors 0, guard differences 0, PASS
# then, from the delay check: every delay within 1 % of Ts (largest +0.313 % on 3.7 samples),
# test equalizer 0.0060 dB and 0.0571 deg from the model, PASS

# TX Waveform & Timing Engine block design wrapper (Verilog): compile and elaborate, which checks that every port matches the VHDL entity
step tx_wte_bd
{
(cd build/sim && xvlog ../../hdl/src/tx_wte_bd.v && xelab work.tx_wte_bd -s tx_wte_bd)
} 2>&1 | tee "$OUT"
expect 'Built simulation snapshot tx_wte_bd'
# Expected: Built simulation snapshot tx_wte_bd

[ "$QUIET" = 1 ] || echo
echo "G1: $n_pass passed, $n_fail failed${failed[*]:+ (${failed[*]})}" >&3
[ "$n_fail" = 0 ]
