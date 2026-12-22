#!/bin/bash
# Table II of the paper: 2 scenarios x 3 weights x PE_TRIALS trials, PE_WORKERS
# Octave processes. PE_MODE=check compares the fast code with the authors' loops,
# PE_MODE=fim writes the FIM maps, PE_MODE=port runs the full-length check,
# PE_MODE=line the straight-line diagnostic.
set -euo pipefail
PE_OUT="${PE_OUT:-$(mktemp -d)}"
export PE_OUT
export PE_TRIALS="${PE_TRIALS:-20}"
export PE_SEED0="${PE_SEED0:-0}"     # seeds PE_SEED0+1 ... PE_SEED0+PE_TRIALS
workers="${PE_WORKERS:-3}"

run() {
  octave-cli --no-gui --quiet --eval "warning ('off', 'all'); graphics_toolkit gnuplot;
    set (0, 'defaultfigurevisible', 'off');
    addpath ('${PE_SRC}'); addpath ('${PE_SRC}/docker/octave'); $1"
}

case "${PE_MODE:-table}" in
  check) run "check_equivalence" ;;
  fim) run "fim_maps" ;;
  line) run "direct_line" ;;
  port) run "check_port (${PE_PORT:-1, 4, 1})" ;;
  table)
    echo "[demo] ${PE_TRIALS} trials per scenario and weight, ${workers} processes, output in ${PE_OUT}"
    pids=()
    for ((w = 0; w < workers; w++)); do
      run "run_trials (${w}, ${workers})" &
      pids+=("$!")
    done
    for p in "${pids[@]}"; do wait "$p"; done
    run "summary"
    ;;
  *) echo "unknown PE_MODE" >&2; exit 2 ;;
esac
