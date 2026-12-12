#!/usr/bin/env bash
# heteTORO headless demo: PP objective (RAND and SQ, rho=0.3, n=20; all six methods; set DEMO_PP_DENSITY=0.4 for the dense setting) and
# TI objective (RAND rho=0.3 n=20; RBM/ERBM/MCTS/EMCTS). Prints [demo] RESULT: PASS|FAIL.
# Env: DEMO_INSTANCES [3], DEMO_TIMEOUT [120] s, DEMO_PP_DENSITY [0.3], DEMO_JOBS [3]
set -u
cd /opt/TRLB/hetrogenous_objects
echo "[demo] heteTORO code from the build context (/opt/TRLB/hetrogenous_objects)"
I="${DEMO_INSTANCES:-3}"; T="${DEMO_TIMEOUT:-120}"; D="${DEMO_PP_DENSITY:-0.3}"; J="${DEMO_JOBS:-3}"
echo "[demo] === PP objective (number of actions), HeCP weights ==="
python /opt/docker/run_hete_benchmark.py --scenario RAND:$D:20:PP --scenario SQ:$D:20:PP \
  --instances "$I" --timeout "$T" --jobs "$J" --out /tmp/hete_results/pp; r1=$?
echo "[demo] === TI objective (task impedance = sum of area-based weights of moved objects) ==="
python /opt/docker/run_hete_benchmark.py --scenario RAND:0.3:20:TI --methods RBM,ERBM,MCTS,EMCTS \
  --instances "$I" --timeout "$T" --jobs "$J" --out /tmp/hete_results/ti; r2=$?
if [[ $r1 -eq 0 && $r2 -eq 0 ]]; then echo "[demo] RESULT: PASS"; exit 0; else echo "[demo] RESULT: FAIL (pp=$r1 ti=$r2)"; exit 1; fi
