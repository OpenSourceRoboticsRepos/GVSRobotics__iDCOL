#!/bin/bash
# Headless iDCOL demo: upstream examples + replication derivative check (+ optional Octave MEX demo).
# Env: ERGODIC=short|full|skip (default short: t_max=10 -> 100k poses per case; full = paper's 1M)
#      OCTAVE=1|0 (default 1)
set -u
B=/idcol/build
fail=0
step() { echo; echo "================ $* ================"; }

step "examples/main.cpp (poly vs superellipsoid)"
$B/idcol_example | tee /tmp/main.log
grep -q "converged" /tmp/main.log && ! grep -q "did not" /tmp/main.log || fail=1

step "examples/test_support.cpp (support-point solver)"
$B/idcol_test_support || fail=1
step "examples/test_ray.cpp (ray-surface intersection)"
$B/idcol_test_ray || fail=1

step "replication: analytical KKT Jacobian + IFT sensitivity vs finite differences"
$B/idcol_check_derivatives || fail=1

case "${ERGODIC:-short}" in
  full)  step "examples/ergodic.cpp (paper benchmark, 1e6 poses/case)"; (cd /tmp && $B/idcol_ergodic) | tee /tmp/erg.log ;;
  short) step "ergodic benchmark, shortened copy (t_max=10 -> 1e5 poses/case)"; (cd /tmp && $B/idcol_ergodic_short) | tee /tmp/erg.log ;;
  *) : > /tmp/erg.log ;;
esac
if [ -s /tmp/erg.log ]; then
  nc=$(grep -c "^CASE" /tmp/erg.log); nbad=$(grep "^CASE" /tmp/erg.log | grep -vc "success=100%")
  echo "[demo] ergodic: $nc cases, $nbad with success < 100%"
  [ "$nc" -eq 32 ] || fail=1
  [ "$nbad" -eq 0 ] || fail=1
fi

if [ "${OCTAVE:-1}" = 1 ]; then
  step "Octave: matlab_examples/main.m through MEX bindings"
  octave-cli --no-gui --quiet /idcol/docker/octave_main.m 2>&1 | grep -v "^warning: function .* shadows" | tee /tmp/oct.log
  grep -q "converged = 1" /tmp/oct.log || fail=1
  grep -q "saved figure" /tmp/oct.log || fail=1
fi

echo
if [ $fail -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $fail
