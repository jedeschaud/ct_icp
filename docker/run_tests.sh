#!/bin/bash
# Run the repository's gtest unit tests (installed all_tests) and print a result line.
cd /ct_icp && /opt/ct_icp/install/CT_ICP/test/all_tests > /tmp/tests.log 2>&1
grep -E "^\[(  FAILED  |==========|  PASSED  )\]" /tmp/tests.log
if grep -q "^\[  PASSED  \]" /tmp/tests.log && ! grep -q "^\[  FAILED  \]" /tmp/tests.log; then
  echo "[tests] RESULT: PASS"; else echo "[tests] RESULT: FAIL"; exit 1; fi
