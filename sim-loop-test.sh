#!/usr/bin/env bash
# Runs the simulation-only loop time test (SimLoopTest.java) on each branch and prints a summary.
# Usage:  bash sim-loop-test.sh [seconds] [branch ...]
# Default: 20 seconds, all branches base/empty, test/*, main.
# Windows (PowerShell), single branch:  $env:SIM_LOOP_TEST_SECONDS=20; ./gradlew simulateJava
set -u
SECONDS_TO_RUN=${1:-20}; shift || true
BRANCHES=("$@")
if [ ${#BRANCHES[@]} -eq 0 ]; then
  BRANCHES=(base/empty $(git branch --list 'test/*' --format='%(refname:short)') main)
fi
START_BRANCH=$(git rev-parse --abbrev-ref HEAD)
RUN="bash ./gradlew simulateJava --no-daemon -q"
if [ -z "${DISPLAY:-}" ] && command -v xvfb-run >/dev/null; then RUN="xvfb-run -a $RUN"; fi

for b in "${BRANCHES[@]}"; do
  git checkout -q "$b" || continue
  echo "===== $b ====="
  SIM_LOOP_TEST_SECONDS=$SECONDS_TO_RUN $RUN 2>&1 | grep -E "^\[SimLoopTest\] (loops|full|scheduler)"
done
git checkout -q "$START_BRANCH"
