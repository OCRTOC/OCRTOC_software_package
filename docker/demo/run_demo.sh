#!/usr/bin/env bash
# Headless OCRTOC demo (see run_demo.py); prints "[demo] RESULT: PASS|FAIL".
set -eo pipefail
exec timeout "${DEMO_TIMEOUT:-1800}" python3 /opt/ocrtoc/docker/demo/run_demo.py
