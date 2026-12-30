#!/usr/bin/env bash
# run.sh - SITL tests in one command: venv with pinned packages, unit tests,
# the pinned ArduCopter SITL (downloaded outside the repository), the flights
# and the analysis.
#   run.sh [ARGS]            stage 1, trajectory tracking: ARGS go to fly.py
#   run.sh failsafe [ARGS]   stage 2, failures: ARGS go to failsafe.py
# Exit code: 0 criterion met, 1 criterion not met, 2 wrong arguments,
# 3 setup failed (venv, packages, unit tests, SITL download, parameter files),
# 4 a flight or run failed.
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
venv="$here/.venv"

if [[ ! -x "$venv/bin/python" ]]; then
    "${PYTHON:-python3}" -m venv "$venv" || exit 3
fi
# Reinstall only when requirements.txt changes.
stamp="$venv/requirements.sha256"
want="$(sha256sum "$here/requirements.txt" | cut -d' ' -f1)"
if [[ ! -f "$stamp" || "$(cat "$stamp")" != "$want" ]]; then
    "$venv/bin/python" -m pip install --quiet --disable-pip-version-check \
        -r "$here/requirements.txt" || exit 3
    echo "$want" > "$stamp"
fi

"$venv/bin/python" -m unittest discover -q -s "$here/tests" -t "$here" || exit 3
script=fly.py
if [[ "${1:-}" == "failsafe" ]]; then
    script=failsafe.py
    shift
fi
exec "$venv/bin/python" "$here/$script" "$@"
