#!/bin/bash
set -eu
cd "$(dirname "$0")"
envdir=${RADARSENSE_VENV:-"$HOME/.venvs/radarsense"}
if [ ! -x "$envdir/bin/python" ]; then
    python3 -m venv "$envdir"
fi
export PIP_REQUIRE_VIRTUALENV=true
"$envdir/bin/python" -m pip install --only-binary=:all: -r requirements.txt
"$envdir/bin/python" -m pip check
