#!/bin/bash
set -eu
cd "$(dirname "$0")"
exec "${RADARSENSE_VENV:-$HOME/.venvs/radarsense}/bin/python" -B -m backend.main
