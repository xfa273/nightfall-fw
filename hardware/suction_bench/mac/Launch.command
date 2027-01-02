#!/bin/zsh
set -eu
cd "$(dirname "$0")"
# Prefer an existing environment adjacent to the kit. Never change system Python.
local_env="$PWD/../../NB01-env"
if [[ -x "$local_env/bin/python" ]]; then
    exec "$local_env/bin/python" Analyzer.py
fi
venv="$HOME/Library/Application Support/Nightfall/NB01-v1"
if [[ ! -x "$venv/bin/python" ]]; then
    for py in /opt/homebrew/bin/python3 /usr/local/bin/python3 python3; do
        if "$py" -c 'import sys; assert (3,11)<=sys.version_info[:2]<=(3,14)' 2>/dev/null; then
            "$py" -m venv "$venv"
            break
        fi
    done
fi
if [[ ! -x "$venv/bin/python" ]]; then
    echo "Python 3.11～3.14 が必要です。"
    exit 1
fi
if ! "$venv/bin/python" -c "import serial, PySide6, pyqtgraph" 2>/dev/null; then
    "$venv/bin/python" -m pip install -r requirements.txt
fi
exec "$venv/bin/python" Analyzer.py
