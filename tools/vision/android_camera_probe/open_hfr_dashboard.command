#!/bin/zsh
set -euo pipefail

dashboard_dir=${0:A:h}
cd "${dashboard_dir}/../../.."
if [[ -x .venv-vision/bin/python ]]; then
  exec .venv-vision/bin/python "${dashboard_dir}/hfr_dashboard.py"
fi
exec python3 "${dashboard_dir}/hfr_dashboard.py"
