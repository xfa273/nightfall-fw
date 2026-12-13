#!/bin/zsh
# Double-click in Finder, or pass a path from Terminal.
set -euo pipefail
vision_dir=${0:A:h}
python_bin="${vision_dir}/../../build/mouse-env/bin/python"
export PATH="/opt/homebrew/bin:/usr/local/bin:$PATH"
if [[ ! -x "$python_bin" || ! -f "${vision_dir}/../../build/mouse_pose.pt" ]]; then
    print -u2 '解析環境または学習済みモデルが見つかりません。tools/vision/MOUSE_TRACKING.md を確認してください。'
    exit 1
fi
if (( $# )); then
    video=$1
else
    video=$(osascript -e 'POSIX path of (choose file with prompt "真上から撮影した走行動画を選択")') || exit 0
fi
exec "$python_bin" "${vision_dir}/track_mouse.py" "$video" --open
