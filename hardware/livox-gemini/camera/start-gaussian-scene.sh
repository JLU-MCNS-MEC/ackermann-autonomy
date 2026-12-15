#!/usr/bin/env bash
set -euo pipefail
camera="$(cd -- "$(dirname -- "$0")" && pwd)"
root="$HOME/Documents/三维场景"
title="三维高斯泼溅"
fail() { zenity --error --no-markup --title="$title" --text="$1" || true; exit 1; }
scene="${1:-}"
if [[ -z "$scene" ]]; then
    mapfile -t choices < <(/usr/bin/python3 - "$root" <<'PY'
import json
from pathlib import Path
import sys

for path in sorted(Path(sys.argv[1]).glob("*/Keyframes/manifest.json"), reverse=True):
    try:
        data = json.loads(path.read_text())
        scene = path.parents[1]
        if data.get("finished") and data["frames"] and (scene / "Scene.ply").is_file():
            print(scene.name, len(data["frames"]), scene, sep="\n")
    except (OSError, ValueError, KeyError):
        continue
PY
)
    (( ${#choices[@]} )) || fail "尚无已完成且带 RGB 关键帧的移动场景。"
    scene="$(zenity --list --title="$title" --width=660 --height=350 --text="选择场景。首次打开会在本机训练，再次打开直接查看模型。" \
        --column=场景 --column=照片数 --column=目录 --hide-column=3 --print-column=3 -- "${choices[@]}")" || exit 0
fi
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/gemini-gaussian-$UID.lock"
flock -n 9 || fail "已有高斯场景正在训练，请稍后再打开。"
model="$scene/高斯泼溅/SceneGaussian.ply"
if [[ ! -s "$model" ]]; then
    notify-send "$title" "开始使用 RGB 关键帧和场景几何训练，完成后会自动打开。" || true
fi
if ! result="$(OPENBLAS_NUM_THREADS=1 /usr/bin/python3 "$camera/gaussian_scene.py" "$scene" 2>&1)"; then
    fail "生成高斯场景或预览失败。请查看 $scene/高斯泼溅/训练.log
$result"
fi
flock -u 9
if command -v firefox >/dev/null; then
    exec firefox --new-window "$scene/高斯泼溅/高斯预览.html"
fi
exec xdg-open "$scene/高斯泼溅/高斯预览.html"
