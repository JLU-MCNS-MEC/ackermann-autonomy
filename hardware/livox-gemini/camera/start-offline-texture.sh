#!/usr/bin/env bash
set -euo pipefail

camera="$(cd -- "$(dirname -- "$0")" && pwd)"
root="$HOME/Documents/三维场景"
title="离线高清纹理贴图"
report_error() { zenity --error --no-markup --title="$title" --width=440 --text="$1" || true; }

scene="$*"
if [[ -z "$scene" ]]; then
    mapfile -t choices < <(/usr/bin/python3 - "$root" <<'PY'
import json
from pathlib import Path
import sys

root = Path(sys.argv[1])
paths = sorted(root.glob("移动场景-*/Keyframes/manifest.json"),
               key=lambda path: path.stat().st_mtime, reverse=True)
for path in paths:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        continue
    if data.get("finished") and data.get("frames") and (path.parent.parent / "Scene.ply").is_file():
        print(path.parent.parent.name)
        print(path.parent.parent)
PY
)
    if [[ ${#choices[@]} -eq 0 ]]; then
        report_error "尚未找到已完成的高清场景。请先用「移动三维建图」重新扫描并结束采集。"
        exit 1
    fi
    scene="$(zenity --list --title="$title" --width=650 --height=360 \
        --text="选择已经完成的移动建图场景" --column="场景" --column="目录" \
        --hide-column=2 --print-column=2 -- "${choices[@]}")" || exit 0
fi

runtime="$XDG_RUNTIME_DIR"
exec 9>"$runtime/gemini-offline-texture.lock"
if ! flock -n 9; then
    report_error "已有一个离线贴图任务在运行。"
    exit 1
fi
notify-send --app-name="$title" "$title" "正在将高清照片投影到已保存的三维网格。" || true
if result="$(OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /usr/bin/python3 "$camera/offline_texture.py" "$scene" 2>&1)"; then
    notify-send --app-name="$title" "$title" "$result" || true
    xdg-open "$scene/纹理预览.html" >/dev/null 2>&1 || report_error "贴图已完成，请在场景目录打开「纹理预览.html」。"
else
    report_error "$result"
    exit 1
fi
