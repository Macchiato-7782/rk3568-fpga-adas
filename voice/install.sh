#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
dest=/userdata/voice
py=${PYTHON:-python3}
test -d models || { echo "Run python3 tools/fetch.py voice at repo root first"; exit 1; }
"$py" -c 'import numpy, pypinyin, sherpa_onnx'
mkdir -p "$dest/lib"
if [[ "$PWD" != "$dest" ]]; then
    cp -a voice_service.py textmatch.py config.json keywords.txt selftest.py inject_demo.py audio_samples models prompts run.sh start_fast.sh mic_check.sh selftest.sh "$dest/"
fi
if [[ -n "${RKNN_RT:-}" ]]; then
    cp "$RKNN_RT" "$dest/lib/librknnrt.so"
fi
test -f "$dest/lib/librknnrt.so" || { echo "Set RKNN_RT to your board SDK librknnrt.so"; exit 1; }
echo "Installed in $dest"
