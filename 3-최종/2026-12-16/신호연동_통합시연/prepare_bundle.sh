#!/usr/bin/env bash
set -euo pipefail
bundle="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
base="$(cd -- "$bundle/../../2026-12-16_통합오토바이합본/lidar-fusion" && pwd)"
destination="${1:?사용법: bash prepare_bundle.sh 새_시연_폴더}"
mkdir -- "$destination"
destination="$(cd -- "$destination" && pwd)"
if [[ "$destination/" == "$base/"* ]]; then
    rmdir -- "$destination"
    printf '%s\n' '원본 시연 폴더 밖에 새 폴더를 지정해 주세요.' >&2
    exit 1
fi
tar -C "$base" --exclude='./results' --exclude='./.venv*' --exclude='./__pycache__' -cf - . | tar -C "$destination" -xf -
cp -R "$bundle/overlay/." "$destination/"
cp "$bundle/run_integrated.sh" "$destination/"
printf '통합 시연 폴더 준비 완료 %s\n' "$destination"
