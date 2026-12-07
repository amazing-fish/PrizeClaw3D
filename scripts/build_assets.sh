#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FILAMENT_BIN="${FILAMENT_BIN:-/home/antigravity/.cache/filament-1.68.5/filament/bin}"
MATC="$FILAMENT_BIN/matc"
CMGEN="$FILAMENT_BIN/cmgen"

if [[ ! -x "$MATC" || ! -x "$CMGEN" ]]; then
  echo "ERROR: Filament tools not found at $FILAMENT_BIN" >&2
  exit 1
fi

MAT_OUT="$ROOT_DIR/app/src/main/assets/materials"
IBL_OUT="$ROOT_DIR/app/src/main/assets/ibl"
mkdir -p "$MAT_OUT" "$IBL_OUT"

echo "Compiling Filament materials with matc ($( "$MATC" --version ))..."
for mat in "$ROOT_DIR"/materials/*.mat; do
  name="$(basename "$mat" .mat)"
  "$MATC" -p mobile -a opengl -a vulkan -O -o "$MAT_OUT/${name}.filamat" "$mat"
  echo "  -> $MAT_OUT/${name}.filamat"
done

echo "Generating warm studio IBL with cmgen..."
TMP_HDR="$(mktemp --suffix=.hdr)"
TMP_IBL_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_HDR" "$TMP_IBL_DIR"' EXIT

python3 "$ROOT_DIR/scripts/gen_warm_studio_hdr.py" "$TMP_HDR"
"$CMGEN" --format=ktx --size=64 --deploy="$TMP_IBL_DIR" "$TMP_HDR" >/dev/null
cp "$TMP_IBL_DIR"/*_ibl.ktx "$IBL_OUT/warm_studio_ibl.ktx"
echo "  -> $IBL_OUT/warm_studio_ibl.ktx"
ls -lh "$MAT_OUT" "$IBL_OUT"
