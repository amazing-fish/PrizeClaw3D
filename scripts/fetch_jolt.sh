#!/usr/bin/env bash
set -euo pipefail
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
JOLT_DIR="$ROOT_DIR/third_party/JoltPhysics"
if [[ ! -d "$JOLT_DIR/.git" ]]; then
  mkdir -p "$(dirname "$JOLT_DIR")"
  git clone --depth 1 --branch v5.2.0 https://github.com/jrouwe/JoltPhysics.git "$JOLT_DIR"
fi
echo "JoltPhysics v5.2.0 ready at $JOLT_DIR"
