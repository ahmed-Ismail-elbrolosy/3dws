#!/usr/bin/env bash
set -euo pipefail

if [[ $# -lt 1 || $# -gt 2 ]]; then
  echo "Usage: $0 <source_path> [output_name]"
  echo "  <source_path> : image file or folder (e.g. StereoCamTest/)"
  echo "  [output_name] : optional subfolder name under waternet/output"
  exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WATERNET_DIR="$SCRIPT_DIR/waternet"
SOURCE="$1"
OUTPUT_NAME="${2:-enhanced_$(date +%Y%m%d_%H%M%S)}"

if [[ ! -d "$WATERNET_DIR" ]]; then
  echo "Error: waternet repo not found at $WATERNET_DIR"
  exit 1
fi

if [[ ! -e "$SOURCE" ]]; then
  SOURCE="$SCRIPT_DIR/$1"
fi

if [[ ! -e "$SOURCE" ]]; then
  echo "Error: source path not found: $1"
  exit 1
fi

SOURCE="$(realpath "$SOURCE")"

cd "$WATERNET_DIR"
PYTHON_BIN="python3"
if [[ -x "$WATERNET_DIR/.venv/bin/python" ]]; then
  PYTHON_BIN="$WATERNET_DIR/.venv/bin/python"
fi

CUDA_VISIBLE_DEVICES="" "$PYTHON_BIN" inference.py --source "$SOURCE" --name "$OUTPUT_NAME"

echo "Done. Enhanced outputs are in: $WATERNET_DIR/output/$OUTPUT_NAME"
