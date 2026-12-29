#!/usr/bin/env bash
DIR="$(cd "$(dirname "$0")" && pwd)"
PYTHONPATH="$DIR/..:$PYTHONPATH" exec python3 "$DIR/run_new_detector.py" "$@"
