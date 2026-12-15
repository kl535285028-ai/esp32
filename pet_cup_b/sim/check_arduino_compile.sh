#!/usr/bin/env bash
set -euo pipefail

sketch_dir="$(cd "$(dirname "$0")/.." && pwd)"
arduino-cli compile --fqbn "${1:-esp32:esp32:esp32}" "$sketch_dir"
