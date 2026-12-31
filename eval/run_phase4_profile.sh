#!/usr/bin/env bash
# Development inputs only. A pilot cannot produce a formal result.
set -euo pipefail
cd "$(dirname "$0")/.."
exec python3 -B eval/phase4_clock.py run "$@"
