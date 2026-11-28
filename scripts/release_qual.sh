#!/usr/bin/env bash
# release_qual.sh - Local RC qualification runner (device: not yet available).
set -euo pipefail
INVOCATION_DIR="$(pwd)"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
exec python3 -B "${SCRIPT_DIR}/release_qual/supervisor.py" --repo-root "${REPO_ROOT}" --invocation-dir "${INVOCATION_DIR}" "$@"
