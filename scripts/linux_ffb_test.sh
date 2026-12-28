#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

if ! command -v python3 >/dev/null 2>&1; then
  echo "Error: python3 is required to run the Linux FFB test harness." >&2
  exit 1
fi

exec python3 -u "${SCRIPT_DIR}/linux_ffb_runner.py" --repo-root "${REPO_ROOT}" "$@"
