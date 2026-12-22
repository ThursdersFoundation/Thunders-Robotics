#!/usr/bin/env bash
# Remove all colcon build artifacts (build/, install/, log/).
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${WS_DIR}"
rm -rf build install log
echo "workspace cleaned: ${WS_DIR}"
