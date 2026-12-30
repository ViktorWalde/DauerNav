#!/usr/bin/env bash
# Instala os ganchos versionados de tools/hooks neste clone.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
git config core.hookspath tools/hooks
echo "Hooks instalados em $(git config --get core.hookspath)"
