#!/usr/bin/env bash
# Installs the versioned Git hooks from tools/hooks into this clone.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
git config core.hookspath tools/hooks
echo "Git hooks installed at $(git config --get core.hookspath)"
